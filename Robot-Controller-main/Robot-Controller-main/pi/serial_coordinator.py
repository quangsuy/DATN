"""USB Serial transport from Raspberry Pi to the ESP32 Coordinator (UART0 / CH340)."""

import json
import logging
import math
import re
import secrets
import time
from dataclasses import dataclass, field
from time import monotonic
from threading import Event
from typing import Any, Callable, Dict, List, Optional, Tuple, Union

from .board_model import BOARD_SPAN_MM, in_map_bounds
from .board_planner import MotionPath
from .coordinator_protocol import (
    Envelope,
    ProtocolError,
    decode_line_state_fields,
    decode_message,
    encode_message,
    led_color_message,
    ping_message,
    waypoint_message,
)

log = logging.getLogger(__name__)

# Ngưỡng giám sát thời gian thực khi xe đang di chuyển (In-transit monitoring)
MOVING_WATCHDOG_TIMEOUT_S = 1.2       # 1200 ms không thấy gói moving / ack -> cảnh báo
SEGMENT_DEVIATION_WARN_MM = 90.0      # Lệch khỏi đoạn thẳng nối 2 waypoint > 90 mm -> cảnh báo
SEGMENT_DEVIATION_ABORT_MM = 150.0    # Lệch vượt ngưỡng nguy hiểm > 150 mm -> dừng khẩn cấp


def point_to_segment_distance_mm(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    """Khoảng cách Euclid ngắn nhất từ điểm (px, py) tới đoạn thẳng nối (ax, ay) -> (bx, by)."""
    vx = bx - ax
    vy = by - ay
    seg_len_sq = vx * vx + vy * vy
    if seg_len_sq <= 1e-6:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * vx + (py - ay) * vy) / seg_len_sq
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * vx
    proj_y = ay + t * vy
    return math.hypot(px - proj_x, py - proj_y)


SETTLE_PWM = 70
SETTLE_LEASE_MS = 115
BURST_GAP_S = 0.040
RECOVERY_CAMERA_S = 0.750
CAMERA_LOSS_S = 0.9
PULSE_REST_S = 0.400
ROBOT_ERRORS = {
    1: "Lệnh hoặc thứ tự waypoint không hợp lệ",
    2: "Mất vạch hoặc quá thời gian di chuyển",
    3: "Bánh xe bị kẹt hoặc mất xung encoder",
    5: "Có thể kẹt động cơ, mất xung encoder, hết hạn lệnh hoặc mất gyro",
    6: "Chưa đồng bộ vị trí xuất phát",
    8: "Lỗi điều khiển quay",
    9: "Vượt quãng đường mục tiêu",
    10: "Dừng cách xa điểm đích",
}


def robot_fault_text(robot_id, code):
    reason = ROBOT_ERRORS.get(code, "Lỗi phần cứng")
    return f"Xe #{robot_id} (mã {code}) — {reason}"


def shortest_turn(delta: float) -> float:
    angle = math.remainder(delta, math.tau)
    return math.pi if angle == -math.pi else angle


@dataclass
class SerialCoordinatorTransport:
    serial_port: Any
    ack_timeout_s: float = 20.0
    speed: int = 100
    sequence: int = 0
    on_event: Optional[Callable[[Dict[str, Any]], None]] = None
    on_packet: Optional[Callable[[Dict[str, Any]], None]] = None
    on_waypoint_ack: Optional[
        Callable[[int, int, int, Tuple[float, float, float], Dict[str, Any]], Dict[str, Any]]
    ] = None
    camera_pose_provider: Optional[Callable[[int], Optional[Dict[str, Any]]]] = None
    moving_watchdog_s: float = MOVING_WATCHDOG_TIMEOUT_S
    deviation_warn_mm: float = SEGMENT_DEVIATION_WARN_MM
    deviation_abort_mm: float = SEGMENT_DEVIATION_ABORT_MM
    last_roster: Dict[str, Any] = field(
        default_factory=lambda: {
            "active_peers": 0,
            "total_robots": 6,
            "online_ids": [],
            "missing_ids": [1, 2, 3, 4, 5, 6],
        }
    )
    robot_states: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    turn_reports: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    last_fault: Optional[Dict[str, Any]] = None
    camera_control: bool = False
    camera_drive_grace_s: float = 0.65
    camera_turn_verify_timeout_s: float = 0.75
    turn_tolerance_deg: float = 5.5
    turn_trim_max_deg: float = 12.0
    cruise_pwm: int = 80
    approach_pwm: int = 70
    glare_crawl_pwm: int = 74
    camera_diagnostics: Optional[Any] = None
    segment_pose_provider: Optional[Callable[[int], Optional[Dict[str, Any]]]] = None
    motion_cancel: Event = field(default_factory=Event)

    def _next_sequence(self) -> int:
        value = self.sequence
        self.sequence = (self.sequence + 1) % 65536
        return value

    def _emit_packet_trace(self, direction: str, raw_data: Union[bytes, str], parsed: Optional[Dict[str, Any]] = None) -> None:
        raw_str = raw_data.decode("utf-8", errors="replace").strip() if isinstance(raw_data, (bytes, bytearray)) else str(raw_data).strip()
        if not raw_str:
            return
        packet_obj = parsed
        if packet_obj is None:
            try:
                loaded = json.loads(raw_str)
                if isinstance(loaded, dict):
                    packet_obj = loaded
            except Exception:
                packet_obj = {"raw": raw_str}
        event = {
            "type": "coordinator_packet",
            "direction": direction,
            "timestamp": time.strftime("%H:%M:%S"),
            "raw": raw_str,
            "packet": packet_obj or {},
        }
        if callable(self.on_packet):
            self.on_packet(event)

    def _write_packet(self, packet: bytes) -> None:
        self._emit_packet_trace("TX", packet)
        self.serial_port.write(packet)

    @staticmethod
    def _normalize_pose_fields(payload: Dict[str, Any]) -> Dict[str, Any]:
        """Chuẩn hóa đầy đủ các trường pose từ gói robot_status / ack của Coordinator."""
        out = dict(payload)
        if "x_mm" in out and out["x_mm"] is not None:
            out["x_mm"] = float(out["x_mm"])
        if "y_mm" in out and out["y_mm"] is not None:
            out["y_mm"] = float(out["y_mm"])
        if "yaw_rad" in out and out["yaw_rad"] is not None:
            out["yaw_rad"] = float(out["yaw_rad"])
            out.setdefault("heading_rad", out["yaw_rad"])
            out.setdefault("heading_mrad", int(round(out["yaw_rad"] * 1000.0)))
        if "tick_A" in out and out["tick_A"] is not None:
            out["tick_A"] = int(out["tick_A"])
        if "tick_B" in out and out["tick_B"] is not None:
            out["tick_B"] = int(out["tick_B"])
        line_info = decode_line_state_fields(out)
        if line_info["line_state"] is not None:
            out["line_state"] = int(line_info["line_state"])
        if line_info["line_bits"] is not None:
            out["line_bits"] = str(line_info["line_bits"])
        if line_info["line_contrast_ok"] is not None:
            out["line_contrast_ok"] = bool(line_info["line_contrast_ok"])
        if line_info["line_verified"] is not None:
            out["line_verified"] = bool(line_info["line_verified"])
        return out

    def _handle_async_message(self, message: Envelope) -> None:
        """Xử lý các gói tin phản hồi ngược từ Xe -> Coordinator -> Pi 3 (robot_status, system_info, fault)."""
        payload = self._normalize_pose_fields(dict(message.payload))
        if message.message_type == "robot_status":
            rid = int(payload.get("robot_id", 0))
            if 1 <= rid <= 6:
                self.robot_states[rid] = payload
                token = (int(payload.get("move_id", -1)) << 8) | int(payload.get("wp_index", -1))
                if getattr(self, "active_segment", None) == (rid, token) and payload.get("status") in ("moving", "arrived", "error"):
                    self.segment_feedback = (payload["status"], payload.get("error_code", 0), monotonic())
                if payload.get("turn_state") in ("turning", "done", "failed"):
                    self.turn_reports[rid] = payload
                status_str = str(payload.get("status", "idle"))
                online_set = set(self.last_roster.get("online_ids", []))
                if status_str == "offline":
                    online_set.discard(rid)
                else:
                    online_set.add(rid)
                online_ids = sorted(online_set)
                missing_ids = [i for i in range(1, 7) if i not in online_set]
                self.last_roster = {
                    "active_peers": len(online_ids),
                    "total_robots": 6,
                    "online_ids": online_ids,
                    "missing_ids": missing_ids,
                }
        elif message.message_type == "system_info":
            online_ids = [int(x) for x in payload.get("online_ids", []) if 1 <= int(x) <= 6]
            missing_ids = [int(x) for x in payload.get("missing_ids", []) if 1 <= int(x) <= 6]
            if online_ids or missing_ids:
                self.last_roster = {
                    "active_peers": int(payload.get("active_peers", len(online_ids))),
                    "total_robots": int(payload.get("total_robots", 6)),
                    "online_ids": online_ids,
                    "missing_ids": missing_ids,
                }
        elif message.message_type == "fault":
            match = re.fullmatch(r"robot_(\d+)_error_code_(\d+)", str(payload.get("message", "")))
            if match:
                rid, code = map(int, match.groups())
                payload.update(robot_id=rid, error_code=code, message=robot_fault_text(rid, code))
            self.last_fault = payload

        if callable(self.on_event):
            self.on_event({"type": message.message_type, **payload})

    def _update_roster_from_ack(self, payload: Dict[str, Any]) -> None:
        if "online_ids" in payload or "missing_ids" in payload:
            online_ids = [int(x) for x in payload.get("online_ids", []) if 1 <= int(x) <= 6]
            missing_ids = [int(x) for x in payload.get("missing_ids", []) if 1 <= int(x) <= 6]
            self.last_roster = {
                "active_peers": int(payload.get("active_peers", len(online_ids))),
                "total_robots": int(payload.get("total_robots", 6)),
                "online_ids": online_ids,
                "missing_ids": missing_ids,
            }

    def _emit_monitor_warning(self, robot_id: int, reason: str, **extra: Any) -> None:
        log.warning("[IN-TRANSIT] Robot %d: %s %s", robot_id, reason, extra or "")
        if callable(self.on_event):
            self.on_event(
                {
                    "type": "transit_warning",
                    "robot_id": robot_id,
                    "message": reason,
                    **extra,
                }
            )

    def _wait_for_ack_envelope(
        self,
        sequence: int,
        monitored_robot_id: Optional[int] = None,
        segment: Optional[Tuple[float, float, float, float]] = None,
    ) -> Optional[Envelope]:
        now = monotonic()
        deadline = now + self.ack_timeout_s
        last_activity = now
        watchdog_warned = False
        deviation_warned = False
        last_cam_check = 0.0

        while monotonic() < deadline:
            line = self.serial_port.readline()
            curr = monotonic()

            # Giám sát in-transit nếu đang theo dõi 1 xe đang chạy tới waypoint (index > 0)
            if monitored_robot_id is not None and segment is not None:
                if (
                    self.moving_watchdog_s > 0
                    and (curr - last_activity) > self.moving_watchdog_s
                    and not watchdog_warned
                ):
                    watchdog_warned = True
                    self._emit_monitor_warning(
                        monitored_robot_id,
                        f"moving_telemetry_timeout>{int(self.moving_watchdog_s * 1000)}ms",
                        silence_ms=int((curr - last_activity) * 1000),
                    )

                if callable(self.camera_pose_provider) and (curr - last_cam_check) >= 0.12:
                    last_cam_check = curr
                    cam_pose = self.camera_pose_provider(monitored_robot_id)
                    if isinstance(cam_pose, dict) and not bool(cam_pose.get("stale", False)):
                        cx = cam_pose.get("x_mm")
                        cy = cam_pose.get("y_mm")
                        if cx is not None and cy is not None:
                            dev_mm = point_to_segment_distance_mm(
                                float(cx),
                                float(cy),
                                segment[0],
                                segment[1],
                                segment[2],
                                segment[3],
                            )
                            if dev_mm > self.deviation_abort_mm:
                                self._emit_monitor_warning(
                                    monitored_robot_id,
                                    f"critical_corridor_deviation_{dev_mm:.1f}mm",
                                    deviation_mm=round(dev_mm, 1),
                                    x_mm=round(float(cx), 1),
                                    y_mm=round(float(cy), 1),
                                )
                                self.emergency_stop()
                                return Envelope(
                                    version=1,
                                    sequence=sequence,
                                    message_type="ack",
                                    payload={
                                        "status": "corridor_deviation_abort",
                                        "robot_id": monitored_robot_id,
                                        "deviation_mm": round(dev_mm, 1),
                                        "x_mm": float(cx),
                                        "y_mm": float(cy),
                                    },
                                )
                            if dev_mm > self.deviation_warn_mm and not deviation_warned:
                                deviation_warned = True
                                self._emit_monitor_warning(
                                    monitored_robot_id,
                                    f"corridor_deviation_{dev_mm:.1f}mm",
                                    deviation_mm=round(dev_mm, 1),
                                    x_mm=round(float(cx), 1),
                                    y_mm=round(float(cy), 1),
                                )

            if not line:
                continue
            try:
                message = decode_message(line)
            except ProtocolError:
                continue
            self._emit_packet_trace(
                "RX",
                line,
                {
                    "version": message.version,
                    "seq": message.sequence,
                    "type": message.message_type,
                    "payload": dict(message.payload),
                },
            )
            if message.message_type != "ack":
                if (
                    monitored_robot_id is not None
                    and message.message_type == "robot_status"
                    and int(message.payload.get("robot_id", 0)) == monitored_robot_id
                ):
                    last_activity = monotonic()
                    watchdog_warned = False
                self._handle_async_message(message)
                continue
            if message.sequence != sequence:
                continue
            last_activity = monotonic()
            norm_payload = self._normalize_pose_fields(dict(message.payload))
            self._update_roster_from_ack(norm_payload)
            return Envelope(message.version, message.sequence, message.message_type, norm_payload)
        return None

    def _wait_for_ack(self, sequence: int) -> bool:
        envelope = self._wait_for_ack_envelope(sequence)
        if envelope is None:
            return False
        return envelope.payload.get("status") in ("completed", "reached")

    def send_single_waypoint(
        self,
        robot_id: int,
        move_id: int,
        waypoint_index: int,
        waypoint_count: int,
        x_mm: float,
        y_mm: float,
        heading_mrad: int,
        speed: Optional[int] = None,
        segment: Optional[Tuple[float, float, float, float]] = None,
    ) -> Dict[str, Any]:
        """Gửi 1 gói waypoint đơn lẻ và trả về kết quả kèm toàn bộ payload ACK (x_mm, y_mm, yaw_rad...)."""
        sequence = self._next_sequence()
        packet = waypoint_message(
            sequence=sequence,
            robot_id=robot_id,
            move_id=move_id % 256,
            waypoint_index=waypoint_index,
            waypoint_count=waypoint_count,
            x_mm=round(x_mm),
            y_mm=round(y_mm),
            heading_mrad=heading_mrad,
            speed=self.speed if speed is None else speed,
        )
        try:
            self._write_packet(packet)
        except Exception as error:
            return {"status": "write_error", "error": str(error), "waypoint_index": waypoint_index}

        monitored_rid = robot_id if waypoint_index > 0 else None
        envelope = self._wait_for_ack_envelope(sequence, monitored_robot_id=monitored_rid, segment=segment)
        if envelope is None:
            return {"status": "timeout", "sequence": sequence, "waypoint_index": waypoint_index}
        ack_status = str(envelope.payload.get("status", "error"))
        return {
            "status": ack_status,
            "sequence": sequence,
            "waypoint_index": waypoint_index,
            "ack": dict(envelope.payload),
        }

    def execute_micro_correction(
        self,
        robot_id: int,
        start_x_mm: float,
        start_y_mm: float,
        start_heading_mrad: int,
        target_x_mm: float,
        target_y_mm: float,
        move_id: int,
    ) -> Dict[str, Any]:
        """Thực hiện 1 cặp micro-waypoint bù sai số khép kín:
        - wp_index = 0 (count = 2): đồng bộ lại tọa độ & góc hướng thật từ Camera ArUco cho xe.
        - wp_index = 1 (count = 2): điều khiển xe tiến nốt đoạn thiếu về đúng tâm (target_x_mm, target_y_mm).
        """
        dx = float(target_x_mm) - float(start_x_mm)
        dy = float(target_y_mm) - float(start_y_mm)
        target_heading_mrad = (
            int(round(math.atan2(dy, dx) * 1000.0)) if math.hypot(dx, dy) > 1e-6 else int(start_heading_mrad)
        )

        res0 = self.send_single_waypoint(
            robot_id=robot_id,
            move_id=move_id,
            waypoint_index=0,
            waypoint_count=2,
            x_mm=start_x_mm,
            y_mm=start_y_mm,
            heading_mrad=start_heading_mrad,
        )
        if res0.get("status") not in ("reached", "completed"):
            return {"status": res0.get("status", "error"), "step": 0, "ack": res0.get("ack", {})}

        res1 = self.send_single_waypoint(
            robot_id=robot_id,
            move_id=move_id,
            waypoint_index=1,
            waypoint_count=2,
            x_mm=target_x_mm,
            y_mm=target_y_mm,
            heading_mrad=target_heading_mrad,
            segment=(start_x_mm, start_y_mm, target_x_mm, target_y_mm),
        )
        return {
            "status": res1.get("status", "error"),
            "step": 1,
            "ack": res1.get("ack", {}),
        }

    def _camera_watch(self, robot_id: Optional[int]) -> None:
        diag = self.camera_diagnostics
        if diag is not None and hasattr(diag, "watch_robot"):
            try:
                diag.watch_robot(robot_id)
            except Exception:  # noqa: BLE001 - chẩn đoán không được làm hỏng điều khiển
                log.debug("camera watch_robot failed", exc_info=True)

    def _camera_dump(self, robot_id: int, reason: str) -> None:
        diag = self.camera_diagnostics
        if diag is not None and hasattr(diag, "dump_diagnostics"):
            try:
                diag.dump_diagnostics(f"robot #{robot_id} dung: {reason}", robot_id)
            except Exception:  # noqa: BLE001
                log.debug("camera dump_diagnostics failed", exc_info=True)

    def _drive(self, robot_id: int, left: int, right: int, *, line: bool = False, lease_ms: int = 350) -> None:
        self._write_packet(encode_message(self._next_sequence(), "drive", {
            "robot_id": robot_id, "left": left, "right": right, "line": line, "lease_ms": lease_ms,
        }))

    def _run_encoder_segment(self, robot_id, distance, ax, ay, bx, by):
        token = self._next_sequence()
        # Both endpoints must lie near the same painted diagonal through B2.
        diagonal_limit = 35 * math.sqrt(2)
        diagonal = (
            max(abs(ax - ay), abs(bx - by)) <= diagonal_limit
            or max(abs(ax + ay - BOARD_SPAN_MM), abs(bx + by - BOARD_SPAN_MM)) <= diagonal_limit
        )
        follow_line = abs(bx - ax) <= 35 or abs(by - ay) <= 35 or diagonal
        packet = encode_message(token, "drive", {"robot_id": robot_id,
                                "target_dist_mm": max(1, round(distance)), "line": follow_line, "lease_ms": 1350})
        start = last_feedback = monotonic()
        next_send = start
        self.last_fault = None
        self.segment_feedback = None
        self.active_segment = (robot_id, token)
        try:
            while monotonic() - start < max(3.5, distance / 100.0 + 2.0):
                now = monotonic()
                if self.motion_cancel.is_set():
                    return "emergency_stop"
                self._read_drive_telemetry()
                if self.last_fault:
                    return "robot_fault"
                if self.segment_feedback:
                    status, error, last_feedback = self.segment_feedback
                    if error or status == "error":
                        return "robot_fault"
                    if status == "arrived":
                        log.info("Drive ended robot=%s seq=%s reason=ESP32_arrived; verifying camera", robot_id, token)
                        return "arrived"
                if now - last_feedback >= 1.2:
                    return "drive_telemetry_timeout"
                provider = self.segment_pose_provider or self.camera_pose_provider
                pose = provider(robot_id)
                now = monotonic()
                if (pose and pose.get("robot_id", robot_id) == robot_id and not pose.get("is_held")
                        and not pose.get("stale") and 0 <= now - pose.get("last_seen", 0) <= 0.35):
                    if point_to_segment_distance_mm(pose["x_mm"], pose["y_mm"], ax, ay, bx, by) > 55:
                        return "camera_corridor_deviation"
                    if (self.segment_feedback and self.segment_feedback[0] == "moving"
                            and pose["last_seen"] > start
                            and (math.hypot(bx - pose["x_mm"], by - pose["y_mm"]) <= 22
                                 or ((pose["x_mm"] - bx) * (bx - ax)
                                     + (pose["y_mm"] - by) * (by - ay) >= 0 and (bx, by) != (ax, ay)))):
                        log.info("Drive stop robot=%s seq=%s camera=(%.1f,%.1f) target=(%.1f,%.1f)",
                                 robot_id, token, pose["x_mm"], pose["y_mm"], bx, by)
                        self._drive(robot_id, 0, 0)
                        return "arrived"
                if now >= next_send:
                    self._write_packet(packet)
                    next_send = now + 0.22
                time.sleep(0.015)
            return "camera_waypoint_timeout"
        finally:
            self.active_segment = None

    def _read_drive_telemetry(self) -> None:
        # A partial UART line can wait for the serial timeout. Bound that
        # wait to one read per camera iteration so motor leases stay timely.
        if not getattr(self.serial_port, "in_waiting", 0):
            return
        line = self.serial_port.readline()
        try:
            message = decode_message(line)
        except ProtocolError:
            return
        self._emit_packet_trace("RX", line)
        if message.message_type in ("robot_status", "system_info", "fault"):
            self._handle_async_message(message)

    def _settle_pulse(self, robot_id, left, right, duration, count=1):
        # Each lease expires independently. Stop explicitly at the end or on cancellation.
        try:
            for i in range(count):
                if i:
                    if self.motion_cancel.wait(BURST_GAP_S):
                        return
                    self._read_drive_telemetry()
                    state = self.robot_states.get(robot_id, {})
                    if self.last_fault or state.get("error_code") or state.get("status") in ("offline", "error"):
                        return
                if self.motion_cancel.is_set():
                    return
                self._drive(robot_id, left, right, line=False, lease_ms=SETTLE_LEASE_MS)
                if self.motion_cancel.wait(duration):
                    return
        finally:
            self._drive(robot_id, 0, 0)

    def _recover_corridor(self, robot_id, ax, ay, bx, by):
        """Stop, back towards the nearest point on this segment, and verify re-entry."""
        self._drive(robot_id, 0, 0)
        stopped = monotonic()
        previous = None
        recovery_deadline = stopped + 35.0
        previous_gap = None
        pulses = 0
        stalled = 0
        previous_turn_error = None
        turn_id = None
        turn_deadline = 0.0
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if not length_sq:
            return "camera_corridor_deviation"
        last_visible = stopped
        while True:
            if monotonic() >= recovery_deadline:
                return "corridor_recovery_timeout"
            if self.motion_cancel.is_set():
                return "emergency_stop"
            self._read_drive_telemetry()
            state = self.robot_states.get(robot_id, {})
            if self.last_fault or state.get("error_code") or state.get("status") in ("offline", "error"):
                return "robot_fault"
            if turn_id is not None:
                report = self.turn_reports.get(robot_id, {})
                if report.get("turn_id") == turn_id and report.get("turn_state") == "done":
                    stopped, previous, turn_id = monotonic(), None, None
                    last_visible = stopped
                elif monotonic() >= turn_deadline or (report.get("turn_id") == turn_id
                                                      and report.get("turn_state") == "failed"):
                    return "corridor_recovery_turn_failed"
                elif monotonic() >= next_turn_refresh:
                    self._write_packet(encode_message(self._next_sequence(), "turn", recovery_turn))
                    next_turn_refresh = monotonic() + 0.1
                time.sleep(0.015)
                continue
            provider = self.segment_pose_provider or self.camera_pose_provider
            pose = provider(robot_id)
            now = monotonic()
            if now - last_visible >= RECOVERY_CAMERA_S:
                return "corridor_recovery_tracking_lost"
            if not pose or pose.get("robot_id") != robot_id or pose.get("stale") or pose.get("is_held"):
                if previous and (now - previous[1] > 0.35 or (pose and pose.get("robot_id") != robot_id)):
                    previous = None
            else:
                stamp = pose.get("last_seen", 0)
                seq = pose.get("detection_seq")
                if stopped + (PULSE_REST_S if pulses else 0.18) <= stamp <= now and now - stamp <= 0.35 and isinstance(seq, int):
                    last_visible = max(last_visible, stamp)
                    x, y, heading = pose["x_mm"], pose["y_mm"], pose.get("heading_rad")
                    if heading is None or not all(math.isfinite(v) for v in (heading, x, y)):
                        return "camera_pose_invalid"
                    stable = (previous is not None and 0 < seq - previous[0] <= 4
                              and 0 < stamp - previous[1] <= 0.35
                              and math.hypot(x-previous[2], y-previous[3]) <= 5)
                    previous = (seq, stamp, x, y)
                    if stable:
                        fraction = max(0.0, min(1.0, ((x-ax)*dx + (y-ay)*dy)/length_sq))
                        back_x, back_y = ax + fraction*dx - x, ay + fraction*dy - y
                        gap = math.hypot(back_x, back_y)
                        if gap <= 20 and in_map_bounds(x, y):
                            return "recovered"
                        if previous_gap is not None:
                            stalled = stalled + 1 if previous_gap - gap < 2 else 0
                            previous_gap = None
                        if stalled >= 3:
                            return "corridor_recovery_stalled"
                        rear_error = math.remainder(math.atan2(back_y, back_x) - heading - math.pi, math.tau)
                        if abs(rear_error) > math.radians(20):
                            if (not in_map_bounds(x, y) or (previous_turn_error is not None
                                    and previous_turn_error - abs(rear_error) < math.radians(2))):
                                return "corridor_recovery_unaligned"
                            angle = shortest_turn(rear_error)
                            turn_id = secrets.randbelow(65536)
                            turn_deadline = now + 4.0 + 12.0 * abs(angle) / math.tau
                            self.turn_reports.pop(robot_id, None)
                            recovery_turn = {
                                "robot_id": robot_id, "turn_id": turn_id, "direction": "right" if angle >= 0 else "left",
                                "angle_mrad": round(abs(angle) * 1000),
                            }
                            self._write_packet(encode_message(self._next_sequence(), "turn", recovery_turn))
                            next_turn_refresh = now + 0.1
                            previous_turn_error = abs(rear_error)
                            continue
                        if self.motion_cancel.is_set():
                            return "emergency_stop"
                        self._settle_pulse(robot_id, -SETTLE_PWM, -SETTLE_PWM, SETTLE_LEASE_MS / 1000, 2 if gap > 35 else 1)
                        stopped, previous, previous_gap = monotonic(), None, gap
                        previous_turn_error = None
                        last_visible = stopped + PULSE_REST_S
                        time.sleep(PULSE_REST_S)
                        pulses += 1
                        log.info("Corridor recovery robot=%s pulse=%s deviation=%.1f mm", robot_id, pulses, gap)
            time.sleep(0.015)

    def _execute_camera_path(self, robot_id: int, path: MotionPath) -> dict:
        if self.camera_pose_provider is None or len(path.waypoints) < 2:
            return {"status": "camera_or_path_unavailable"}
        last_frame = 0.0
        origin = path.waypoints[0]
        for index, target in enumerate(path.waypoints[1:], 1):
            if index + 1 < len(path.waypoints):
                following = path.waypoints[index + 1]
                dx, dy = target[0] - origin[0], target[1] - origin[1]
                nx, ny = following[0] - target[0], following[1] - target[1]
                # One encoder command through collinear nodes of this planned move.
                if (dx * nx + dy * ny > 0 and abs(dx * ny - dy * nx) < 1e-6
                        and origin[4] == target[4] == following[4]):
                    continue
            ax, ay, bx, by = origin[0], origin[1], target[0], target[1]
            origin = target
            segment_heading = math.atan2(by - ay, bx - ax)
            along_x, along_y = math.cos(segment_heading), math.sin(segment_heading)
            stalled_translations = 0
            settle_steps = 0
            settling_turn = False
            settle_turns = 0
            pulling_back = False
            min_dist = math.inf
            diverging_steps = 0
            intermediate = index < len(path.waypoints) - 1
            previous_translation_distance = None
            approaching = False
            driving = False
            deadline = monotonic() + 35.0
            last_seen_at = monotonic()
            stopped_at = None
            previous_stop_sample = None
            turn = None
            turn_deadline = 0.0
            turn_done_at = None
            turn_aligned_frames = 0
            turn_trims = 0
            turn_heading = None
            turn_start_heading = None
            best_distance = math.inf
            progress_at = monotonic()
            last_remaining = math.hypot(bx - ax, by - ay)
            last_grace_drive_at = 0.0
            try:
                while monotonic() < deadline:
                    if self.motion_cancel.is_set():
                        return {"status": "emergency_stop"}
                    self._read_drive_telemetry()
                    pose = self.camera_pose_provider(robot_id)
                    now = monotonic()
                    if pose and (pose.get("robot_id", robot_id) != robot_id or pose.get("is_held") or pose.get("stale")):
                        pose = None
                    stamp = pose.get("last_seen", 0) if pose else 0
                    if not pose or not last_frame < stamp <= now or now - stamp > 0.35:
                        if not pose or stamp != last_frame:
                            previous_stop_sample = None
                        if turn is not None and turn_done_at is None and now < turn_deadline:
                            self._write_packet(encode_message(self._next_sequence(), "turn", turn))
                        if now - last_seen_at >= CAMERA_LOSS_S:
                            return {"status": "camera_tracking_lost", "wp_index": index}
                        time.sleep(0.015)
                        continue
                    last_frame = stamp
                    last_seen_at = stamp
                    heading = pose.get("heading_rad")
                    x, y = pose["x_mm"], pose["y_mm"]
                    if heading is None or not all(math.isfinite(v) for v in (heading, x, y)):
                        return {"status": "camera_pose_invalid"}
                    if stopped_at is None and not settling_turn and point_to_segment_distance_mm(x, y, ax, ay, bx, by) > 90:
                        return {"status": "camera_corridor_deviation"}
                    distance = math.hypot(bx - x, by - y)
                    if stopped_at is not None:
                        # Verify from an image captured after the previous motor lease has expired.
                        if stamp < stopped_at + (PULSE_REST_S if settle_steps else 0.18):
                            time.sleep(0.008)
                            continue
                        seq = pose.get("detection_seq")
                        prev = previous_stop_sample
                        previous_stop_sample = (seq, x, y)
                        adjacent = (prev is not None and isinstance(seq, int)
                                    and prev[0] == seq - 1)
                        if not adjacent or math.hypot(x - prev[1], y - prev[2]) > 5.0:
                            time.sleep(0.008)
                            continue
                        previous_stop_sample = None
                        state = self.robot_states.get(robot_id, {})
                        if (self.last_fault or state.get("error_code") or state.get("status") in ("error", "offline")
                                or self.motion_cancel.is_set()):
                            return {"status": "emergency_stop" if self.motion_cancel.is_set() else "robot_fault"}
                        inside = in_map_bounds(x, y)
                        if intermediate:
                            lateral = abs((x-bx)*along_y - (y-by)*along_x)
                            if not inside or distance > 120 or lateral > 55:
                                return {"status": "intermediate_waypoint_missed", "wp_index": index,
                                        "error_mm": round(distance, 1)}
                            origin = (x, y, heading, *target[3:])
                        forward = shortest_turn(math.atan2(by-y, bx-x) - heading)
                        back_up = abs(forward) >= math.radians(150)
                        aligned = abs(forward) < math.radians(20) or back_up
                        tolerance = 55 if intermediate else 20
                        if distance > tolerance or not inside:
                            if settle_steps >= 20:
                                return {"status": "settle_limit", "error_mm": round(distance, 1)}
                            min_dist = min(min_dist, distance)
                            diverging_steps = diverging_steps + 1 if distance - min_dist > 12 else 0
                            if diverging_steps >= 4:
                                return {"status": "settle_turn_diverging", "wp_index": index}
                            if previous_translation_distance is not None and distance > previous_translation_distance + 5:
                                return {"status": "settle_diverging", "wp_index": index}
                            if previous_translation_distance is not None:
                                stalled_translations = (stalled_translations + 1
                                                        if previous_translation_distance - distance < 2 else 0)
                                if stalled_translations >= 3:
                                    return {"status": "settle_stuck", "error_mm": round(distance, 1)}
                            pulse_pwm = SETTLE_PWM
                            beyond = (x-bx)*along_x + (y-by)*along_y
                            lateral = abs((x-bx)*along_y - (y-by)*along_x)
                            if not intermediate:
                                if inside and distance > 75 and beyond <= 0:
                                    if lateral > 55 or (x-ax)*along_x + (y-ay)*along_y < 0:
                                        return {"status": "settle_recovery_unaligned", "wp_index": index}
                                    pulling_back = False
                                elif not inside or distance > 75:
                                    pulling_back = True
                                if inside and distance <= 60:
                                    pulling_back = False
                            previous_translation_distance = None
                            if pulling_back and (beyond <= 0 or lateral > 55 or not back_up):
                                return {"status": "settle_recovery_unaligned", "wp_index": index}
                            if not aligned:
                                if settle_turns >= 3:
                                    return {"status": "settle_recovery_unaligned", "wp_index": index}
                                settle_turns += 1
                                settling_turn = True
                                stopped_at = None
                                turn_start_heading = heading
                                turn_heading = heading + forward
                                turn_aligned_frames = turn_trims = 0
                                turn_done_at = None
                                turn_deadline = now + 4.0 + 12.0 * abs(forward) / math.tau
                                deadline = max(deadline, turn_deadline + 15.0)
                                turn = {"robot_id": robot_id, "turn_id": secrets.randbelow(65536),
                                        "direction": "right" if forward >= 0 else "left",
                                        "angle_mrad": round(abs(forward) * 1000)}
                                self.turn_reports.pop(robot_id, None)
                                self._write_packet(encode_message(self._next_sequence(), "turn", turn))
                                continue
                            left = right = -pulse_pwm if back_up else pulse_pwm
                            duration = SETTLE_LEASE_MS / 1000
                            previous_translation_distance = distance
                            settle_steps += 1
                            log.info("Settle robot=%s wp=%s step=%s dist=%.1f in_bounds=%s pwm=(%s,%s)",
                                     robot_id, index, settle_steps, distance, inside, left, right)
                            self._settle_pulse(robot_id, left, right, duration, 2 if distance > 30 else 1)
                            stopped_at = last_seen_at = monotonic()
                            continue
                        if self.on_event:
                            rstate = self.robot_states.get(robot_id, {})
                            line_bits = rstate.get("line_bits")
                            line_verified = bool(rstate.get("line_verified", False))
                            verify_status = (
                                f"CAMERA + LINE_BITS={line_bits} OK"
                                if line_verified and line_bits
                                else "CAMERA OK"
                            )
                            self.on_event({
                                "type": "waypoint_verified", "robot_id": robot_id, "wp_index": index,
                                "wp_count": len(path.waypoints), "verified_by": "camera", "status": verify_status,
                                "target_x_mm": bx, "target_y_mm": by, "x_mm": x, "y_mm": y,
                                "cam_error_mm": round(distance, 1), "settle_steps": settle_steps,
                                "line_bits": line_bits,
                                "line_verified": line_verified,
                            })
                        break
                    remaining = (bx - x) * along_x + (by - y) * along_y
                    last_remaining = remaining
                    if turn is None and (distance <= 28 or (approaching and remaining <= 0)):
                        self._drive(robot_id, 0, 0)
                        stopped_at = last_seen_at = monotonic()
                        continue
                    approaching = approaching or remaining < 115
                    lateral = (x - ax) * -along_y + (y - ay) * along_x
                    # Follow the segment axis even close to the goal, where a
                    # small lateral offset can rotate the direct bearing sharply.
                    correction = math.atan2(-lateral, max(100.0, remaining))
                    correction = max(-math.radians(12), min(math.radians(12), correction))
                    desired = segment_heading + correction
                    angle = shortest_turn(desired - heading)
                    heading_gap = abs(angle)
                    if turn is not None:
                        report = self.turn_reports.get(robot_id, {})
                        if report.get("turn_id") == turn["turn_id"]:
                            if report.get("turn_state") == "failed":
                                return {"status": "relative_turn_failed", "turn_degrees": report.get("turn_degrees")}
                            if report.get("turn_state") == "done" and turn_done_at is None:
                                turn_done_at = now
                        if now >= turn_deadline:
                            return {"status": "relative_turn_timeout"}
                        if turn_done_at is not None and stamp > turn_done_at:
                            residual = math.degrees(math.remainder(heading - turn_heading, math.tau))
                            camera_turn = math.degrees(shortest_turn(heading - turn_start_heading))
                            requested = math.degrees(turn["angle_mrad"] / 1000.0)
                            details = {
                                "turn_id": turn["turn_id"],
                                "target_deg": round(requested, 1),
                                "robot_turn_deg": report.get("turn_degrees"),
                                "camera_turn_deg": round(camera_turn, 1),
                                "heading_error_deg": round(residual, 1),
                            }
                            log.info("Camera turn check for robot %s: %s", robot_id, details)
                            if abs(residual) <= self.turn_tolerance_deg:
                                turn_aligned_frames += 1
                            else:
                                turn_aligned_frames = 0
                            if turn_aligned_frames >= 2:
                                turn = None
                                turn_done_at = None
                                if settling_turn:
                                    settling_turn = False
                                    stopped_at = last_seen_at = now
                                    previous_stop_sample = None
                                    continue
                                driving = True
                                best_distance = distance
                                progress_at = now
                            elif (turn_trims < 1
                                  and self.turn_tolerance_deg < abs(residual) <= self.turn_trim_max_deg):
                                turn_trims += 1
                                turn = {"robot_id": robot_id, "turn_id": secrets.randbelow(65536),
                                        "direction": "right" if residual < 0 else "left",
                                        "angle_mrad": max(1, round(math.radians(abs(residual)) * 1000))}
                                self.turn_reports.pop(robot_id, None)
                                turn_start_heading = heading
                                turn_done_at = None
                                turn_aligned_frames = 0
                                turn_deadline = now + 3.0
                                deadline = max(deadline, turn_deadline + 15.0)
                                log.info("Quay bu tinh robot %s: %.1f deg", robot_id, -residual)
                            elif now - turn_done_at >= self.camera_turn_verify_timeout_s:
                                return {"status": "camera_turn_mismatch", **details}
                        if turn is not None:
                            if turn_done_at is None:
                                self._write_packet(encode_message(self._next_sequence(), "turn", turn))
                            time.sleep(0.015)
                            continue

                    if not driving and heading_gap > math.radians(self.turn_tolerance_deg):
                        driving = False
                        turn = {"robot_id": robot_id, "turn_id": secrets.randbelow(65536),
                                "direction": "right" if angle >= 0 else "left", "angle_mrad": round(abs(angle) * 1000)}
                        self.turn_reports.pop(robot_id, None)
                        turn_heading = desired
                        turn_aligned_frames = 0
                        turn_start_heading = heading
                        turn_deadline = now + 4.0 + 12.0 * abs(angle) / math.tau
                        deadline = max(deadline, turn_deadline + 15.0)
                        self._write_packet(encode_message(self._next_sequence(), "turn", turn))
                    else:
                        driving = True
                        outcome = self._run_encoder_segment(robot_id, distance, ax, ay, bx, by)
                        if outcome == "camera_corridor_deviation":
                            outcome = self._recover_corridor(robot_id, ax, ay, bx, by)
                            if outcome == "recovered":
                                driving = approaching = False
                                last_frame = last_seen_at = monotonic()
                                continue
                        if intermediate and outcome == "camera_waypoint_timeout":
                            self._drive(robot_id, 0, 0)
                            log.warning("Segment timed out; checking stopped camera pose wp=%s", index)
                        elif outcome != "arrived":
                            return {"status": outcome, "wp_index": index}
                        stopped_at = last_seen_at = monotonic()
                    time.sleep(0.015)
                else:
                    return {"status": "camera_waypoint_timeout"}
            finally:
                self._drive(robot_id, 0, 0)
        return {"status": "completed", "ack": {
            "x_mm": x, "y_mm": y, "yaw_rad": heading,
        }}

    def execute(self, robot_id: int, path: MotionPath, move_id: int = 0) -> dict:
        """Send each waypoint in the path, monitor in-transit pose, and verify closed-loop after each waypoint."""
        if self.camera_control:
            self._camera_watch(robot_id)
            try:
                result = self._execute_camera_path(robot_id, path)
            finally:
                self._camera_watch(None)
            if result["status"] == "robot_fault":
                fault = self.last_fault or {}
                code = self.robot_states.get(robot_id, {}).get("error_code")
                if fault.get("message"):
                    result["message"] = fault["message"]
                elif code:
                    result["message"] = robot_fault_text(robot_id, code)
            if result["status"] != "completed":
                logging.getLogger(__name__).warning(
                    "Camera motion stopped for robot %s: %s", robot_id, result
                )
                if str(result.get("status", "")).startswith("camera_"):
                    self._camera_dump(robot_id, str(result["status"]))
            return result
        last_ack_payload: Dict[str, Any] = {}
        verifications: List[Dict[str, Any]] = []

        for index, waypoint in enumerate(path.waypoints):
            segment: Optional[Tuple[float, float, float, float]] = None
            if index > 0:
                prev_wp = path.waypoints[index - 1]
                dx = float(waypoint[0]) - float(prev_wp[0])
                dy = float(waypoint[1]) - float(prev_wp[1])
                segment = (float(prev_wp[0]), float(prev_wp[1]), float(waypoint[0]), float(waypoint[1]))
                if math.hypot(dx, dy) > 1e-6:
                    heading_mrad = int(round(math.atan2(dy, dx) * 1000))
                else:
                    heading_mrad = int(round(float(waypoint[2]) * 1000))
            else:
                heading_mrad = int(round(float(waypoint[2]) * 1000))

            step_res = self.send_single_waypoint(
                robot_id=robot_id,
                move_id=move_id,
                waypoint_index=index,
                waypoint_count=len(path.waypoints),
                x_mm=float(waypoint[0]),
                y_mm=float(waypoint[1]),
                heading_mrad=heading_mrad,
                segment=segment,
            )
            ack_status = step_res.get("status")
            if ack_status not in ("completed", "reached"):
                return {
                    "status": ack_status or "error",
                    "sequence": step_res.get("sequence"),
                    "waypoint_index": index,
                    "ack": step_res.get("ack", {}),
                }

            last_ack_payload = dict(step_res.get("ack", {}))
            # Bổ sung trạng thái line_bits / line_verified mới nhất từ gói robot_status vừa nhận nếu gói ACK không mang kèm
            cached_state = self.robot_states.get(robot_id)
            if isinstance(cached_state, dict):
                for k in ("line_state", "line_bits", "line_contrast_ok", "line_verified"):
                    if last_ack_payload.get(k) is None and cached_state.get(k) is not None:
                        last_ack_payload[k] = cached_state[k]

            # Closed-loop post-waypoint verification hook (bỏ qua wp_index == 0 vì wp 0 chỉ đồng bộ gốc tọa độ)
            if index > 0 and callable(self.on_waypoint_ack):
                verify_res = self.on_waypoint_ack(
                    robot_id,
                    index,
                    len(path.waypoints),
                    (float(waypoint[0]), float(waypoint[1]), heading_mrad / 1000.0),
                    last_ack_payload,
                )
                if isinstance(verify_res, dict):
                    verifications.append(verify_res)
                    if not verify_res.get("ok", True):
                        return {
                            "status": str(verify_res.get("reason", "VERIFICATION_FAILED")),
                            "waypoint_index": index,
                            "verification": verify_res,
                            "ack": last_ack_payload,
                        }
                    if isinstance(verify_res.get("ack"), dict):
                        last_ack_payload = dict(verify_res["ack"])

        return {
            "status": "completed",
            "ack": last_ack_payload,
            "verifications": verifications,
        }

    def set_led(self, robot_id: int, r: int, g: int, b: int, brightness: int = 200) -> bool:
        """Dat mau 5 LED tren xe: Pi -> Coordinator (set_led) -> ESP-NOW ROBOT_CMD_SET_LED."""
        sequence = self._next_sequence()
        packet = led_color_message(sequence, robot_id, r, g, b, brightness)
        try:
            self._write_packet(packet)
        except Exception:
            return False
        return self._wait_for_ack(sequence)

    def ping_robot(self, robot_id: int, timeout_s: float = 0.6) -> bool:
        """Gửi gói tin khởi động/kiểm tra (ROBOT_CMD_PING) tới xe robot_id và chờ PONG."""
        sequence = self._next_sequence()
        packet = ping_message(sequence, robot_id)
        old_timeout = self.ack_timeout_s
        self.ack_timeout_s = timeout_s
        try:
            self._write_packet(packet)
            return self._wait_for_ack(sequence)
        except Exception:
            return False
        finally:
            self.ack_timeout_s = old_timeout

    def ping_roster(self, timeout_s: float = 0.8) -> Dict[str, Any]:
        """Điểm danh đồng loạt cả 6 xe (robot_id=0) trong 1 cửa sổ 400ms."""
        sequence = self._next_sequence()
        packet = ping_message(sequence, 0)
        old_timeout = self.ack_timeout_s
        self.ack_timeout_s = timeout_s
        try:
            self._write_packet(packet)
            envelope = self._wait_for_ack_envelope(sequence)
            if envelope is not None and ("online_ids" in envelope.payload or "missing_ids" in envelope.payload):
                online_ids = [int(x) for x in envelope.payload.get("online_ids", []) if 1 <= int(x) <= 6]
                missing_ids = [int(x) for x in envelope.payload.get("missing_ids", []) if 1 <= int(x) <= 6]
                return {
                    "status": str(envelope.payload.get("status", "completed")),
                    "active_peers": int(envelope.payload.get("active_peers", len(online_ids))),
                    "total_robots": int(envelope.payload.get("total_robots", 6)),
                    "online_ids": online_ids,
                    "missing_ids": missing_ids,
                }
        except Exception:
            pass
        finally:
            self.ack_timeout_s = old_timeout

        # Fallback: nếu firmware Coordinator cũ chưa trả mảng online_ids, quét từng xe 1..6
        online_ids: List[int] = []
        missing_ids: List[int] = []
        for rid in range(1, 7):
            if self.ping_robot(rid, timeout_s=min(0.45, timeout_s)):
                online_ids.append(rid)
            else:
                missing_ids.append(rid)
        self.last_roster = {
            "active_peers": len(online_ids),
            "total_robots": 6,
            "online_ids": online_ids,
            "missing_ids": missing_ids,
        }
        return {"status": "completed", **self.last_roster}

    def emergency_stop(self) -> None:
        self.motion_cancel.set()
        sequence = self._next_sequence()
        try:
            self._write_packet(encode_message(sequence, "emergency_stop", {"scope": "all"}))
        except Exception:
            return None


def open_serial_transport(device: str, baudrate: int = 115200, timeout_s: float = 0.05) -> SerialCoordinatorTransport:
    """Open a pyserial device only when hardware mode is requested.

    Disables RTS/DTR so the CH340 USB-UART bridge does not hold ESP32-CAM / ESP32 Coordinator in reset.
    """
    try:
        import serial
    except ImportError as error:
        raise RuntimeError("install the optional 'pyserial' package for hardware mode") from error
    ser = serial.Serial(port=None, baudrate=baudrate, timeout=timeout_s, dsrdtr=False, rtscts=False)
    ser.rts = False
    ser.dtr = False
    ser.port = device
    ser.open()
    time.sleep(2.5)
    ser.reset_input_buffer()
    return SerialCoordinatorTransport(ser, camera_control=True)
