"""USB Serial transport from Raspberry Pi to the ESP32 Coordinator (UART0 / CH340)."""

import json
import logging
import math
import secrets
import time
from dataclasses import dataclass, field
from time import monotonic
from threading import Event
from typing import Any, Callable, Dict, List, Optional, Tuple, Union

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
    camera_drive_grace_s: float = 0.95
    camera_turn_verify_timeout_s: float = 0.75
    turn_tolerance_deg: float = 5.5
    turn_trim_max_deg: float = 12.0
    cruise_pwm: int = 50
    approach_pwm: int = 45
    glare_crawl_pwm: int = 50
    camera_diagnostics: Optional[Any] = None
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

    def _read_drive_telemetry(self) -> None:
        # Đọc tối đa 4 gói có sẵn trong bộ đệm UART mỗi chu kỳ để bắt kịp
        # chuyển tiếp cảm biến line (11011 -> 10001 -> 00000) mà không làm trễ lease.
        for _ in range(4):
            if not getattr(self.serial_port, "in_waiting", 0):
                break
            line = self.serial_port.readline()
            if not line:
                break
            try:
                message = decode_message(line)
            except ProtocolError:
                continue
            self._emit_packet_trace("RX", line)
            if message.message_type in ("robot_status", "system_info", "fault"):
                self._handle_async_message(message)

    def _execute_camera_path(self, robot_id: int, path: MotionPath) -> dict:
        if self.camera_pose_provider is None or len(path.waypoints) < 2:
            return {"status": "camera_or_path_unavailable"}
        last_frame = 0.0
        for index, (origin, target) in enumerate(zip(path.waypoints, path.waypoints[1:]), 1):
            ax, ay, bx, by = origin[0], origin[1], target[0], target[1]
            segment_heading = math.atan2(by - ay, bx - ax)
            along_x, along_y = math.cos(segment_heading), math.sin(segment_heading)
            approaching = False
            saw_mid_line = False
            driving = False
            deadline = monotonic() + 35.0
            last_seen_at = monotonic()
            stopped_at = None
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
                    stamp = pose.get("last_seen", 0) if pose else 0
                    if not pose or not last_frame < stamp <= now or now - stamp > 0.35:
                        gap_s = now - last_seen_at
                        in_straight_line_cruise = (
                            driving and not approaching and turn is None and stopped_at is None
                        )
                        loss_limit_s = 0.50 + (self.camera_drive_grace_s if in_straight_line_cruise else 0.0)
                        if gap_s >= loss_limit_s:
                            return {
                                "status": "camera_tracking_lost",
                                "wp_index": index,
                                "camera_gap_ms": round(1000 * gap_s),
                                "camera_pose": "missing" if not pose else
                                               "repeated" if stamp <= last_frame else "invalid_timestamp",
                            }
                        if (
                            in_straight_line_cruise
                            and gap_s >= 0.22
                            and (gap_s - 0.22) <= self.camera_drive_grace_s
                            and last_remaining > 35.0
                            and (now - last_grace_drive_at) >= 0.12
                        ):
                            self._drive(robot_id, self.glare_crawl_pwm, self.glare_crawl_pwm, line=True, lease_ms=180)
                            last_grace_drive_at = now
                        time.sleep(0.008 if approaching else 0.015)
                        continue
                    last_frame = stamp
                    last_seen_at = now
                    heading = pose.get("heading_rad")
                    x, y = pose["x_mm"], pose["y_mm"]
                    if heading is None or not all(math.isfinite(v) for v in (heading, x, y)):
                        return {"status": "camera_pose_invalid"}
                    if point_to_segment_distance_mm(x, y, ax, ay, bx, by) > 90:
                        return {"status": "camera_corridor_deviation"}
                    distance = math.hypot(bx - x, by - y)
                    is_final_wp = (index == len(path.waypoints) - 1)
                    pass_through = False
                    if not is_final_wp:
                        next_wp = path.waypoints[index + 1]
                        if isinstance(next_wp, dict):
                            nx, ny = float(next_wp["x_mm"]), float(next_wp["y_mm"])
                        elif hasattr(next_wp, "x_mm"):
                            nx, ny = float(next_wp.x_mm), float(next_wp.y_mm)
                        else:
                            nx, ny = float(next_wp[0]), float(next_wp[1])
                        next_seg_heading = math.atan2(ny - by, nx - bx)
                        if abs(math.degrees(math.remainder(next_seg_heading - segment_heading, math.tau))) < 25.0:
                            pass_through = True

                    if stopped_at is not None:
                        # Verify from an image captured after the previous motor lease has expired.
                        if stamp < stopped_at + 0.38:
                            continue
                        if distance > 55:
                            return {"status": "camera_stopped_outside_target"}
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
                                "cam_error_mm": round(distance, 1),
                                "line_bits": line_bits,
                                "line_verified": line_verified,
                            })
                        break
                    remaining = (bx - x) * along_x + (by - y) * along_y
                    last_remaining = remaining
                    if pass_through:
                        if turn is None and remaining <= 25.0:
                            if self.on_event:
                                rstate = self.robot_states.get(robot_id, {})
                                self.on_event({
                                    "type": "waypoint_verified", "robot_id": robot_id, "wp_index": index,
                                    "wp_count": len(path.waypoints), "verified_by": "camera",
                                    "status": "PASS_THROUGH OK",
                                    "x_mm": round(x, 1), "y_mm": round(y, 1),
                                    "heading_deg": round(math.degrees(heading), 1),
                                    "line_bits": rstate.get("line_bits"),
                                    "line_verified": bool(rstate.get("line_verified", False)),
                                })
                            break
                    else:
                        if turn is None and (distance <= 26 or (approaching and remaining <= 22.0)):
                            self._drive(robot_id, 0, 0)
                            stopped_at = monotonic()
                            continue
                        rstate_now = self.robot_states.get(robot_id, {})
                        cur_line_bits = str(rstate_now.get("line_bits") or "").strip()
                        if cur_line_bits in ("11011", "11001", "10011"):
                            saw_mid_line = True
                        ir_node_edge = saw_mid_line and cur_line_bits in ("10001", "00000") and remaining < 240.0
                        approaching = approaching or remaining < 125 or ir_node_edge
                    lateral = (x - ax) * -along_y + (y - ay) * along_x
                    # Follow the segment axis even close to the goal, where a
                    # small lateral offset can rotate the direct bearing sharply.
                    correction = math.atan2(-lateral, max(100.0, remaining))
                    correction = max(-math.radians(12), min(math.radians(12), correction))
                    desired = segment_heading + correction
                    clockwise = (desired - heading) % math.tau
                    heading_gap = min(clockwise, math.tau - clockwise)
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
                            camera_turn = math.degrees((heading - turn_start_heading) % math.tau)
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
                            if turn_aligned_frames >= 1:
                                turn = None
                                turn_done_at = None
                                driving = True
                                best_distance = distance
                                progress_at = now
                            elif (turn_trims < 1
                                  and -self.turn_trim_max_deg <= residual < -self.turn_tolerance_deg):
                                # Firmware chỉ quay theo chiều kim đồng hồ: chỉ bù được khi xe quay THIẾU.
                                turn_trims += 1
                                turn = {"robot_id": robot_id, "turn_id": secrets.randbelow(65536),
                                        "direction": "right",
                                        "angle_mrad": max(1, round(math.radians(-residual) * 1000))}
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

                    segment_err_rad = math.remainder(heading - segment_heading, math.tau)
                    segment_error_deg = math.degrees(segment_err_rad)
                    lat_now = (x - ax) * -along_y + (y - ay) * along_x
                    # Nếu xe lệch < 35 mm và góc lái đang hướng NGƯỢC lại để hồi về tâm line
                    # (ví dụ ngay sau khi thoát vòng tròn nút trung gian B1/B2), nới ngưỡng lên 31 độ.
                    max_heading_dev = 38.0
                    if driving and abs(segment_error_deg) > max_heading_dev:
                        rlog = self.robot_states.get(robot_id, {})
                        log.warning(
                            "Heading dev robot %s: err=%.1f deg, lat=%.1f mm, rem=%.1f mm, line_bits=%s",
                            robot_id, segment_error_deg, lat_now, remaining, rlog.get("line_bits"),
                        )
                        return {"status": "camera_line_heading_deviation",
                                "heading_error_deg": round(segment_error_deg, 1), "wp_index": index}

                    if not driving and heading_gap > math.radians(14) and clockwise <= math.radians(325):
                        driving = False
                        step_turn = min(clockwise, math.radians(175))
                        turn = {"robot_id": robot_id, "turn_id": secrets.randbelow(65536),
                                "direction": "right", "angle_mrad": round(step_turn * 1000)}
                        self.turn_reports.pop(robot_id, None)
                        turn_heading = math.remainder(heading + step_turn, math.tau)
                        turn_aligned_frames = 0
                        turn_start_heading = heading
                        turn_deadline = now + 4.0 + 12.0 * step_turn / math.tau
                        deadline = max(deadline, turn_deadline + 15.0)
                        self._write_packet(encode_message(self._next_sequence(), "turn", turn))
                    else:
                        driving = True
                        if distance < best_distance - 8:
                            progress_at = now
                            best_distance = distance
                        if now - progress_at > 2.5:
                            return {"status": "camera_forward_stalled"}
                        pwm = self.approach_pwm if approaching else self.cruise_pwm
                        self._drive(robot_id, pwm, pwm,
                                    line=True, lease_ms=150 if approaching else 350)
                    time.sleep(0.008 if approaching else 0.015)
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
