"""Authoritative Three Men's Morris backend for the Raspberry Pi.

The backend owns game state and emits frontend-facing events. Hardware transport
is injected so simulation can be tested without a camera, serial port, or robot.
"""

from collections import deque
from dataclasses import dataclass, field, replace
import logging
import math
import time
from time import monotonic
from typing import Any, Callable, Dict, List, Optional, Set, Tuple, Union

log = logging.getLogger(__name__)

from .board_model import (
    BAY_ENTRY_NODES,
    BOARD_NEIGHBORS,
    Board,
    GraphNode,
    NODE_LABELS,
    PHYSICAL_BAYS_MM,
    Player,
    PointMm,
    initial_heading_rad,
)
from .board_planner import (
    CooperativeMovePlan,
    MotionPath,
    bay_node_name,
    direct_move_trajectory,
    graph_route_to_trajectory,
    parse_bay_id,
    plan_cooperative_line_move,
    plan_node_route,
    pose_to_node_trajectory,
    resolve_graph_node_mm,
    route_to_trajectory,
)
from .minimax import DEFAULT_EXPERIENCE, ExperienceMemory, MinimaxDecision, choose_move
from .morris_game import GameState, IllegalMove, Move, apply_move, new_game

Event = Dict[str, Any]
EventSink = Callable[[Event], None]


DEFAULT_BOARD_NODES_MM: Dict[int, PointMm] = {
    0: (0.0, 0.0),
    1: (450.0, 0.0),
    2: (900.0, 0.0),
    3: (0.0, 450.0),
    4: (450.0, 450.0),
    5: (900.0, 450.0),
    6: (0.0, 900.0),
    7: (450.0, 900.0),
    8: (900.0, 900.0),
}

DEFAULT_BAYS_MM: Dict[int, PointMm] = dict(PHYSICAL_BAYS_MM)

MOTION_SPEED_MM_S = 115.0
ODOM_VERIFY_TOL_MM = 35.0
CAMERA_VERIFY_TOL_MM = 40.0
CAMERA_HEADING_VERIFY_TOL_RAD = 0.28   # ~16 do: dung sai goc huong Camera ArUco sau thao tac
CAMERA_SETTLE_WAIT_S = 0.15
CAMERA_FRESH_MAX_AGE_S = 0.5


def _wrap_angle_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class RobotRuntime:
    robot_id: int
    team: int
    status: str = "idle"
    current_node: Optional[int] = None
    battery: Optional[int] = None
    rssi_dbm: Optional[int] = None
    speed_pwm: Optional[int] = None
    position: str = "BAY"
    x_mm: float = 0.0
    y_mm: float = 0.0
    heading_rad: float = 0.0
    tick_a: Optional[int] = None
    tick_b: Optional[int] = None
    line_state: Optional[int] = None
    line_bits: Optional[str] = None
    line_verified: Optional[bool] = None
    led_color: Optional[str] = None

    def __post_init__(self) -> None:
        if self.x_mm == 0.0 and self.y_mm == 0.0 and self.current_node is None:
            bay = DEFAULT_BAYS_MM.get(self.robot_id, (0.0, 0.0))
            self.x_mm = float(bay[0])
            self.y_mm = float(bay[1])
            self.heading_rad = initial_heading_rad(self.robot_id)

    @property
    def bay_id(self) -> str:
        return f"BAY-{self.robot_id}"


class SimulationTransport:
    """Transport that acknowledges commands immediately for offline demos."""

    def execute(self, robot_id: int, path: MotionPath, move_id: int = 0) -> Dict[str, Any]:
        return {"robot_id": robot_id, "status": "completed", "path": path, "move_id": move_id}

    def emergency_stop(self) -> None:
        return None


@dataclass
class MorrisBackend:
    board_nodes_mm: Dict[int, PointMm] = field(default_factory=lambda: dict(DEFAULT_BOARD_NODES_MM))
    bays_mm: Dict[int, PointMm] = field(default_factory=lambda: dict(DEFAULT_BAYS_MM))
    transport: Any = field(default_factory=SimulationTransport)
    camera: Any = None
    event_sinks: List[EventSink] = field(default_factory=list)
    mode: str = "pva"
    player_team: int = 1
    first_player: int = 1
    state: GameState = field(default_factory=new_game)
    move_id: int = 0
    sequence: int = 0
    moving_robot_id: Optional[int] = None
    robots: Dict[int, RobotRuntime] = field(default_factory=dict)
    camera_online: bool = False
    camera_fps: float = 0.0
    board_detected: bool = False
    camera_confidence: float = 0.0
    camera_board: List[Optional[int]] = field(default_factory=lambda: [None] * 9)
    camera_robot_poses: Dict[str, Dict[str, Any]] = field(default_factory=dict)
    team_colors: Dict[int, str] = field(default_factory=lambda: {1: "#00ffff", 2: "#f97316"})
    last_error: Optional[str] = None
    physical_position_valid: bool = True
    verify_settle_wait_s: float = CAMERA_SETTLE_WAIT_S
    experience: ExperienceMemory = field(default_factory=lambda: DEFAULT_EXPERIENCE)
    match_history: List[Tuple[Board, int, Optional[int], int]] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.robots:
            self.robots = {
                robot_id: RobotRuntime(
                    robot_id=robot_id,
                    team=1 if robot_id <= 3 else 2,
                    x_mm=self.bays_mm[robot_id][0],
                    y_mm=self.bays_mm[robot_id][1],
                    heading_rad=initial_heading_rad(robot_id),
                    led_color="#00ffff" if robot_id <= 3 else "#f97316",
                )
                for robot_id in range(1, 7)
            }
        self._bind_transport_callbacks(self.transport)

    def _bind_transport_callbacks(self, transport_obj: Any) -> None:
        if transport_obj is None or isinstance(transport_obj, SimulationTransport):
            return
        if hasattr(transport_obj, "on_packet"):
            transport_obj.on_packet = self._on_coordinator_packet
        if hasattr(transport_obj, "on_event") and getattr(transport_obj, "on_event", None) is None:
            transport_obj.on_event = self._on_coordinator_async_event
        if hasattr(transport_obj, "on_waypoint_ack"):
            transport_obj.on_waypoint_ack = self._verify_waypoint_closed_loop
        if hasattr(transport_obj, "camera_pose_provider"):
            transport_obj.camera_pose_provider = self._fresh_camera_pose_for_robot
        if hasattr(transport_obj, "segment_pose_provider"):
            transport_obj.segment_pose_provider = self._segment_camera_pose
        if hasattr(transport_obj, "camera_diagnostics"):
            transport_obj.camera_diagnostics = self._camera_diagnostics_proxy()

    def _segment_camera_pose(self, robot_id):
        if hasattr(self.camera, "get_segment_pose"):
            return self.camera.get_segment_pose(robot_id)
        return self._fresh_camera_pose_for_robot(robot_id)

    def _camera_diagnostics_proxy(self) -> Any:
        """Cầu nối động tới CameraService hiện tại (watch_robot + dump_diagnostics 500 ms)."""
        from types import SimpleNamespace

        def watch_robot(robot_id: Optional[int]) -> None:
            cam = self.camera
            if cam is not None and hasattr(cam, "watch_robot"):
                cam.watch_robot(robot_id)

        def dump_diagnostics(reason: str, robot_id: Optional[int] = None) -> Any:
            cam = self.camera
            if cam is not None and hasattr(cam, "dump_diagnostics"):
                return cam.dump_diagnostics(reason, robot_id)
            return None

        return SimpleNamespace(watch_robot=watch_robot, dump_diagnostics=dump_diagnostics)

    def _fresh_camera_pose_for_robot(self, robot_id: int) -> Optional[Dict[str, Any]]:
        """Lấy dữ liệu Camera ArUco tươi (đã bù chiều cao 60mm, tuyệt đối bỏ qua HOLD_TTL_S stale)."""
        cam = self.camera
        if cam is None:
            return None
        if hasattr(cam, "get_fresh_robot_pose"):
            fresh = cam.get_fresh_robot_pose(robot_id, max_age_s=CAMERA_FRESH_MAX_AGE_S)
            return dict(fresh) if isinstance(fresh, dict) else None
        if hasattr(cam, "status"):
            st = dict(cam.status())
            if not bool(st.get("calibrated", False)):
                return None
            poses = st.get("robot_poses") or {}
            p = poses.get(str(robot_id)) or poses.get(robot_id)
            if isinstance(p, dict) and not bool(p.get("stale", False)):
                last_seen = p.get("last_seen")
                if last_seen is not None and (monotonic() - float(last_seen)) > CAMERA_FRESH_MAX_AGE_S:
                    return None
                if p.get("x_mm") is not None and p.get("y_mm") is not None:
                    return dict(p)
        return None

    def _match_board_node_index(self, x_mm: float, y_mm: float, tol_mm: float = 45.0) -> Optional[int]:
        """Xác định điểm đích (x_mm, y_mm) có phải là một nút trên bàn cờ 0..8 hay không (loại trừ bãi đỗ)."""
        for nid, (nx, ny) in self.board_nodes_mm.items():
            if math.hypot(float(x_mm) - float(nx), float(y_mm) - float(ny)) <= tol_mm:
                return int(nid)
        return None

    @staticmethod
    def _classify_board_node_kind(node_idx: Optional[int]) -> str:
        if node_idx is None:
            return "NODE_BAY"
        if node_idx == 4:
            return "NODE_CENTER"
        if node_idx in (0, 2, 6, 8):
            return "NODE_CORNER"
        return "NODE_EDGE"

    @staticmethod
    def _evaluate_line_bits_for_board_node(
        node_idx: Optional[int],
        target_heading_rad: float,
        line_bits: Optional[str],
        line_verified: Optional[bool],
    ) -> Tuple[Optional[bool], str]:
        """Kiểm tra trạng thái 5 mắt TCRT5000L khi xe dừng tại nút bàn cờ 0..8.

        Trả về `(None, "no_telemetry")` nếu gói phản hồi từ phần cứng cũ chưa gửi `line_bits`/`line_verified`.
        """
        bits = str(line_bits).strip() if isinstance(line_bits, str) else ""
        has_bits = len(bits) == 5 and all(c in ("0", "1") for c in bits)
        if not has_bits and line_verified is None:
            return None, "no_telemetry"
        if node_idx is None:
            return True, "staging_bay_exempt"
        if line_verified is True:
            return True, f"firmware_verified({bits or 'ok'})"
        if line_verified is False:
            if bits == "11111":
                return False, "all_white_pointing_outside_line(11111)"
            return False, f"firmware_line_unverified({bits or 'unmatched'})"

        # Nếu chỉ có chuỗi `line_bits` mà không có cờ `line_verified` tường minh:
        if bits == "11111":
            return False, "all_white_pointing_outside_line(11111)"
        core3 = bits[1:4]
        if node_idx == 4:  # B2 NODE_CENTER
            ok = "0" in core3
            return ok, f"center_core({bits})"
        if node_idx in (0, 2, 6, 8):  # NODE_CORNER
            a = abs(_wrap_angle_rad(target_heading_rad))
            is_diag = abs(a - math.pi / 4.0) < 0.38 or abs(a - 3.0 * math.pi / 4.0) < 0.38
            if is_diag:
                ok = core3 in ("101", "001", "100", "000")
            else:
                ok = bits not in ("11111", "11100", "00111", "11110", "01111") and (
                    core3 in ("101", "001", "100") or bits[2] == "0"
                )
            return ok, f"corner_check({bits})"
        # NODE_EDGE (B1, B3, A2, C2)
        ok = bits in ("11011", "10011", "11001", "10001") or (
            bits[2] == "0" and bits not in ("11100", "00111")
        )
        return ok, f"edge_check({bits})"

    def _verify_waypoint_closed_loop(
        self,
        robot_id: int,
        waypoint_index: int,
        waypoint_count: int,
        target_pose: Tuple[float, float, float],
        ack_payload: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Nghiệm thu kép khép kín (Camera ArUco tươi + Bitmask 5 mắt cảm biến line + Odometry) sau mỗi waypoint (index > 0)."""
        target_x, target_y, target_heading = float(target_pose[0]), float(target_pose[1]), float(target_pose[2])
        robot = self.robots.get(robot_id)
        target_board_node = self._match_board_node_index(target_x, target_y)
        node_label = NODE_LABELS[target_board_node] if target_board_node is not None else "BAY/PATH"
        node_kind = self._classify_board_node_kind(target_board_node)

        # Cập nhật trạng thái cảm biến line từ gói ACK / robot_status
        line_bits = ack_payload.get("line_bits")
        line_verified_flag = ack_payload.get("line_verified")
        line_state_val = ack_payload.get("line_state")
        if robot is not None:
            if line_state_val is not None:
                robot.line_state = int(line_state_val)
            if isinstance(line_bits, str):
                robot.line_bits = line_bits
            if line_verified_flag is not None:
                robot.line_verified = bool(line_verified_flag)

        line_ok, line_detail = self._evaluate_line_bits_for_board_node(
            target_board_node,
            target_heading,
            line_bits if isinstance(line_bits, str) else None,
            bool(line_verified_flag) if line_verified_flag is not None else None,
        )

        # Cập nhật pose odometry từ gói ACK (nếu có)
        odom_x = ack_payload.get("x_mm")
        odom_y = ack_payload.get("y_mm")
        odom_yaw = ack_payload.get("yaw_rad")
        odom_err_mm: Optional[float] = None
        odom_ok = True
        if odom_x is not None and odom_y is not None:
            odom_err_mm = math.hypot(float(odom_x) - target_x, float(odom_y) - target_y)
            odom_ok = odom_err_mm <= ODOM_VERIFY_TOL_MM
            if robot is not None:
                robot.x_mm = float(odom_x)
                robot.y_mm = float(odom_y)
                if odom_yaw is not None:
                    robot.heading_rad = float(odom_yaw)
                if ack_payload.get("tick_A") is not None:
                    robot.tick_a = int(ack_payload["tick_A"])
                if ack_payload.get("tick_B") is not None:
                    robot.tick_b = int(ack_payload["tick_B"])

        # Bước 2: Chờ ~150ms để camera cập nhật frame mới sau khi xe vừa phanh dừng (chỉ chờ khi có camera)
        cam_pose: Optional[Dict[str, Any]] = None
        if self.camera is not None:
            if self.verify_settle_wait_s > 0:
                time.sleep(self.verify_settle_wait_s)
            cam_pose = self._fresh_camera_pose_for_robot(robot_id)

        if cam_pose is not None:
            cam_x = float(cam_pose["x_mm"])
            cam_y = float(cam_pose["y_mm"])
            cam_heading_rad = (
                float(cam_pose["heading_rad"])
                if cam_pose.get("heading_rad") is not None
                else (float(odom_yaw) if odom_yaw is not None else target_heading)
            )
            cam_err_mm = math.hypot(cam_x - target_x, cam_y - target_y)
            cam_heading_err_rad = abs(_wrap_angle_rad(cam_heading_rad - target_heading))
            cam_heading_ok = cam_heading_err_rad <= CAMERA_HEADING_VERIFY_TOL_RAD

            if cam_err_mm <= CAMERA_VERIFY_TOL_MM:
                if robot is not None:
                    robot.x_mm = cam_x
                    robot.y_mm = cam_y
                    robot.heading_rad = cam_heading_rad

                if target_board_node is not None and line_ok is True:
                    status_badge = f"CAMERA + LINE_BITS={line_bits or 'OK'} OK"
                    verified_by = "camera+line+odom"
                    log.info(
                        "[DUAL-VERIFY] Robot %d at %s (%s): %s | cam_err=%.1fmm heading_err=%.1fdeg (%s)",
                        robot_id,
                        node_label,
                        node_kind,
                        status_badge,
                        cam_err_mm,
                        math.degrees(cam_heading_err_rad),
                        line_detail,
                    )
                elif target_board_node is not None and line_ok is False:
                    status_badge = "CAMERA OK / LINE UNVERIFIED"
                    verified_by = "camera_only_line_warn"
                    warn_msg = (
                        f"camera_ok_but_line_unverified:{node_label}({node_kind}):"
                        f"bits={line_bits or 'N/A'}:{line_detail}"
                    )
                    log.warning(
                        "[DUAL-VERIFY] Robot %d at %s (%s): Camera ArUco OK (err=%.1fmm, heading_err=%.1fdeg) "
                        "nhưng đầu dò line chưa bắt chuẩn vạch (%s, line_bits=%s)",
                        robot_id,
                        node_label,
                        node_kind,
                        cam_err_mm,
                        math.degrees(cam_heading_err_rad),
                        line_detail,
                        line_bits,
                    )
                    self._emit(
                        "transit_warning",
                        robot_id=robot_id,
                        node=node_label,
                        node_kind=node_kind,
                        line_bits=line_bits,
                        line_verified=False,
                        cam_error_mm=round(cam_err_mm, 1),
                        heading_error_deg=round(math.degrees(cam_heading_err_rad), 1),
                        message=warn_msg,
                    )
                else:
                    status_badge = "CAMERA+ODOM OK"
                    verified_by = "camera+odom"

                if target_board_node is not None and not cam_heading_ok:
                    log.warning(
                        "[DUAL-VERIFY] Robot %d at %s: góc hướng Camera lệch %.1f deg so với mục tiêu %.1f deg",
                        robot_id,
                        node_label,
                        math.degrees(cam_heading_err_rad),
                        math.degrees(target_heading),
                    )

                self._emit(
                    "waypoint_verified",
                    robot_id=robot_id,
                    wp_index=waypoint_index,
                    wp_count=waypoint_count,
                    node=node_label,
                    node_kind=node_kind,
                    status=status_badge,
                    verified_by=verified_by,
                    target_x_mm=round(target_x, 1),
                    target_y_mm=round(target_y, 1),
                    x_mm=round(cam_x, 1),
                    y_mm=round(cam_y, 1),
                    cam_error_mm=round(cam_err_mm, 1),
                    cam_heading_error_deg=round(math.degrees(cam_heading_err_rad), 1),
                    cam_heading_ok=cam_heading_ok,
                    odom_error_mm=round(odom_err_mm, 1) if odom_err_mm is not None else None,
                    line_bits=line_bits,
                    line_verified=line_ok,
                )
                return {
                    "ok": True,
                    "verified_by": verified_by,
                    "cam_error_mm": round(cam_err_mm, 1),
                    "cam_heading_error_deg": round(math.degrees(cam_heading_err_rad), 1),
                    "cam_heading_ok": cam_heading_ok,
                    "odom_error_mm": round(odom_err_mm, 1) if odom_err_mm is not None else None,
                    "line_bits": line_bits,
                    "line_verified": line_ok,
                    "ack": ack_payload,
                }

            # Camera đo thấy xe lệch > 40mm -> Thực hiện tối đa 1 lần corrective micro-waypoint
            self._emit(
                "waypoint_verified",
                robot_id=robot_id,
                wp_index=waypoint_index,
                wp_count=waypoint_count,
                status="CORRECTING",
                verified_by="correcting",
                target_x_mm=round(target_x, 1),
                target_y_mm=round(target_y, 1),
                x_mm=round(cam_x, 1),
                y_mm=round(cam_y, 1),
                cam_error_mm=round(cam_err_mm, 1),
                odom_error_mm=round(odom_err_mm, 1) if odom_err_mm is not None else None,
            )

            micro_fn = getattr(self.transport, "execute_micro_correction", None)
            if not callable(micro_fn):
                self._emit(
                    "waypoint_verified",
                    robot_id=robot_id,
                    wp_index=waypoint_index,
                    wp_count=waypoint_count,
                    status="VERIFY FAILED",
                    verified_by="failed",
                    target_x_mm=round(target_x, 1),
                    target_y_mm=round(target_y, 1),
                    x_mm=round(cam_x, 1),
                    y_mm=round(cam_y, 1),
                    cam_error_mm=round(cam_err_mm, 1),
                )
                return {
                    "ok": False,
                    "reason": "VERIFICATION_FAILED",
                    "cam_error_mm": round(cam_err_mm, 1),
                }

            self.move_id += 1
            corr_res = micro_fn(
                robot_id=robot_id,
                start_x_mm=cam_x,
                start_y_mm=cam_y,
                start_heading_mrad=int(round(cam_heading_rad * 1000.0)),
                target_x_mm=target_x,
                target_y_mm=target_y,
                move_id=self.move_id,
            )
            if corr_res.get("status") not in ("completed", "reached"):
                self._emit(
                    "waypoint_verified",
                    robot_id=robot_id,
                    wp_index=waypoint_index,
                    wp_count=waypoint_count,
                    status="VERIFY FAILED",
                    verified_by="failed",
                    target_x_mm=round(target_x, 1),
                    target_y_mm=round(target_y, 1),
                    cam_error_mm=round(cam_err_mm, 1),
                )
                return {
                    "ok": False,
                    "reason": "VERIFICATION_FAILED",
                    "cam_error_mm": round(cam_err_mm, 1),
                }

            corr_ack = corr_res.get("ack") if isinstance(corr_res.get("ack"), dict) else ack_payload
            if self.verify_settle_wait_s > 0:
                time.sleep(self.verify_settle_wait_s)
            cam_after = self._fresh_camera_pose_for_robot(robot_id)
            if cam_after is not None:
                after_x = float(cam_after["x_mm"])
                after_y = float(cam_after["y_mm"])
                after_heading = (
                    float(cam_after["heading_rad"])
                    if cam_after.get("heading_rad") is not None
                    else target_heading
                )
                after_err = math.hypot(after_x - target_x, after_y - target_y)
                if after_err <= CAMERA_VERIFY_TOL_MM:
                    if robot is not None:
                        robot.x_mm = after_x
                        robot.y_mm = after_y
                        robot.heading_rad = after_heading
                    self._emit(
                        "waypoint_verified",
                        robot_id=robot_id,
                        wp_index=waypoint_index,
                        wp_count=waypoint_count,
                        status="CAMERA+ODOM OK",
                        verified_by="camera+odom",
                        corrected=True,
                        target_x_mm=round(target_x, 1),
                        target_y_mm=round(target_y, 1),
                        x_mm=round(after_x, 1),
                        y_mm=round(after_y, 1),
                        cam_error_mm=round(after_err, 1),
                    )
                    return {
                        "ok": True,
                        "verified_by": "camera+odom",
                        "corrected": True,
                        "cam_error_mm": round(after_err, 1),
                        "ack": corr_ack,
                    }
                self._emit(
                    "waypoint_verified",
                    robot_id=robot_id,
                    wp_index=waypoint_index,
                    wp_count=waypoint_count,
                    status="VERIFY FAILED",
                    verified_by="failed",
                    corrected=True,
                    target_x_mm=round(target_x, 1),
                    target_y_mm=round(target_y, 1),
                    x_mm=round(after_x, 1),
                    y_mm=round(after_y, 1),
                    cam_error_mm=round(after_err, 1),
                )
                return {
                    "ok": False,
                    "reason": "VERIFICATION_FAILED",
                    "corrected": True,
                    "cam_error_mm": round(after_err, 1),
                }

            # Nếu sau khi sửa mà thẻ tạm bị che khuất, kiểm tra Odometry của bước sửa
            corr_ox = corr_ack.get("x_mm")
            corr_oy = corr_ack.get("y_mm")
            if corr_ox is not None and corr_oy is not None:
                corr_oerr = math.hypot(float(corr_ox) - target_x, float(corr_oy) - target_y)
                if corr_oerr <= ODOM_VERIFY_TOL_MM:
                    if robot is not None:
                        robot.x_mm = float(corr_ox)
                        robot.y_mm = float(corr_oy)
                    self._emit(
                        "waypoint_verified",
                        robot_id=robot_id,
                        wp_index=waypoint_index,
                        wp_count=waypoint_count,
                        status="ODOM ONLY",
                        verified_by="odom_only",
                        corrected=True,
                        target_x_mm=round(target_x, 1),
                        target_y_mm=round(target_y, 1),
                        odom_error_mm=round(corr_oerr, 1),
                    )
                    return {
                        "ok": True,
                        "verified_by": "odom_only",
                        "corrected": True,
                        "odom_error_mm": round(corr_oerr, 1),
                        "ack": corr_ack,
                    }

            self._emit(
                "waypoint_verified",
                robot_id=robot_id,
                wp_index=waypoint_index,
                wp_count=waypoint_count,
                status="VERIFY FAILED",
                verified_by="failed",
                corrected=True,
                target_x_mm=round(target_x, 1),
                target_y_mm=round(target_y, 1),
            )
            return {"ok": False, "reason": "VERIFICATION_FAILED", "corrected": True}

        # Không có dữ liệu Camera tươi (camera chưa bật hoặc thẻ tạm thời bị che khuất) -> kiểm tra Odometry ±35mm
        if odom_ok:
            self._emit(
                "waypoint_verified",
                robot_id=robot_id,
                wp_index=waypoint_index,
                wp_count=waypoint_count,
                status="ODOM ONLY",
                verified_by="odom_only",
                target_x_mm=round(target_x, 1),
                target_y_mm=round(target_y, 1),
                x_mm=round(float(odom_x), 1) if odom_x is not None else round(target_x, 1),
                y_mm=round(float(odom_y), 1) if odom_y is not None else round(target_y, 1),
                odom_error_mm=round(odom_err_mm, 1) if odom_err_mm is not None else 0.0,
            )
            return {
                "ok": True,
                "verified_by": "odom_only",
                "odom_error_mm": round(odom_err_mm, 1) if odom_err_mm is not None else 0.0,
                "ack": ack_payload,
            }

        self._emit(
            "waypoint_verified",
            robot_id=robot_id,
            wp_index=waypoint_index,
            wp_count=waypoint_count,
            status="VERIFY FAILED",
            verified_by="failed",
            target_x_mm=round(target_x, 1),
            target_y_mm=round(target_y, 1),
            x_mm=round(float(odom_x), 1) if odom_x is not None else None,
            y_mm=round(float(odom_y), 1) if odom_y is not None else None,
            odom_error_mm=round(odom_err_mm, 1) if odom_err_mm is not None else None,
        )
        return {
            "ok": False,
            "reason": "VERIFICATION_FAILED",
            "odom_error_mm": round(odom_err_mm, 1) if odom_err_mm is not None else None,
        }

    def _on_coordinator_packet(self, pkt_event: Dict[str, Any]) -> None:
        self._emit(
            "coordinator_packet",
            direction=pkt_event.get("direction", "TX"),
            timestamp=pkt_event.get("timestamp", ""),
            raw=pkt_event.get("raw", ""),
            packet=pkt_event.get("packet", {}),
        )

    def _on_coordinator_async_event(self, async_event: Dict[str, Any]) -> None:
        ev_type = async_event.get("type")
        if ev_type == "robot_status":
            rid = int(async_event.get("robot_id", 0))
            if rid in self.robots:
                robot = self.robots[rid]
                camera_control = getattr(self.transport, "camera_control", False)
                if not camera_control:
                    robot.status = str(async_event.get("status", robot.status))
                    if async_event.get("x_mm") is not None and async_event.get("y_mm") is not None:
                        robot.x_mm = float(async_event["x_mm"])
                        robot.y_mm = float(async_event["y_mm"])
                    if async_event.get("yaw_rad") is not None:
                        robot.heading_rad = float(async_event["yaw_rad"])
                    elif async_event.get("heading_rad") is not None:
                        robot.heading_rad = float(async_event["heading_rad"])
                robot.battery = async_event.get("battery", robot.battery)
                if async_event.get("rssi_dbm") is not None:
                    robot.rssi_dbm = int(async_event["rssi_dbm"])
                if async_event.get("tick_A") is not None:
                    robot.tick_a = int(async_event["tick_A"])
                if async_event.get("tick_B") is not None:
                    robot.tick_b = int(async_event["tick_B"])
                if async_event.get("line_state") is not None:
                    robot.line_state = int(async_event["line_state"])
                if isinstance(async_event.get("line_bits"), str):
                    robot.line_bits = str(async_event["line_bits"])
                if async_event.get("line_verified") is not None:
                    robot.line_verified = bool(async_event["line_verified"])
                self._emit_robot_status(
                    robot,
                    move_id=async_event.get("move_id"),
                    wp_index=async_event.get("wp_index"),
                    line_state=async_event.get("line_state"),
                )
        elif ev_type in ("transit_warning", "waypoint_verified"):
            self._emit("transit_warning", **{k: v for k, v in async_event.items() if k != "type"})
        elif ev_type == "system_info":
            self._emit("system_info", **{k: v for k, v in async_event.items() if k != "type"})
        elif ev_type == "fault":
            self._emit("fault", **{k: v for k, v in async_event.items() if k != "type"})

    def subscribe(self, sink: EventSink) -> None:
        self.event_sinks.append(sink)

    def _emit(self, event_type: str, **payload: Any) -> Event:
        event = {"type": event_type, **payload}
        for sink in tuple(self.event_sinks):
            sink(event)
        return event

    def _present_robot_ids(self) -> List[int]:
        """Danh sách ID xe thực sự hiện diện trên bàn (Camera ArUco thấy không stale hoặc ESP-NOW online)."""
        present: Set[int] = set()
        for rid_key, p in self.camera_robot_poses.items():
            if isinstance(p, dict) and not bool(p.get("stale", False)):
                try:
                    present.add(int(p.get("robot_id", rid_key)))
                except (TypeError, ValueError):
                    pass
        if not isinstance(self.transport, SimulationTransport):
            for rid, r in self.robots.items():
                if r.status not in ("offline",):
                    # Nếu xe đã nhận phản hồi RSSI thực hoặc đang ở trên bàn cờ
                    if r.rssi_dbm is not None or r.current_node is not None:
                        present.add(rid)
        return sorted(present)

    def _robots_snapshot_list(self) -> List[Dict[str, Any]]:
        present_set = set(self._present_robot_ids())
        items: List[Dict[str, Any]] = []
        for rid in sorted(self.robots.keys()):
            r = self.robots[rid]
            cam_pose = self.camera_robot_poses.get(str(rid))
            qr_seen = isinstance(cam_pose, dict) and not bool(cam_pose.get("stale", False))
            items.append(
                {
                    "robot_id": r.robot_id,
                    "team": r.team,
                    "status": r.status,
                    "position": r.position,
                    "current_node": r.current_node,
                    "x_mm": round(r.x_mm, 1),
                    "y_mm": round(r.y_mm, 1),
                    "yaw_rad": round(r.heading_rad, 4),
                    "heading_rad": round(r.heading_rad, 4),
                    "heading_deg": round((math.degrees(r.heading_rad) + 90.0) % 360.0, 1),
                    "battery": r.battery,
                    "rssi_dbm": r.rssi_dbm,
                    "line_state": r.line_state,
                    "line_bits": r.line_bits,
                    "line_verified": r.line_verified,
                    "qr_seen": qr_seen,
                    "present": rid in present_set,
                }
            )
        return items

    def snapshot(self) -> Event:
        return self._emit(
            "game_state",
            mode=self.mode,
            phase=self.state.phase,
            current_player=self.state.current_player,
            board=list(self.state.board),
            turn_count=self.state.turn_count,
            winner=self.state.winner,
            winning_line=list(self.state.winning_line) if self.state.winning_line else None,
            is_draw=self.state.is_draw,
            draw_reason=self.state.draw_reason,
            camera_board=list(self.camera_board),
            robot_poses=dict(self.camera_robot_poses),
            robots=self._robots_snapshot_list(),
            present_robot_ids=self._present_robot_ids(),
        )

    def reset(
        self,
        mode: Optional[str] = None,
        player_team: Optional[int] = None,
        first_player: Optional[int] = None,
    ) -> None:
        if mode is not None:
            if mode not in ("pvp", "pva"):
                raise ValueError("mode must be pvp or pva")
            self.mode = mode
        if player_team is not None:
            if player_team not in (1, 2):
                raise ValueError("player_team must be 1 or 2")
            self.player_team = player_team
        if first_player is not None:
            if first_player not in (1, 2):
                raise ValueError("first_player must be 1 or 2")
            self.first_player = first_player
        self.state = new_game(self.first_player)
        self.physical_position_valid = isinstance(self.transport, SimulationTransport) or self.physical_position_valid
        self.move_id = 0
        self.moving_robot_id = None
        self.last_error = None
        self.match_history.clear()
        for robot in self.robots.values():
            robot.status = "idle"
            robot.current_node = None
            robot.position = "BAY" if self.physical_position_valid else "UNKNOWN"
            bay = self.bays_mm[robot.robot_id]
            robot.x_mm = float(bay[0])
            robot.y_mm = float(bay[1])
            robot.heading_rad = initial_heading_rad(robot.robot_id)
        if self.camera is not None:
            self.sync_poses_from_camera(self.camera, sync_board_occupancy=False)
        self._emit("reset_game")
        self.snapshot()

    def join_game(self, mode: str, player_team: int, first_player: int = 1) -> Event:
        self.reset(mode, player_team, first_player)
        return self._emit(
            "hello_ack",
            mode=self.mode,
            player_team=self.player_team,
            first_player=self.first_player,
        )

    def sync_poses_from_camera(self, camera: Any = None, sync_board_occupancy: bool = False) -> Dict[str, Any]:
        """Đồng bộ pose thực tế (x_mm, y_mm, heading_rad) và trạng thái 9 ô bàn cờ từ Camera ArUco.

        Chỉ các ô thực sự có thẻ xe nằm trong bán kính NODE_CAPTURE_RADIUS_MM mới ghi nhận robot_id;
        các ô không phát hiện thẻ xe sẽ là None (TRỐNG).
        """
        cam = camera or self.camera
        if cam is None or not hasattr(cam, "status"):
            return {"camera_board": list(self.camera_board), "robot_poses": dict(self.camera_robot_poses)}

        st = dict(cam.status())
        self.camera_online = bool(st.get("online", False))
        self.camera_fps = float(st.get("fps", 0.0))
        self.board_detected = bool(st.get("calibrated", False))

        raw_cam_board = st.get("camera_board")
        if isinstance(raw_cam_board, list) and len(raw_cam_board) == 9:
            self.camera_board = [int(x) if x is not None else None for x in raw_cam_board]
        else:
            self.camera_board = [None] * 9

        raw_poses = st.get("robot_poses") or {}
        updated_poses: Dict[str, Dict[str, Any]] = {}
        for rid in range(1, 7):
            p = raw_poses.get(str(rid)) or raw_poses.get(rid)
            if isinstance(p, dict):
                updated_poses[str(rid)] = dict(p)
                robot = self.robots.get(rid)
                if robot is not None and not bool(p.get("stale", False)):
                    if p.get("x_mm") is not None and p.get("y_mm") is not None:
                        robot.x_mm = float(p["x_mm"])
                        robot.y_mm = float(p["y_mm"])
                    if p.get("heading_rad") is not None:
                        robot.heading_rad = float(p["heading_rad"])
                    elif p.get("heading_deg") is not None:
                        # Convert clock heading_deg (0=up/-y, 90=right/+x) to board atan2(dy,dx) rad
                        deg = float(p["heading_deg"])
                        robot.heading_rad = math.atan2(math.sin(math.radians(deg - 90.0)), math.cos(math.radians(deg - 90.0)))
                    if sync_board_occupancy and isinstance(p.get("node_index"), int):
                        node_idx = int(p["node_index"])
                        if 0 <= node_idx < 9:
                            robot.current_node = node_idx
                            robot.position = str(node_idx)

        self.camera_robot_poses = updated_poses
        self._emit(
            "camera_roi_state",
            camera_online=self.camera_online,
            calibrated=self.board_detected,
            camera_board=list(self.camera_board),
            robot_poses=dict(self.camera_robot_poses),
        )
        return {
            "camera_board": list(self.camera_board),
            "robot_poses": dict(self.camera_robot_poses),
        }

    def _camera_locations(self, *, stationary_sync: bool = False) -> Dict[int, Tuple[GraphNode, Dict[str, Any]]]:
        if self.camera is None:
            raise IllegalMove("Chưa kết nối camera ArUco.")
        status = self.camera.status()
        if not status.get("online") or not status.get("calibrated"):
            raise IllegalMove("Cần camera đang chạy và bàn cờ đã hiệu chuẩn.")
        if not status.get("control_calibrated", True):
            raise IllegalMove("Cần hồ sơ nội tại camera và hiệu chuẩn đủ bốn mốc để điều khiển xe.")
        points = {**self.board_nodes_mm, **{bay_node_name(i): v for i, v in self.bays_mm.items()}}
        samples = (self.camera.get_stationary_sync_poses() if stationary_sync and
                   hasattr(self.camera, "get_stationary_sync_poses") else None)
        locations = {}
        for rid in self.robots:
            pose = samples.get(rid) if samples is not None else self._fresh_camera_pose_for_robot(rid)
            if pose is None:
                continue
            x, y = pose["x_mm"], pose["y_mm"]
            node = min(points, key=lambda n: math.hypot(x - points[n][0], y - points[n][1]))
            if math.hypot(x - points[node][0], y - points[node][1]) > 55:
                raise IllegalMove(f"Xe #{rid} đang ngoài mốc trên bàn.")
            locations[rid] = (node, pose)
        if not locations:
            raise IllegalMove("Camera chưa thấy xe nào tại mốc.")
        if len({node for node, _ in locations.values()}) != len(locations):
            raise IllegalMove("Camera ghi nhận nhiều xe tại cùng một mốc.")
        return locations

    def sync_board_from_camera(self, camera: Any = None) -> Dict[str, Any]:
        """Đồng bộ toàn bộ thế cờ (9 ô bàn cờ + vị trí 6 xe ở ô cờ hoặc bãi đỗ) từ Camera ArUco lên hệ thống và Web."""
        if self.moving_robot_id is not None:
            raise IllegalMove("Xe đang di chuyển.")
        if camera is not None:
            self.camera = camera

        cam = self.camera
        board: List[Optional[Player]] = [None] * 9
        synced_robots: List[Dict[str, Any]] = []

        if cam is not None and hasattr(cam, "get_fresh_robot_pose"):
            locations = self._camera_locations(stationary_sync=True)
            for rid, robot in self.robots.items():
                robot.current_node = None
                robot.status = "offline"
                robot.position = "UNKNOWN"
                if rid in locations:
                    node, pose = locations[rid]
                    robot.status = "idle"
                    robot.position = str(node) if isinstance(node, int) else node.upper().replace("_", "-")
                    robot.x_mm, robot.y_mm = float(pose["x_mm"]), float(pose["y_mm"])
                    if pose.get("heading_rad") is not None:
                        robot.heading_rad = float(pose["heading_rad"])
                    if isinstance(node, int):
                        robot.current_node = node
                        board[node] = robot.team
                    synced_robots.append({
                        "robot_id": rid,
                        "team": robot.team,
                        "node_index": node if isinstance(node, int) else None,
                        "node_name": NODE_LABELS[node] if isinstance(node, int) else str(node),
                        "zone": NODE_LABELS[node] if isinstance(node, int) else robot.position,
                        "x_mm": round(robot.x_mm, 1),
                        "y_mm": round(robot.y_mm, 1),
                        "heading_rad": round(robot.heading_rad, 4),
                        "heading_deg": round((math.degrees(robot.heading_rad) + 90.0) % 360.0, 1),
                    })
                self._emit_robot_status(robot)
            self.sync_poses_from_camera(cam)
        else:
            res = self.sync_poses_from_camera(cam, sync_board_occupancy=True)
            cam_board = list(res.get("camera_board") or [None] * 9)
            raw_poses = res.get("robot_poses") or {}
            for rid, robot in self.robots.items():
                robot.current_node = None
                p_info = raw_poses.get(str(rid)) or raw_poses.get(rid)
                zone = str(p_info.get("zone", "")) if isinstance(p_info, dict) and not bool(p_info.get("stale", False)) else ""
                robot.position = zone if zone.startswith("BAY-") else "BAY"
            for node_idx in range(9):
                rid = cam_board[node_idx]
                if isinstance(rid, int) and rid in self.robots:
                    robot = self.robots[rid]
                    robot.current_node = node_idx
                    robot.position = str(node_idx)
                    if robot.status in ("error", "offline"):
                        robot.status = "idle"
                    board[node_idx] = robot.team
                    synced_robots.append({
                        "robot_id": rid,
                        "team": robot.team,
                        "node_index": node_idx,
                        "node_name": NODE_LABELS[node_idx],
                        "zone": NODE_LABELS[node_idx],
                        "x_mm": round(robot.x_mm, 1),
                        "y_mm": round(robot.y_mm, 1),
                        "heading_rad": round(robot.heading_rad, 4),
                        "heading_deg": round((math.degrees(robot.heading_rad) + 90.0) % 360.0, 1),
                    })
            on_board_rids = {item["robot_id"] for item in synced_robots}
            for rid, robot in self.robots.items():
                p_info = raw_poses.get(str(rid)) or raw_poses.get(rid)
                if rid not in on_board_rids and isinstance(p_info, dict) and not bool(p_info.get("stale", False)):
                    if robot.status == "error":
                        robot.status = "idle"
                    synced_robots.append({
                        "robot_id": rid,
                        "team": robot.team,
                        "node_index": None,
                        "node_name": p_info.get("node_name"),
                        "zone": str(p_info.get("zone", robot.position)),
                        "x_mm": round(robot.x_mm, 1),
                        "y_mm": round(robot.y_mm, 1),
                        "heading_rad": round(robot.heading_rad, 4),
                        "heading_deg": round((math.degrees(robot.heading_rad) + 90.0) % 360.0, 1),
                    })
                self._emit_robot_status(robot)

        phase = "move" if board.count(1) == 3 and board.count(2) == 3 else "drop"
        self.state = GameState(board=tuple(board), phase=phase, current_player=self.state.current_player)
        self.physical_position_valid = True
        snap = self.snapshot()
        self._emit(
            "board_synced_from_camera",
            synced_count=len(synced_robots),
            synced_robots=synced_robots,
            board=list(board),
            phase=phase,
            camera_board=list(self.camera_board),
            robots=snap["robots"],
            present_robot_ids=snap["present_robot_ids"],
        )
        return snap

    def debug_ai_move(self) -> Event:
        return self.debug_move_robot(None, None)

    def debug_move_robot(self, robot_id: Optional[int], target_node: Optional[int], speed: int = 100) -> Event:
        if not getattr(self.transport, "camera_control", False):
            raise IllegalMove("Cần kết nối phần cứng để chạy Debug.")
        if self.moving_robot_id is not None or not self.physical_position_valid:
            raise IllegalMove("Đợi xe dừng và đồng bộ bàn bằng camera.")
        online = set(self.transport.ping_roster(timeout_s=0.8).get("online_ids", []))
        locations = self._camera_locations(stationary_sync=True)
        positions = {rid: node for rid, (node, _) in locations.items()}
        for rid, robot in self.robots.items():
            if robot.current_node is not None and rid not in positions:
                raise IllegalMove(f"Camera mất dấu xe #{rid} trên bàn.")
        available = sorted(online.intersection(positions))
        board = [None] * 9
        for rid, node in positions.items():
            if isinstance(node, int):
                board[node] = self.robots[rid].team
        player = self.state.current_player
        next_ai_state = None
        if robot_id is None:
            if available and not any(self.robots[rid].team == player for rid in available):
                player = 3 - player
            team = [rid for rid in available if self.robots[rid].team == player]
            if not team:
                raise IllegalMove("Đội đến lượt chưa có xe online được camera xác nhận.")
            if any(isinstance(node, int) and rid not in online for rid, node in positions.items()):
                raise IllegalMove("Có quân trên bàn đang offline. Hãy kiểm tra kết nối.")
            reserves = [rid for rid in team if isinstance(positions[rid], str)]
            limits = tuple(sum(self.robots[rid].team == t for rid in available) for t in (1, 2))
            state = GameState(board=tuple(board), phase="drop" if reserves else "move",
                              current_player=player, debug_limits=limits)
            if state.board == self.state.board and self.state.winner is not None:
                raise IllegalMove("Ván cờ đã kết thúc.")
            decision = choose_move(state, ai_player=player, max_depth=4)
            move = decision.move
            if move is None:
                raise IllegalMove("Đội đến lượt hết nước đi.")
            robot_id = reserves[0] if move.source_node is None else next(
                rid for rid in team if positions[rid] == move.source_node)
            target_node = move.target_node
            next_ai_state = apply_move(state, move)
            self._emit("ai_decision", robot_id=robot_id, **{"from": move.source_node}, to=target_node,
                       depth=decision.depth, eval_score=decision.score, nodes_searched=decision.nodes_searched,
                       calc_ms=decision.elapsed_ms)
        if robot_id not in available or target_node not in self.board_nodes_mm:
            raise IllegalMove("Xe phải online và có vị trí ArUco hợp lệ.")
        robot = self.robots[robot_id]
        start = positions[robot_id]
        if start == target_node or board[target_node] is not None:
            raise IllegalMove("Ô đích đã có xe.")
        try:
            plan = plan_cooperative_line_move(robot_id=robot_id, start_node=start, target_node=target_node,
                robot_positions=positions, robot_headings={rid: pose["heading_rad"] for rid, (_, pose) in locations.items()},
                board_nodes_mm=self.board_nodes_mm, bays_mm=self.bays_mm, speed_mm_s=MOTION_SPEED_MM_S)
        except ValueError as err:
            raise IllegalMove(str(err)) from err
        if any(step.robot_id not in online for step in (*plan.pre_yield_steps, *plan.post_restore_steps)):
            raise IllegalMove("Xe cần nhường đường đang offline.")
        self._execute_cooperative_plan(robot, target_node, plan)
        if isinstance(start, int):
            board[start] = None
        board[target_node] = robot.team
        following = 3 - robot.team
        if not any(self.robots[rid].team == following for rid in available):
            following = robot.team
        drop = any(isinstance(positions[rid], str) and rid != robot_id and self.robots[rid].team == following
                   for rid in available)
        self.state = next_ai_state or GameState(board=tuple(board), phase="drop" if drop else "move", current_player=following)
        return self.complete_move(robot_id, target_node)

    def robot_for_move(self, move: Move) -> RobotRuntime:
        if not self.physical_position_valid:
            raise IllegalMove("robot positions require camera resynchronization")
        if move.robot_id is not None:
            robot = self.robots.get(move.robot_id)
            if robot is None or robot.team != move.player:
                raise IllegalMove("robot does not belong to the current player")
            if robot.status == "error":
                raise IllegalMove("robot requires recovery before it can move")
            if move.source_node is None and robot.current_node is not None:
                raise IllegalMove("drop robot is already on the board")
            if move.source_node is not None and robot.current_node != move.source_node:
                raise IllegalMove("robot is not at the source node")
            return robot

        candidates = [robot for robot in self.robots.values() if robot.team == move.player]
        if move.source_node is None:
            candidates = [robot for robot in candidates if robot.current_node is None]
        else:
            candidates = [robot for robot in candidates if robot.current_node == move.source_node]
        if not candidates:
            raise IllegalMove("no robot matches the requested move")
        return candidates[0]

    def _occupied_nodes(self, robot_id: int) -> List[int]:
        return [
            robot.current_node
            for robot in self.robots.values()
            if robot.robot_id != robot_id and robot.current_node is not None
        ]

    def _robot_graph_positions(self) -> Dict[int, GraphNode]:
        positions: Dict[int, GraphNode] = {}
        for rid, r in self.robots.items():
            bay = parse_bay_id(r.position.lower().replace("-", "_"))
            positions[rid] = r.current_node if r.current_node is not None else bay_node_name(bay or rid)
        return positions

    def _robot_headings_map(self) -> Dict[int, float]:
        return {rid: r.heading_rad for rid, r in self.robots.items()}

    def _plan_cooperative_move(self, robot: RobotRuntime, move: Move) -> CooperativeMovePlan:
        positions = self._robot_graph_positions()
        start_graph_node = positions[robot.robot_id]
        in_game_set: Set[int] = {
            r.robot_id for r in self.robots.values() if r.robot_id != robot.robot_id and r.current_node is not None
        }
        return plan_cooperative_line_move(
            robot_id=robot.robot_id,
            start_node=start_graph_node,
            target_node=move.target_node,
            robot_positions=positions,
            robot_headings=self._robot_headings_map(),
            board_nodes_mm=self.board_nodes_mm,
            bays_mm=self.bays_mm,
            speed_mm_s=MOTION_SPEED_MM_S,
            in_game_robots=in_game_set,
        )

    def _path_for_move(self, robot: RobotRuntime, move: Move) -> MotionPath:
        """Compute the primary robot trajectory along physical black lines preserving actual robot heading."""
        start_node = move.source_node
        if start_node is None:
            bay = self.bays_mm[robot.robot_id]
            entry_node = BAY_ENTRY_NODES[robot.robot_id]
            occupied = self._occupied_nodes(robot.robot_id)
            start_pose = (bay[0], bay[1], robot.heading_rad)

            if entry_node == move.target_node and entry_node not in occupied:
                return pose_to_node_trajectory(
                    start_pose,
                    move.target_node,
                    self.board_nodes_mm,
                    speed_mm_s=MOTION_SPEED_MM_S,
                    entry_node=entry_node,
                    occupied_nodes=occupied,
                )

            try:
                route = plan_node_route(entry_node, move.target_node, occupied, board_nodes_mm=self.board_nodes_mm)
                return route_to_trajectory(
                    route,
                    self.board_nodes_mm,
                    start_pose=start_pose,
                    speed_mm_s=MOTION_SPEED_MM_S,
                )
            except ValueError:
                # If intermediate nodes are occupied, plan on the line graph without obstacles
                # (cooperative yielding clears the corridor before the primary robot moves)
                route = plan_node_route(entry_node, move.target_node, (), board_nodes_mm=self.board_nodes_mm)
                return route_to_trajectory(
                    route,
                    self.board_nodes_mm,
                    start_pose=start_pose,
                    speed_mm_s=MOTION_SPEED_MM_S,
                )

        return direct_move_trajectory(
            start_node,
            move.target_node,
            self.board_nodes_mm,
            speed_mm_s=MOTION_SPEED_MM_S,
            start_heading_rad=robot.heading_rad,
        )

    def _execute_motion(self, robot: RobotRuntime, path: MotionPath, target_node: GraphNode) -> None:
        """Run one physical motion along a line trajectory and update robot pose & heading."""
        if getattr(self.transport, "camera_control", False):
            pose = self._fresh_camera_pose_for_robot(robot.robot_id)
            origin = path.waypoints[0]
            if (pose is None or pose.get("heading_rad") is None or
                    math.hypot(pose["x_mm"] - origin[0], pose["y_mm"] - origin[1]) > 55):
                raise IllegalMove(f"Xe #{robot.robot_id} chưa ở mốc xuất phát theo camera.")
            measured_origin = (pose["x_mm"], pose["y_mm"], pose["heading_rad"], *origin[3:])
            path = replace(path, waypoints=(measured_origin, *path.waypoints[1:]))
        self.move_id += 1
        self.sequence += 1
        self.moving_robot_id = robot.robot_id
        robot.status = "moving"
        robot.position = "MOVING"
        self._emit_robot_status(robot)

        goal_label: Union[int, str] = target_node if isinstance(target_node, int) else str(target_node)
        self._emit(
            "move_start",
            robot_id=robot.robot_id,
            start=robot.current_node if robot.current_node is not None else f"BAY-{robot.robot_id}",
            goal=goal_label,
            path=list(path.node_ids),
            waypoints=[
                {
                    "x": point[0],
                    "y": point[1],
                    "heading_mrad": int(round(point[2] * 1000)),
                    "label": str(node) if index < len(path.node_ids) else f"WP-{index}",
                }
                for index, point in enumerate(path.waypoints)
                for node in (path.node_ids[index] if index < len(path.node_ids) else path.node_ids[-1],)
            ],
            duration_ms=max(250, int(path.waypoints[-1][3] * 1000)) if path.waypoints else 1000,
        )
        if isinstance(target_node, int):
            self._emit(
                "astar_result",
                planner="direct_edge" if len(path.node_ids) <= 2 else "astar",
                start=path.node_ids[0] if path.node_ids else robot.robot_id + 100,
                goal=target_node,
                path=list(path.node_ids),
                cost=path.cost_mm,
                explored_count=len(path.node_ids),
                calc_ms=0,
            )
        try:
            result = self.transport.execute(robot.robot_id, path, self.move_id)
        except Exception as error:
            if not isinstance(self.transport, SimulationTransport):
                self.physical_position_valid = False
            self.fail_move(robot.robot_id, "transport_error: %s" % error)
            raise RuntimeError("robot transport failed") from error
        if result.get("status") != "completed":
            if not isinstance(self.transport, SimulationTransport):
                self.physical_position_valid = False
            reason = str(result.get("message") or result.get("status", "transport_error"))
            self.fail_move(robot.robot_id, reason)
            raise RuntimeError(reason)

        # Update robot's authoritative pose and final heading (NEVER reset heading to 0)
        if path.waypoints:
            last_wp = path.waypoints[-1]
            ack_pose = result.get("ack") if isinstance(result.get("ack"), dict) else {}
            if ack_pose.get("x_mm") is not None and ack_pose.get("y_mm") is not None:
                robot.x_mm = float(ack_pose["x_mm"])
                robot.y_mm = float(ack_pose["y_mm"])
            else:
                robot.x_mm = float(last_wp[0])
                robot.y_mm = float(last_wp[1])
            if ack_pose.get("yaw_rad") is not None:
                robot.heading_rad = float(ack_pose["yaw_rad"])
            else:
                robot.heading_rad = float(last_wp[2])
            fresh_cam = (None if getattr(self.transport, "camera_control", False)
                         else self._fresh_camera_pose_for_robot(robot.robot_id))
            if fresh_cam is not None:
                robot.x_mm = float(fresh_cam["x_mm"])
                robot.y_mm = float(fresh_cam["y_mm"])
                if fresh_cam.get("heading_rad") is not None:
                    robot.heading_rad = float(fresh_cam["heading_rad"])

        if isinstance(target_node, int):
            robot.current_node = target_node
            robot.position = str(target_node)
        else:
            robot.current_node = None
            robot.position = "BAY"
        robot.status = "arrived"
        self.moving_robot_id = None
        self._emit_robot_status(robot)
        self._emit(
            "move_complete",
            robot_id=robot.robot_id,
            goal=goal_label,
            board=list(self.state.board),
            auxiliary=True,
        )

    def _emit_robot_status(
        self,
        robot: RobotRuntime,
        move_id: Optional[int] = None,
        wp_index: Optional[int] = None,
        line_state: Optional[int] = None,
    ) -> None:
        payload: Dict[str, Any] = {
            "robot_id": robot.robot_id,
            "status": robot.status,
            "position": robot.position,
            "battery": robot.battery,
            "rssi_dbm": robot.rssi_dbm,
            "speed_pwm": robot.speed_pwm,
            "x_mm": round(robot.x_mm, 1),
            "y_mm": round(robot.y_mm, 1),
            "yaw_rad": round(robot.heading_rad, 4),
            "heading_rad": round(robot.heading_rad, 4),
            "heading_mrad": int(round(robot.heading_rad * 1000)),
            "tick_A": robot.tick_a,
            "tick_B": robot.tick_b,
            "line_state": robot.line_state,
            "line_bits": robot.line_bits,
            "line_verified": robot.line_verified,
        }
        if move_id is not None:
            payload["move_id"] = int(move_id)
        if wp_index is not None:
            payload["wp_index"] = int(wp_index)
        if line_state is not None:
            payload["line_state"] = line_state
        self._emit("robot_status", **payload)

    def execute_move(self, move: Move) -> Event:
        if self.moving_robot_id is not None:
            raise IllegalMove("another robot is already moving")
        if self.camera is not None and not getattr(self.transport, "camera_control", False):
            self.sync_poses_from_camera(self.camera, sync_board_occupancy=False)

        robot = self.robot_for_move(move)
        next_state = apply_move(self.state, move)
        if getattr(self.transport, "camera_control", False):
            visible = self._camera_locations(stationary_sync=True)
            expected = self._robot_graph_positions()
            for rid, node in expected.items():
                observed = visible.get(rid)
                if (observed is None and (isinstance(node, int) or rid == robot.robot_id)
                        or observed is not None and observed[0] != node):
                    raise IllegalMove(f"Vị trí xe #{rid} khác thế cờ hoặc camera mất dấu. Hãy đồng bộ bàn.")

            for rid, (_, pose) in visible.items():
                measured = self.robots[rid]
                measured.x_mm, measured.y_mm = pose["x_mm"], pose["y_mm"]
                if pose.get("heading_rad") is not None:
                    measured.heading_rad = float(pose["heading_rad"])

        try:
            plan = self._plan_cooperative_move(robot, move)
        except ValueError as err:
            raise IllegalMove(str(err)) from err

        self._execute_cooperative_plan(robot, move.target_node, plan)
        self.match_history.append((self.state.board, move.player, move.source_node, move.target_node))
        self.state = next_state
        return self.complete_move(robot.robot_id, move.target_node)

    def _execute_cooperative_plan(self, robot, target_node, plan):
        executed_yields = False
        try:
            # 1. Execute multi-step cooperative yielding BEFORE primary robot moves
            for ystep in plan.pre_yield_steps:
                executed_yields = True
                displaced_robot = self.robots[ystep.robot_id]
                self._execute_motion(displaced_robot, ystep.path, ystep.to_node)
                if isinstance(ystep.from_node, int) and isinstance(ystep.to_node, int):
                    self._emit(
                        "evasion_step",
                        action="clear_bay_entrance",
                        robot_id=displaced_robot.robot_id,
                        from_node=ystep.from_node,
                        to_node=ystep.to_node,
                    )

            # 2. Execute primary robot motion along the cleared physical line corridor
            self._execute_motion(robot, plan.primary_path, target_node)
            # 3. Restore all yielding in-game robots back to their original board nodes (LIFO)
            for rstep in plan.post_restore_steps:
                displaced_robot = self.robots[rstep.robot_id]
                self._execute_motion(displaced_robot, rstep.path, rstep.to_node)
                if isinstance(rstep.from_node, int) and isinstance(rstep.to_node, int):
                    self._emit(
                        "evasion_step",
                        action="restore_blocking_robot",
                        robot_id=displaced_robot.robot_id,
                        from_node=rstep.from_node,
                        to_node=rstep.to_node,
                    )
        except Exception:
            if executed_yields and not isinstance(self.transport, SimulationTransport):
                self.physical_position_valid = False
            raise

    def complete_move(self, robot_id: int, target_node: int) -> Event:
        robot = self.robots[robot_id]
        robot.current_node = target_node
        robot.status = "arrived"
        robot.position = str(target_node)
        self.moving_robot_id = None
        self._emit_robot_status(robot)
        event = self._emit(
            "move_complete",
            robot_id=robot_id,
            goal=target_node,
            board=list(self.state.board),
        )
        if self.state.winner is not None or self.state.is_draw:
            ai_learned = False
            losses_learned = self.experience.losses_learned
            if self.mode == "pva" and self.state.winner is not None:
                ai_player = 2 if self.player_team == 1 else 1
                stats = self.experience.record_game(self.match_history, self.state.winner, ai_player)
                ai_learned = self.state.winner != ai_player
                losses_learned = stats["losses_learned"]
            self._emit(
                "game_over",
                winner=self.state.winner,
                is_draw=self.state.is_draw,
                draw_reason=self.state.draw_reason,
                winning_line=list(self.state.winning_line or ()),
                board=list(self.state.board),
                ai_learned=ai_learned,
                losses_learned=losses_learned,
            )
        self.snapshot()
        return event

    def fail_move(self, robot_id: int, reason: str) -> None:
        robot = self.robots[robot_id]
        robot.status = "error"
        self.moving_robot_id = None
        self.last_error = reason
        self._emit_robot_status(robot)
        self._emit("fault", robot_id=robot_id, message=reason)

    def request_move(self, player: int, source_node: Optional[int], target_node: int, robot_id: Optional[int] = None) -> Event:
        if self.mode == "pva" and player != self.player_team:
            raise IllegalMove("only the human player's team may submit a move")
        move = Move(player, source_node, target_node, robot_id)
        if player != self.state.current_player:
            raise IllegalMove("move belongs to the other player")
        return self.execute_move(move)

    def ai_move(self, depth: int = 8) -> Optional[Event]:
        if (
            self.mode != "pva"
            or self.state.winner is not None
            or self.state.is_draw
            or self.state.current_player == self.player_team
        ):
            return None
        if self.camera is not None:
            self.sync_poses_from_camera(self.camera, sync_board_occupancy=False)
        ai_player = 2 if self.player_team == 1 else 1
        self._emit("ai_thinking", player=ai_player, depth=depth)
        started = monotonic()
        decision: MinimaxDecision = choose_move(
            self.state,
            ai_player=ai_player,
            max_depth=depth,
            experience=self.experience,
        )
        if decision.move is None:
            return None
        robot = self.robot_for_move(decision.move)
        self._emit(
            "ai_decision",
            robot_id=robot.robot_id,
            from_node=decision.move.source_node,
            **{"from": decision.move.source_node},
            to=decision.move.target_node,
            depth=decision.depth,
            eval_score=decision.score,
            nodes_searched=decision.nodes_searched,
            calc_ms=max(decision.elapsed_ms, int((monotonic() - started) * 1000)),
            used_experience=decision.used_experience,
            losses_learned=self.experience.losses_learned,
        )
        return self.execute_move(Move(ai_player, decision.move.source_node, decision.move.target_node, robot.robot_id))

    def emergency_stop(self) -> Event:
        self.transport.emergency_stop()
        for robot in self.robots.values():
            if robot.status == "moving":
                robot.status = "error"
                robot.position = "UNKNOWN"
                self._emit_robot_status(robot)
        if not isinstance(self.transport, SimulationTransport):
            self.physical_position_valid = False
            for robot in self.robots.values():
                robot.status = "error"
                robot.position = "UNKNOWN"
        self.moving_robot_id = None
        return self._emit("fault", message="emergency_stop")

    def resync_positions(
        self,
        positions: Dict[int, Optional[int]],
        headings_rad: Optional[Dict[int, float]] = None,
    ) -> None:
        """Accept a camera-confirmed robot position map before resuming hardware."""
        for robot_id, node in positions.items():
            robot = self.robots.get(robot_id)
            if robot is None:
                raise ValueError("unknown robot id")
            if node is not None and node not in self.board_nodes_mm:
                raise ValueError("unknown board node")
            robot.current_node = node
            if node is None:
                robot.position = "BAY"
                bay = self.bays_mm[robot_id]
                robot.x_mm = float(bay[0])
                robot.y_mm = float(bay[1])
            else:
                robot.position = str(node)
                pt = self.board_nodes_mm[node]
                robot.x_mm = float(pt[0])
                robot.y_mm = float(pt[1])
            if headings_rad and robot_id in headings_rad:
                robot.heading_rad = float(headings_rad[robot_id])
            robot.status = "idle"
        if set(positions) == set(self.robots):
            self.physical_position_valid = True

    def set_robot_led(self, robot_id: int, r: int, g: int, b: int, brightness: int = 200) -> bool:
        """Gửi lệnh đổi màu LED tới xe robot thông qua transport (hoặc saved hardware transport)."""
        hex_color = f"#{int(r):02x}{int(g):02x}{int(b):02x}"
        if robot_id in self.robots:
            self.robots[robot_id].led_color = hex_color

        target_transport = self.transport
        if isinstance(target_transport, SimulationTransport):
            target_transport = getattr(self, "_saved_hardware_transport", None)
        if target_transport is None:
            return False
        self._bind_transport_callbacks(target_transport)
        set_led_fn = getattr(target_transport, "set_led", None)
        if callable(set_led_fn):
            return bool(set_led_fn(robot_id, r, g, b, brightness))
        return False

    def set_team_color(self, team: int, r: int, g: int, b: int, brightness: int = 200) -> Event:
        """Đổi màu LED tức thì cho cả 3 xe thuộc Đội 1 (Xe 1..3) hoặc Đội 2 (Xe 4..6)."""
        if team not in (1, 2):
            raise ValueError("team must be 1 or 2")
        hex_color = f"#{int(r):02x}{int(g):02x}{int(b):02x}"
        self.team_colors[team] = hex_color
        robot_ids = [1, 2, 3] if team == 1 else [4, 5, 6]
        applied: List[int] = []
        for rid in robot_ids:
            try:
                self.set_robot_led(rid, r, g, b, brightness)
                applied.append(rid)
            except Exception:
                pass
        return self._emit(
            "team_color_applied",
            team=team,
            r=int(r),
            g=int(g),
            b=int(b),
            brightness=int(brightness),
            hex=hex_color,
            applied_robots=applied,
        )

    def set_simulation_mode(self, enabled: bool, hardware_transport: Any = None) -> Event:
        """Chuyển đổi linh hoạt giữa chế độ Mô phỏng Demo và Phần cứng Thực tế."""
        if enabled:
            if not isinstance(self.transport, SimulationTransport):
                self._saved_hardware_transport = self.transport
            self.transport = SimulationTransport()
            self.physical_position_valid = True
        else:
            hw = hardware_transport or getattr(self, "_saved_hardware_transport", None)
            if hw is not None:
                self._bind_transport_callbacks(hw)
                self.transport = hw
                self._saved_hardware_transport = hw
            self.physical_position_valid = True
        return self._emit(
            "simulation_mode",
            enabled=isinstance(self.transport, SimulationTransport),
        )

    def hardware_check(self, camera: Any = None, serial_device: str = "/dev/ttyUSB0") -> Event:
        """Kiểm tra toàn diện phần cứng trước khi vào bàn chơi thực tế:
        1. Camera USB & Hiệu chuẩn 4 góc ArUco (90..93) + ROI Mapping
        2. Kết nối Serial USB (UART0 / CH340) tới ESP32 Coordinator
        3. Gửi gói tin khởi động (ROBOT_CMD_PING) tới 6 xe qua ESP-NOW và kiểm tra phản hồi PONG
        """
        cam = camera or self.camera
        if cam is not None:
            self.camera = cam
            self.sync_poses_from_camera(cam, sync_board_occupancy=False)

        cam_status: Dict[str, Any] = {}
        if cam is not None and hasattr(cam, "status"):
            cam_status = dict(cam.status())
        camera_online = bool(cam_status.get("online", self.camera_online))
        camera_calibrated = bool(cam_status.get("control_calibrated", cam_status.get("calibrated", self.board_detected)))
        missing_corners = list(cam_status.get("missing_markers", [] if camera_calibrated else [90, 91, 92, 93]))
        markers_seen = list(cam_status.get("markers_seen", []))
        cam_robots = dict(cam_status.get("robots", {}))

        # 2. Coordinator Serial check
        hw_transport = None
        if not isinstance(self.transport, SimulationTransport):
            hw_transport = self.transport
        else:
            hw_transport = getattr(self, "_saved_hardware_transport", None)
        coordinator_error: Optional[str] = None
        if hw_transport is None:
            try:
                from .serial_coordinator import open_serial_transport

                hw_transport = open_serial_transport(serial_device)
                self._saved_hardware_transport = hw_transport
            except Exception as exc:
                coordinator_error = str(exc)

        if hw_transport is not None:
            self._bind_transport_callbacks(hw_transport)
        coordinator_connected = hw_transport is not None

        # 3. Ping 6 robots via Coordinator ESP-NOW (ưu tiên điểm danh đồng loạt robot_id=0)
        robot_checks: List[Dict[str, Any]] = []
        ping_roster_fn = getattr(hw_transport, "ping_roster", None) if hw_transport is not None else None
        ping_fn = getattr(hw_transport, "ping_robot", None) if hw_transport is not None else None

        online_set = set()
        used_batch_roster = False
        if callable(ping_roster_fn):
            try:
                roster_res = ping_roster_fn(timeout_s=0.8)
                if isinstance(roster_res, dict) and ("online_ids" in roster_res or "missing_ids" in roster_res):
                    online_set = {int(x) for x in roster_res.get("online_ids", [])}
                    used_batch_roster = True
            except Exception:
                used_batch_roster = False

        online_ids: List[int] = []
        missing_ids: List[int] = []
        all_robots_ok = True
        for rid in range(1, 7):
            if used_batch_roster:
                espnow_ok = rid in online_set
            elif callable(ping_fn):
                try:
                    espnow_ok = bool(ping_fn(rid, timeout_s=0.45))
                except Exception:
                    espnow_ok = False
            else:
                espnow_ok = False

            if espnow_ok:
                online_ids.append(rid)
            else:
                missing_ids.append(rid)
                all_robots_ok = False

            qr_seen = rid in markers_seen or str(rid) in cam_robots
            pose_info = cam_robots.get(str(rid)) or cam_robots.get(rid)
            if rid in self.robots:
                self.robots[rid].status = "idle" if espnow_ok else "offline"
            robot_checks.append(
                {
                    "robot_id": rid,
                    "team": 1 if rid <= 3 else 2,
                    "espnow_ok": espnow_ok,
                    "qr_seen": qr_seen,
                    "heading_deg": round(pose_info["heading_deg"], 1)
                    if isinstance(pose_info, dict) and "heading_deg" in pose_info
                    else None,
                }
            )

        ready = camera_online and camera_calibrated and coordinator_connected and all_robots_ok
        if coordinator_connected and hw_transport is not None:
            self.transport = hw_transport
            self.physical_position_valid = True

        return self._emit(
            "hardware_check_result",
            ready=ready,
            simulation_mode=isinstance(self.transport, SimulationTransport),
            camera_online=camera_online,
            camera_calibrated=camera_calibrated,
            missing_corners=missing_corners,
            markers_seen=markers_seen,
            camera_board=list(self.camera_board),
            robot_poses=dict(self.camera_robot_poses),
            coordinator_connected=coordinator_connected,
            coordinator_device=serial_device,
            coordinator_error=coordinator_error,
            active_peers=len(online_ids),
            online_ids=online_ids,
            missing_ids=missing_ids,
            robots=robot_checks,
        )

    def telemetry(self) -> Event:
        if self.camera is not None:
            self.sync_poses_from_camera(self.camera, sync_board_occupancy=False)
        return self._emit(
            "system_telemetry",
            free_heap_kb=0,
            min_heap_kb=0,
            camera_fps=self.camera_fps,
            espnow_active_peers=sum(robot.status != "offline" for robot in self.robots.values()),
            core0_load=0,
            core1_load=0,
            camera_board=list(self.camera_board),
            robot_poses=dict(self.camera_robot_poses),
        )
