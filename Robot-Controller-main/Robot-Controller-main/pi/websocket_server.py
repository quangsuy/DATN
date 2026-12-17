"""WebSocket adapter for the Raspberry Pi Morris backend.

Install the small optional dependency with ``python -m pip install websockets``.
The game and protocol remain usable without it for unit tests and serial-only
deployments.
"""

import asyncio
import argparse
import json
import logging
from typing import Any, Dict, Optional, Set

from .board_planner import plan_cooperative_line_move
from .board_model import PHYSICAL_BOARD_NODES_MM, PHYSICAL_BAYS_MM
from .backend import MorrisBackend, SimulationTransport
from .coordinator_protocol import hex_to_rgb
from .morris_game import IllegalMove

log = logging.getLogger(__name__)


def demo_plan(action):
    """Plan against the browser snapshot without touching live hardware or game state."""
    robot, goal, positions = action["robot"], action["goal"], action["positions"]
    if (type(robot) is not int or not 1 <= robot <= 6 or type(goal) is not int or not 0 <= goal < 9
            or not isinstance(positions, list) or len(positions) != 6
            or any(type(n) is not int or not 0 <= n < 15 for n in positions)
            or len(set(positions)) != 6):
        raise ValueError("Trạng thái bàn Demo không hợp lệ.")
    live = {i: n if n < 9 else f"bay_{n-8}" for i, n in enumerate(positions, 1)}
    plan = plan_cooperative_line_move(robot, live[robot], goal, live, {}, PHYSICAL_BOARD_NODES_MM, PHYSICAL_BAYS_MM)
    def motion(phase, rid, route):
        return dict(phase=phase, robot=rid, route=[
            n if isinstance(n, int) else int(n.split("_")[1])+8 for n in route])
    return ([motion("pre_yield_steps", s.robot_id, (s.from_node, s.to_node)) for s in plan.pre_yield_steps]
            + [motion("primary_path", robot, plan.primary_route)]
            + [motion("post_restore_steps", s.robot_id, (s.from_node, s.to_node)) for s in plan.post_restore_steps])


class MorrisWebSocketServer:
    def __init__(
        self,
        backend: Optional[MorrisBackend] = None,
        camera: Any = None,
        serial_device: str = "/dev/ttyUSB0",
    ) -> None:
        self.backend = backend or MorrisBackend()
        self.camera = camera
        if camera is not None:
            self.backend.camera = camera
        self.serial_device = serial_device
        self.clients: Set[asyncio.Queue[Dict[str, Any]]] = set()
        self._loop = None
        self._motion_task = None
        self.backend.subscribe(self._publish)

    def _publish(self, event: Dict[str, Any]) -> None:
        if self._loop is not None:
            self._loop.call_soon_threadsafe(self._broadcast, event)
        else:
            self._broadcast(event)

    def _broadcast(self, event: Dict[str, Any]) -> None:
        for queue in tuple(self.clients):
            queue.put_nowait(event)

    async def _send_error(self, queue: asyncio.Queue[Dict[str, Any]], message: str) -> None:
        await queue.put({"type": "fault", "message": message})

    def _ensure_hardware_transport_if_available(self) -> None:
        if not isinstance(self.backend.transport, SimulationTransport):
            return
        if getattr(self.backend, "_saved_hardware_transport", None) is not None:
            return
        try:
            from .serial_coordinator import open_serial_transport

            hw = open_serial_transport(self.serial_device)
            self.backend._saved_hardware_transport = hw
            self.backend._bind_transport_callbacks(hw)
        except Exception:
            pass

    def _handle_action(self, action: Dict[str, Any]) -> None:
        action_type = action.get("type")
        if action_type == "join_game":
            if action.get("debug") is True:
                self.backend.sync_board_from_camera(self.camera)
                return
            self.backend.join_game(
                action.get("mode", "pva"),
                int(action.get("player_team", 1)),
                int(action.get("first_player", 1)),
            )
            if self.backend.mode == "pva" and self.backend.state.current_player != self.backend.player_team:
                self.backend.ai_move()
            return
        if action_type in ("select_move", "move_request"):
            source = action.get("from_node", action.get("from"))
            self.backend.request_move(
                int(action.get("player", self.backend.state.current_player)),
                None if source is None else int(source),
                int(action["to_node"] if "to_node" in action else action["to"]),
                None if action.get("robot_id") is None else int(action["robot_id"]),
            )
            if (
                self.backend.mode == "pva"
                and self.backend.state.winner is None
                and not self.backend.state.is_draw
                and self.backend.state.current_player != self.backend.player_team
            ):
                self.backend.ai_move()
            return
        if action_type == "reset_game":
            self.backend.reset()
            return
        if action_type == "emergency_stop":
            self.backend.emergency_stop()
            return
        if action_type == "calibrate_camera":
            if self.camera is not None:
                self.camera.start_calibration()
                self.backend.camera_online = bool(self.camera.online)
            self.backend._emit("camera_state", status="calibrating")
            return
        if action_type in ("get_camera_roi", "sync_camera_roi"):
            resync_board = bool(action.get("sync_board", False))
            if resync_board:
                self.backend.sync_board_from_camera(self.camera)
            else:
                self.backend.sync_poses_from_camera(self.camera, sync_board_occupancy=False)
            return
        if action_type == "sync_board_from_camera":
            self.backend.sync_board_from_camera(self.camera)
            return
        if action_type == "debug_ai_move":
            self.backend.debug_ai_move()
            return
        if action_type == "debug_move_robot":
            self.backend.debug_move_robot(int(action["robot_id"]), int(action["to_node"]))
            return
        if action_type == "ping":
            self.backend._emit("pong")
            return
        if action_type == "set_simulation_mode":
            enabled = bool(action.get("enabled", True))
            hw = None
            if not enabled:
                try:
                    from .serial_coordinator import open_serial_transport

                    hw = getattr(self.backend, "_saved_hardware_transport", None) or open_serial_transport(
                        self.serial_device
                    )
                except Exception as exc:
                    log.warning("Cannot open serial coordinator %s: %s", self.serial_device, exc)
            self.backend.set_simulation_mode(enabled, hardware_transport=hw)
            return
        if action_type == "hardware_check":
            self.backend.hardware_check(
                camera=self.camera,
                serial_device=str(action.get("serial_device", self.serial_device)),
            )
            return
        if action_type == "set_led":
            self._ensure_hardware_transport_if_available()
            rid = int(action["robot_id"])
            if "hex" in action and action["hex"]:
                r, g, b = hex_to_rgb(str(action["hex"]))
            else:
                r = int(action.get("r", 0))
                g = int(action.get("g", 0))
                b = int(action.get("b", 0))
            brightness = int(action.get("brightness", 200))
            self.backend.set_robot_led(rid, r, g, b, brightness)
            self.backend._emit(
                "led_applied",
                robot_id=rid,
                r=r,
                g=g,
                b=b,
                brightness=brightness,
            )
            return
        if action_type in ("set_team_color", "set_team_colors"):
            self._ensure_hardware_transport_if_available()
            brightness = int(action.get("brightness", 200))
            if action_type == "set_team_colors" or ("team1" in action or "team2" in action):
                if "team1" in action and action["team1"]:
                    r1, g1, b1 = hex_to_rgb(str(action["team1"]))
                    self.backend.set_team_color(1, r1, g1, b1, brightness)
                if "team2" in action and action["team2"]:
                    r2, g2, b2 = hex_to_rgb(str(action["team2"]))
                    self.backend.set_team_color(2, r2, g2, b2, brightness)
                return

            team = int(action.get("team", 1))
            if "hex" in action and action["hex"]:
                r, g, b = hex_to_rgb(str(action["hex"]))
            else:
                r = int(action.get("r", 0))
                g = int(action.get("g", 0))
                b = int(action.get("b", 0))
            self.backend.set_team_color(team, r, g, b, brightness)
            return
        raise ValueError("unsupported action type: %s" % action_type)

    async def _camera_roi_Loop(self) -> None:
        """Định kỳ đồng bộ và đẩy trạng thái ROI bàn cờ từ camera thực tế xuống Web Dashboard."""
        while True:
            await asyncio.sleep(0.5)
            if self.camera is not None and self.clients:
                try:
                    self.backend.sync_poses_from_camera(self.camera, sync_board_occupancy=False)
                except Exception as exc:
                    log.debug("Camera ROI sync error: %s", exc)

    async def _run_motion(self, action: Dict[str, Any], queue: asyncio.Queue) -> None:
        try:
            await asyncio.to_thread(self._handle_action, action)
        except (KeyError, TypeError, ValueError, RuntimeError, OSError) as error:
            await self._send_error(queue, str(error))

    async def handler(self, websocket: Any) -> None:
        self._loop = asyncio.get_running_loop()
        queue: asyncio.Queue[Dict[str, Any]] = asyncio.Queue()
        self.clients.add(queue)
        peer = getattr(websocket, "remote_address", "unknown")
        log.info("Client connected: %s  (total: %d)", peer, len(self.clients))
        try:
            await queue.put({"type": "hello_ack", "mode": self.backend.mode})
            if self.camera is not None:
                self.backend.sync_poses_from_camera(self.camera, sync_board_occupancy=False)
            self.backend.snapshot()
            sender = asyncio.create_task(self._sender(websocket, queue))
            try:
                async for raw_message in websocket:
                    try:
                        action = json.loads(raw_message)
                        if not isinstance(action, dict):
                            raise ValueError("message must be a JSON object")
                        kind = action.get("type")
                        if kind == "plan_demo":
                            reply = {"type": "demo_plan", "request": action.get("request")}
                            try:
                                reply["motions"] = demo_plan(action)
                            except (ValueError, KeyError, TypeError) as error:
                                reply["error"] = str(error)
                            await queue.put(reply)
                            continue
                        running = self._motion_task is not None and not self._motion_task.done()
                        cancel = getattr(self.backend.transport, "motion_cancel", None)
                        if running:
                            if kind == "emergency_stop" and cancel is not None:
                                cancel.set()
                            elif kind == "ping":
                                self._handle_action(action)
                            else:
                                raise IllegalMove("Máy chủ đang điều khiển xe.")
                        elif cancel is not None and kind in ("join_game", "select_move", "move_request", "debug_move_robot", "debug_ai_move"):
                            cancel.clear()
                            self._motion_task = asyncio.create_task(self._run_motion(action, queue))
                        else:
                            self._handle_action(action)
                    except (KeyError, TypeError, ValueError, IllegalMove, RuntimeError) as error:
                        log.warning("Bad action from %s: %s", peer, error)
                        await self._send_error(queue, str(error))
            finally:
                sender.cancel()
                await asyncio.gather(sender, return_exceptions=True)
        finally:
            self.clients.discard(queue)
            log.info("Client disconnected: %s  (total: %d)", peer, len(self.clients))

    async def _sender(self, websocket: Any, queue: asyncio.Queue[Dict[str, Any]]) -> None:
        while True:
            await websocket.send(json.dumps(await queue.get(), separators=(",", ":")))

    async def serve(self, host: str = "0.0.0.0", port: int = 8765) -> None:
        try:
            import websockets
        except ImportError as error:
            raise RuntimeError("install the optional 'websockets' package to run the server") from error

        roi_task = asyncio.create_task(self._camera_roi_Loop())
        try:
            async with websockets.serve(self.handler, host, port):
                await asyncio.Future()
        finally:
            roi_task.cancel()


def build_backend(transport_mode: str = "simulation", serial_device: str = "/dev/ttyUSB0") -> MorrisBackend:
    """Build a backend for either an offline VM demo or Raspberry Pi hardware."""
    if transport_mode == "simulation":
        return MorrisBackend(transport=SimulationTransport())
    if transport_mode == "serial":
        from .serial_coordinator import open_serial_transport

        return MorrisBackend(transport=open_serial_transport(serial_device))
    raise ValueError("transport must be simulation or serial")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Three Men's Morris WebSocket backend")
    parser.add_argument("--host", default="0.0.0.0", help="listen address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8765, help="listen port (default: 8765)")
    parser.add_argument(
        "--transport",
        choices=("simulation", "serial"),
        default="simulation",
        help="robot transport (default: simulation; no hardware required)",
    )
    parser.add_argument("--camera", action="store_true", help="bật MJPEG camera service (cổng --camera-port)")
    parser.add_argument("--camera-port", type=int, default=8080)
    parser.add_argument(
        "--camera-device",
        type=lambda v: int(v) if str(v).isdigit() else v,
        default=None,
        help="chỉ số /dev/videoN hoặc URL luồng IP Webcam http://... (mặc định tự dò)",
    )
    parser.add_argument("--serial-device", default="/dev/ttyUSB0", help="serial device for --transport serial")
    return parser.parse_args()


def main() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    args = parse_args()
    backend = build_backend(args.transport, args.serial_device)
    camera = None
    if args.camera:
        import threading

        from .camera_service import CameraService, serve as serve_camera

        camera = CameraService(device_index=args.camera_device, allow_three_corner_fallback=True)
        if not camera.calibrated:
            camera.start_calibration()
        camera.start()
        http_server = serve_camera(camera, args.host, args.camera_port)
        threading.Thread(target=http_server.serve_forever, name="camera-http", daemon=True).start()
        log.info("Camera MJPEG tại http://%s:%d/video", args.host, args.camera_port)
    log.info("Starting %s transport on ws://%s:%d", args.transport, args.host, args.port)
    asyncio.run(MorrisWebSocketServer(backend, camera, args.serial_device).serve(args.host, args.port))


if __name__ == "__main__":
    main()
