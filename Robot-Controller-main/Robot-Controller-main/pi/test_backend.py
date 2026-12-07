"""Integration tests for the authoritative Raspberry Pi backend."""

import unittest

from .backend import MorrisBackend
from .morris_game import IllegalMove, Move


class BackendTests(unittest.TestCase):
    def test_pva_honors_human_team_and_first_player(self):
        backend = MorrisBackend()
        backend.join_game("pva", player_team=2, first_player=2)

        self.assertEqual(backend.state.current_player, 2)
        with self.assertRaises(IllegalMove):
            backend.request_move(1, None, 0, robot_id=1)

        backend.request_move(2, None, 0, robot_id=4)
        self.assertEqual(backend.state.current_player, 1)

    def test_transport_exception_marks_robot_as_failed(self):
        class BrokenTransport:
            def execute(self, robot_id, path, move_id=0):
                raise OSError("USB disconnected")

            def emergency_stop(self):
                pass

        backend = MorrisBackend(transport=BrokenTransport())
        with self.assertRaises(RuntimeError):
            backend.request_move(1, None, 0, robot_id=1)

        self.assertEqual(backend.robots[1].status, "error")
        self.assertIsNone(backend.moving_robot_id)
        with self.assertRaises(IllegalMove):
            backend.request_move(1, None, 1, robot_id=1)

    def test_hardware_stop_requires_position_resynchronization(self):
        class HardwareTransport:
            def execute(self, robot_id, path, move_id=0):
                return {"status": "completed"}

            def emergency_stop(self):
                pass

        backend = MorrisBackend(transport=HardwareTransport())
        backend.emergency_stop()
        with self.assertRaises(IllegalMove):
            backend.request_move(1, None, 0, robot_id=1)

        backend.resync_positions({robot_id: None for robot_id in range(1, 7)})
        backend.request_move(1, None, 0, robot_id=1)

    def test_drop_path_uses_obstacle_aware_route_from_bay(self):
        backend = MorrisBackend()
        backend.robots[2].current_node = 3

        path = backend._path_for_move(backend.robots[1], Move(1, None, 2, 1))

        self.assertNotIn(3, path.node_ids[1:-1])
        self.assertEqual(path.waypoints[0][:2], (-140.0, 0.0))

    def test_drop_evasion_temporarily_clears_blocked_bay_entrance(self):
        backend = MorrisBackend()
        backend.join_game("pvp", player_team=1, first_player=2)
        backend.robots[1].current_node = 2
        events = []
        backend.subscribe(events.append)

        backend.request_move(2, None, 1, robot_id=4)

        self.assertEqual(backend.state.board[1], 2)
        self.assertEqual(backend.robots[1].current_node, 2)
        self.assertEqual(backend.robots[4].current_node, 1)
        self.assertEqual(
            [event["action"] for event in events if event["type"] == "evasion_step"],
            ["clear_bay_entrance", "restore_blocking_robot"],
        )

    def test_simulation_move_emits_frontend_events_and_commits_state(self):
        backend = MorrisBackend()
        events = []
        backend.subscribe(events.append)

        backend.request_move(1, None, 0, robot_id=1)

        event_types = [event["type"] for event in events]
        self.assertEqual(backend.state.board[0], 1)
        self.assertIn("move_start", event_types)
        self.assertIn("robot_status", event_types)
        self.assertIn("move_complete", event_types)
        self.assertEqual(backend.robots[1].current_node, 0)

    def test_backend_rejects_move_during_active_motion(self):
        class PendingTransport:
            def execute(self, robot_id, path, move_id=0):
                return {"status": "pending"}

            def emergency_stop(self):
                pass

        backend = MorrisBackend(transport=PendingTransport())
        with self.assertRaises(RuntimeError):
            backend.request_move(1, None, 0, robot_id=1)
        self.assertIsNone(backend.state.board[0])

    def test_pva_auto_runs_ai_after_human_move(self):
        backend = MorrisBackend()
        backend.join_game("pva", 1)
        backend.request_move(1, None, 0, robot_id=1)
        backend.ai_move()

        self.assertEqual(backend.state.current_player, 1)
        self.assertEqual(sum(cell is not None for cell in backend.state.board), 2)

    def test_emergency_stop_emits_fault(self):
        backend = MorrisBackend()
        events = []
        backend.subscribe(events.append)

        backend.emergency_stop()

        self.assertEqual(events[-1]["type"], "fault")

    def test_closed_loop_camera_and_odom_verification_passes_within_tolerance(self):
        """Post-waypoint verification marks CAMERA+ODOM OK when fresh ArUco pose is within <= 40mm."""
        from .coordinator_protocol import decode_message, encode_message
        from .serial_coordinator import SerialCoordinatorTransport

        class PoseSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                p = msg.payload
                status = "completed" if p["index"] == p["count"] - 1 else "reached"
                self.responses.append(
                    encode_message(
                        msg.sequence,
                        "ack",
                        {
                            "status": status,
                            "robot_id": p["robot_id"],
                            "move_id": p["move_id"],
                            "wp_index": p["index"],
                            "x_mm": float(p["x_mm"]) - 6.0,
                            "y_mm": float(p["y_mm"]) + 4.0,
                            "yaw_rad": p["heading_mrad"] / 1000.0,
                            "tick_A": 400,
                            "tick_B": 402,
                        },
                    )
                )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        class FakeFreshCamera:
            calibrated = True
            online = True

            def status(self):
                return {"online": True, "calibrated": True, "fps": 25.0, "camera_board": [None] * 9, "robot_poses": {}}

            def get_fresh_robot_pose(self, robot_id, max_age_s=0.5):
                # Robot 1 dropped from bay_1 (-140, 0) to node 0 (0, 0): fresh camera sees (12.0, -9.0) -> err = 15mm <= 40mm
                return {
                    "robot_id": robot_id,
                    "x_mm": 12.0,
                    "y_mm": -9.0,
                    "heading_rad": 0.02,
                    "stale": False,
                    "age_ms": 20,
                }

        port = PoseSerial()
        transport = SerialCoordinatorTransport(port, ack_timeout_s=0.2)
        backend = MorrisBackend(transport=transport, camera=FakeFreshCamera(), verify_settle_wait_s=0.0)
        events = []
        backend.subscribe(events.append)
        backend.join_game("pvp", player_team=1, first_player=1)

        backend.request_move(1, None, 0, robot_id=1)

        verifies = [e for e in events if e.get("type") == "waypoint_verified"]
        self.assertEqual(len(verifies), 1)
        self.assertEqual(verifies[0]["status"], "CAMERA+ODOM OK")
        self.assertEqual(verifies[0]["verified_by"], "camera+odom")
        self.assertAlmostEqual(backend.robots[1].x_mm, 12.0)
        self.assertAlmostEqual(backend.robots[1].y_mm, -9.0)

    def test_closed_loop_stale_camera_falls_back_to_odom_only(self):
        """When camera tag is occluded/stale (HOLD_TTL_S), backend ignores stale cache and uses ODOM ONLY if <= 35mm."""
        from .coordinator_protocol import decode_message, encode_message
        from .serial_coordinator import SerialCoordinatorTransport

        class PoseSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                p = msg.payload
                status = "completed" if p["index"] == p["count"] - 1 else "reached"
                self.responses.append(
                    encode_message(
                        msg.sequence,
                        "ack",
                        {
                            "status": status,
                            "robot_id": p["robot_id"],
                            "move_id": p["move_id"],
                            "wp_index": p["index"],
                            "x_mm": float(p["x_mm"]) + 10.0,
                            "y_mm": float(p["y_mm"]) - 8.0,
                            "yaw_rad": 0.0,
                        },
                    )
                )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        class OccludedCamera:
            calibrated = True
            online = True

            def status(self):
                return {"online": True, "calibrated": True, "fps": 20.0, "camera_board": [None] * 9, "robot_poses": {}}

            def get_fresh_robot_pose(self, robot_id, max_age_s=0.5):
                return None  # Stale HOLD_TTL_S pose rejected

        transport = SerialCoordinatorTransport(PoseSerial(), ack_timeout_s=0.2)
        backend = MorrisBackend(transport=transport, camera=OccludedCamera(), verify_settle_wait_s=0.0)
        events = []
        backend.subscribe(events.append)
        backend.join_game("pvp", player_team=1, first_player=1)

        backend.request_move(1, None, 0, robot_id=1)

        verifies = [e for e in events if e.get("type") == "waypoint_verified"]
        self.assertEqual(len(verifies), 1)
        self.assertEqual(verifies[0]["status"], "ODOM ONLY")
        self.assertEqual(verifies[0]["verified_by"], "odom_only")

    def test_closed_loop_triggers_single_micro_waypoint_correction_when_camera_error_exceeds_40mm(self):
        """If Camera sees > 40mm error after waypoint, backend sends 1 corrective micro-waypoint pair (wp0 sync + wp1)."""
        from .coordinator_protocol import decode_message, encode_message
        from .serial_coordinator import SerialCoordinatorTransport

        class MicroCorrSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                p = msg.payload
                status = "completed" if p["index"] == p["count"] - 1 else "reached"
                self.responses.append(
                    encode_message(
                        msg.sequence,
                        "ack",
                        {
                            "status": status,
                            "robot_id": p["robot_id"],
                            "move_id": p["move_id"],
                            "wp_index": p["index"],
                            "x_mm": float(p["x_mm"]),
                            "y_mm": float(p["y_mm"]),
                            "yaw_rad": p["heading_mrad"] / 1000.0,
                        },
                    )
                )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        class SlippingThenCorrectedCamera:
            calibrated = True
            online = True

            def __init__(self):
                self.poses = [
                    # First fresh check right after primary waypoint: robot stopped short at (-58, 12) -> error = 59.2mm > 40mm
                    {"robot_id": 1, "x_mm": -58.0, "y_mm": 12.0, "heading_rad": -0.15, "stale": False},
                    # Second fresh check after micro-waypoint correction: robot is at (-6, 3) -> error = 6.7mm <= 40mm
                    {"robot_id": 1, "x_mm": -6.0, "y_mm": 3.0, "heading_rad": -0.05, "stale": False},
                ]

            def status(self):
                return {"online": True, "calibrated": True, "fps": 25.0, "camera_board": [None] * 9, "robot_poses": {}}

            def get_fresh_robot_pose(self, robot_id, max_age_s=0.5):
                if len(self.poses) > 1:
                    return self.poses.pop(0)
                return self.poses[0]

        port = MicroCorrSerial()
        # Disable in-transit camera polling during the synthetic synchronous serial write->ack so the 2 camera reads
        # occur specifically at post-waypoint verification and post-micro-correction verification.
        transport = SerialCoordinatorTransport(port, ack_timeout_s=0.2)
        cam = SlippingThenCorrectedCamera()
        backend = MorrisBackend(transport=transport, camera=cam, verify_settle_wait_s=0.0)
        transport.camera_pose_provider = None
        events = []
        backend.subscribe(events.append)
        backend.join_game("pvp", player_team=1, first_player=1)

        backend.request_move(1, None, 0, robot_id=1)

        # Expect 2 primary waypoints + 2 corrective micro-waypoints = 4 waypoint packets
        wp_packets = [decode_message(w).payload for w in port.writes if decode_message(w).message_type == "waypoint"]
        self.assertEqual(len(wp_packets), 4)
        # Micro-waypoint 0 syncs actual camera pose (-58, 12) and heading (-150 mrad)
        self.assertEqual(wp_packets[2]["index"], 0)
        self.assertEqual(wp_packets[2]["x_mm"], -58)
        self.assertEqual(wp_packets[2]["y_mm"], 12)
        self.assertEqual(wp_packets[2]["heading_mrad"], -150)
        # Micro-waypoint 1 drives to target (0, 0)
        self.assertEqual(wp_packets[3]["index"], 1)
        self.assertEqual(wp_packets[3]["x_mm"], 0)
        self.assertEqual(wp_packets[3]["y_mm"], 0)

        verifies = [e for e in events if e.get("type") == "waypoint_verified"]
        self.assertEqual([v["status"] for v in verifies], ["CORRECTING", "CAMERA+ODOM OK"])
        self.assertTrue(verifies[1].get("corrected"))

    def test_closed_loop_fails_and_emits_fault_if_still_off_after_micro_correction(self):
        """If robot is still > 40mm off after 1 micro-waypoint attempt, move aborts with VERIFICATION_FAILED fault."""
        from .coordinator_protocol import decode_message, encode_message
        from .serial_coordinator import SerialCoordinatorTransport

        class StuckSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                p = msg.payload
                status = "completed" if p["index"] == p["count"] - 1 else "reached"
                self.responses.append(encode_message(msg.sequence, "ack", {"status": status, "x_mm": -65.0, "y_mm": 0.0}))

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        class AlwaysOffCamera:
            calibrated = True
            online = True

            def status(self):
                return {"online": True, "calibrated": True, "fps": 25.0, "camera_board": [None] * 9, "robot_poses": {}}

            def get_fresh_robot_pose(self, robot_id, max_age_s=0.5):
                return {"robot_id": robot_id, "x_mm": -65.0, "y_mm": 0.0, "heading_rad": 0.0, "stale": False}

        transport = SerialCoordinatorTransport(StuckSerial(), ack_timeout_s=0.2)
        backend = MorrisBackend(transport=transport, camera=AlwaysOffCamera(), verify_settle_wait_s=0.0)
        events = []
        backend.subscribe(events.append)
        backend.join_game("pvp", player_team=1, first_player=1)

        with self.assertRaises(RuntimeError):
            backend.request_move(1, None, 0, robot_id=1)

        faults = [e for e in events if e.get("type") == "fault"]
        self.assertTrue(any(f.get("message") == "VERIFICATION_FAILED" for f in faults))
        self.assertEqual(backend.robots[1].status, "error")
        self.assertFalse(backend.physical_position_valid)

    def test_sync_board_from_camera_updates_virtual_board_and_present_robots(self):
        """sync_board_from_camera maps detected ArUco robots onto board nodes & staging bays and emits full snapshot."""

        class OneRobotOnBoardOneInBayCamera:
            online = True
            calibrated = True

            def status(self):
                cam_board = [None] * 9
                cam_board[4] = 1  # Xe #1 đang đứng ở tâm B2 (node 4)
                return {
                    "online": True,
                    "calibrated": True,
                    "fps": 24.0,
                    "camera_board": cam_board,
                    "robot_poses": {
                        "1": {
                            "robot_id": 1,
                            "team": 1,
                            "x_mm": 448.0,
                            "y_mm": 452.0,
                            "heading_rad": 0.0,
                            "heading_deg": 90.0,
                            "node_index": 4,
                            "node_name": "B2",
                            "zone": "B2",
                            "stale": False,
                        },
                        "4": {
                            "robot_id": 4,
                            "team": 2,
                            "x_mm": 1038.0,
                            "y_mm": 449.0,
                            "heading_rad": 3.1416,
                            "heading_deg": 270.0,
                            "node_index": None,
                            "node_name": "bay_5",
                            "zone": "BAY-5",
                            "stale": False,
                        },
                    },
                }

        backend = MorrisBackend(camera=OneRobotOnBoardOneInBayCamera())
        events = []
        backend.subscribe(events.append)

        res = backend.sync_board_from_camera()

        self.assertEqual(res["board"][4], 1)
        self.assertEqual(backend.robots[1].current_node, 4)
        self.assertEqual(backend.robots[1].position, "4")
        self.assertIsNone(backend.robots[4].current_node)
        self.assertEqual(backend.robots[4].position, "BAY-5")
        self.assertEqual(res["present_robot_ids"], [1, 4])

        game_states = [e for e in events if e.get("type") == "game_state"]
        self.assertTrue(len(game_states) >= 1)
        last_gs = game_states[-1]
        self.assertEqual(last_gs["board"][4], 1)
        self.assertEqual(last_gs["present_robot_ids"], [1, 4])
        r1_snap = next(r for r in last_gs["robots"] if r["robot_id"] == 1)
        self.assertEqual(r1_snap["current_node"], 4)
        self.assertTrue(r1_snap["present"])


if __name__ == "__main__":
    unittest.main()
