"""Tests for the Pi Serial Coordinator adapter using a fake serial port."""

import unittest

from .board_planner import MotionPath
from .coordinator_protocol import decode_message, encode_message
from .serial_coordinator import SerialCoordinatorTransport


class FakeSerial:
    def __init__(self):
        self.writes = []
        self.responses = []

    def write(self, data):
        self.writes.append(data)
        message = decode_message(data)
        self.responses.append(encode_message(message.sequence, "ack", {"status": "completed"}))

    def readline(self):
        return self.responses.pop(0) if self.responses else b""


def _two_waypoint_path() -> MotionPath:
    return MotionPath(
        node_ids=(0, 1),
        waypoints=((0.0, 0.0, 0.0, 0.0, 0), (100.0, 0.0, 0.0, 1.0, 0)),
        cost_mm=100.0,
    )


class SerialCoordinatorTests(unittest.TestCase):
    def test_execute_sends_each_trajectory_waypoint(self):
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port, ack_timeout_s=0.01)

        result = transport.execute(1, _two_waypoint_path())

        self.assertEqual(result["status"], "completed")
        self.assertEqual(len(serial_port.writes), 2)
        self.assertEqual(decode_message(serial_port.writes[1]).payload["x_mm"], 100)

    def test_emergency_stop_uses_high_level_command(self):
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port)

        transport.emergency_stop()

        message = decode_message(serial_port.writes[0])
        self.assertEqual(message.message_type, "emergency_stop")
        self.assertEqual(message.payload["scope"], "all")

    def test_move_id_is_consistent_across_all_waypoints(self):
        """Every waypoint in one execute() call must carry the same move_id.

        Before the fix, move_id was set to the sequence counter which
        increments per waypoint, so each waypoint had a different move_id.
        The ESP32 Coordinator would be unable to group them into one move.
        """
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port, ack_timeout_s=0.01)
        logical_move_id = 7

        transport.execute(1, _two_waypoint_path(), move_id=logical_move_id)

        move_ids = [
            decode_message(raw).payload["move_id"]
            for raw in serial_port.writes
        ]
        # All waypoints must share the same logical move_id.
        self.assertTrue(all(mid == logical_move_id for mid in move_ids),
                        f"move_ids were not all {logical_move_id}: {move_ids}")

    def test_move_id_differs_from_sequence_counter(self):
        """move_id must remain stable even though the sequence counter advances."""
        serial_port = FakeSerial()
        transport = SerialCoordinatorTransport(serial_port, ack_timeout_s=0.01)

        transport.execute(1, _two_waypoint_path(), move_id=42)

        packets = [decode_message(raw) for raw in serial_port.writes]
        # Sequence numbers advance (0, 1) but move_id stays 42.
        sequences = [p.sequence for p in packets]
        move_ids = [p.payload["move_id"] for p in packets]
        self.assertEqual(len(set(sequences)), 2, "sequence numbers must be unique")
        self.assertEqual(set(move_ids), {42}, "move_id must be fixed at 42")

    def test_ping_roster_identifies_online_and_missing_robots(self):
        """ping_roster(robot_id=0) parses online_ids and missing_ids from Coordinator ACK."""
        class RosterSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                # Simulate Coordinator receiving robot_status from Xe 1..5 and returning roster ACK
                self.responses.append(
                    encode_message(32768, "robot_status", {"robot_id": 1, "status": "idle", "position": "0", "battery": 95})
                )
                self.responses.append(
                    encode_message(
                        msg.sequence,
                        "ack",
                        {
                            "status": "completed",
                            "robot_id": 0,
                            "active_peers": 5,
                            "total_robots": 6,
                            "online_ids": [1, 2, 3, 4, 5],
                            "missing_ids": [6],
                        },
                    )
                )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        events = []
        port = RosterSerial()
        transport = SerialCoordinatorTransport(port, ack_timeout_s=0.05, on_event=events.append)
        roster = transport.ping_roster(timeout_s=0.05)

        sent = decode_message(port.writes[0])
        self.assertEqual(sent.message_type, "ping")
        self.assertEqual(sent.payload["robot_id"], 0)
        self.assertEqual(roster["active_peers"], 5)
        self.assertEqual(roster["online_ids"], [1, 2, 3, 4, 5])
        self.assertEqual(roster["missing_ids"], [6])
        self.assertEqual(transport.robot_states[1]["status"], "idle")
        self.assertEqual(events[0]["type"], "robot_status")

    def test_open_serial_transport_disables_rts_dtr_and_resets_buffer(self):
        """open_serial_transport disables dsrdtr/rtscts, sets rts=False and dtr=False, sleeps 2.5s, and flushes input."""
        import sys
        import types
        from unittest.mock import patch
        from .serial_coordinator import open_serial_transport

        created = {}

        class DummySerialInstance:
            def __init__(self, device, baudrate=115200, timeout=0.05, dsrdtr=True, rtscts=True):
                created["device"] = device
                created["baudrate"] = baudrate
                created["timeout"] = timeout
                created["dsrdtr"] = dsrdtr
                created["rtscts"] = rtscts
                self.rts = True
                self.dtr = True
                self.buffer_reset = False

            def reset_input_buffer(self):
                self.buffer_reset = True

        fake_serial_module = types.SimpleNamespace(Serial=DummySerialInstance)
        with patch.dict(sys.modules, {"serial": fake_serial_module}), patch("time.sleep") as mock_sleep:
            transport = open_serial_transport("/dev/ttyUSB0", baudrate=115200, timeout_s=0.05)

        self.assertEqual(created["device"], "/dev/ttyUSB0")
        self.assertFalse(created["dsrdtr"])
        self.assertFalse(created["rtscts"])
        self.assertFalse(transport.serial_port.rts)
        self.assertFalse(transport.serial_port.dtr)
        self.assertTrue(transport.serial_port.buffer_reset)
        mock_sleep.assert_called_once_with(2.5)

    def test_in_transit_moving_telemetry_and_pose_ack_are_parsed(self):
        """Moving status packets during waypoint execution stream pose events and ACK returns final pose."""
        class StreamingSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                idx = msg.payload["index"]
                if idx == 0:
                    self.responses.append(
                        encode_message(
                            msg.sequence,
                            "ack",
                            {
                                "status": "reached",
                                "robot_id": 1,
                                "move_id": msg.payload["move_id"],
                                "wp_index": 0,
                                "x_mm": 0.0,
                                "y_mm": 0.0,
                                "yaw_rad": 0.0,
                                "tick_A": 0,
                                "tick_B": 0,
                            },
                        )
                    )
                else:
                    # Emit periodic MOVING telemetry before final ACK
                    self.responses.append(
                        encode_message(
                            36864,
                            "robot_status",
                            {
                                "robot_id": 1,
                                "status": "moving",
                                "position": "1",
                                "move_id": msg.payload["move_id"],
                                "wp_index": 1,
                                "x_mm": 55.0,
                                "y_mm": 1.5,
                                "yaw_rad": 0.02,
                                "tick_A": 290,
                                "tick_B": 288,
                                "rssi_dbm": -48,
                            },
                        )
                    )
                    self.responses.append(
                        encode_message(
                            msg.sequence,
                            "ack",
                            {
                                "status": "completed",
                                "robot_id": 1,
                                "move_id": msg.payload["move_id"],
                                "wp_index": 1,
                                "x_mm": 99.2,
                                "y_mm": 0.8,
                                "yaw_rad": 0.01,
                                "tick_A": 530,
                                "tick_B": 529,
                            },
                        )
                    )

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        events = []
        port = StreamingSerial()
        transport = SerialCoordinatorTransport(port, ack_timeout_s=0.1, on_event=events.append)
        result = transport.execute(1, _two_waypoint_path(), move_id=3)

        self.assertEqual(result["status"], "completed")
        self.assertAlmostEqual(result["ack"]["x_mm"], 99.2)
        self.assertEqual(result["ack"]["tick_A"], 530)
        moving_events = [e for e in events if e.get("type") == "robot_status" and e.get("status") == "moving"]
        self.assertEqual(len(moving_events), 1)
        self.assertAlmostEqual(moving_events[0]["x_mm"], 55.0)
        self.assertAlmostEqual(moving_events[0]["yaw_rad"], 0.02)

    def test_in_transit_corridor_deviation_triggers_emergency_stop(self):
        """If fresh Camera ArUco sees robot deviate > deviation_abort_mm from segment, emergency_stop fires."""
        class SlowSerial:
            def __init__(self):
                self.writes = []
                self.responses = []

            def write(self, data):
                self.writes.append(data)
                msg = decode_message(data)
                if msg.message_type == "waypoint" and msg.payload["index"] == 0:
                    self.responses.append(encode_message(msg.sequence, "ack", {"status": "reached"}))

            def readline(self):
                return self.responses.pop(0) if self.responses else b""

        events = []
        port = SlowSerial()
        transport = SerialCoordinatorTransport(
            port,
            ack_timeout_s=0.25,
            on_event=events.append,
            camera_pose_provider=lambda rid: {"robot_id": rid, "x_mm": 50.0, "y_mm": 180.0, "stale": False},
            deviation_warn_mm=85.0,
            deviation_abort_mm=145.0,
        )
        res = transport.execute(1, _two_waypoint_path(), move_id=9)
        self.assertEqual(res["status"], "corridor_deviation_abort")
        msg_types = [decode_message(w).message_type for w in port.writes]
        self.assertIn("emergency_stop", msg_types)


if __name__ == "__main__":
    unittest.main()
