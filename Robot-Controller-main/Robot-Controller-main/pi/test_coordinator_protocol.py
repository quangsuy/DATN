"""Focused tests for the Pi-to-Coordinator protocol."""

import unittest

from .coordinator_protocol import ProtocolError, decode_message, waypoint_message


class CoordinatorProtocolTests(unittest.TestCase):
    def test_waypoint_round_trip(self):
        encoded = waypoint_message(42, 1, 17, 2, 4, 185, 240, 1570, 120)
        message = decode_message(encoded)

        self.assertEqual(message.sequence, 42)
        self.assertEqual(message.message_type, "waypoint")
        self.assertEqual(message.payload["robot_id"], 1)
        self.assertEqual(message.payload["heading_mrad"], 1570)

    def test_invalid_robot_is_rejected(self):
        with self.assertRaises(ProtocolError):
            waypoint_message(1, 7, 1, 0, 1, 0, 0, 0, 100)

    def test_invalid_json_is_rejected(self):
        with self.assertRaises(ProtocolError):
            decode_message(b"not-json\n")

    def test_oversized_packet_is_rejected(self):
        with self.assertRaises(ProtocolError):
            decode_message(b"x" * 513)

    def test_decode_moving_and_ack_with_full_pose_fields(self):
        """Coordinator JSON-Lines packets carrying x_mm, y_mm, yaw_rad, tick_A, tick_B fit <= 512B and decode cleanly."""
        from .coordinator_protocol import encode_message

        moving_raw = encode_message(
            36865,
            "robot_status",
            {
                "robot_id": 2,
                "status": "moving",
                "position": "1",
                "move_id": 5,
                "wp_index": 1,
                "x_mm": 124.5,
                "y_mm": 449.2,
                "yaw_rad": 0.014,
                "tick_A": 1820,
                "tick_B": 1815,
                "battery": 255,
                "rssi_dbm": -52,
            },
        )
        self.assertLessEqual(len(moving_raw), 512)
        env = decode_message(moving_raw)
        self.assertEqual(env.message_type, "robot_status")
        self.assertEqual(env.payload["status"], "moving")
        self.assertAlmostEqual(env.payload["x_mm"], 124.5)
        self.assertEqual(env.payload["tick_A"], 1820)

        ack_raw = encode_message(
            18,
            "ack",
            {
                "status": "completed",
                "robot_id": 2,
                "move_id": 5,
                "wp_index": 1,
                "x_mm": 450.0,
                "y_mm": 450.0,
                "yaw_rad": 0.0,
                "tick_A": 2380,
                "tick_B": 2381,
                "error_code": 0,
            },
        )
        ack_env = decode_message(ack_raw)
        self.assertEqual(ack_env.message_type, "ack")
        self.assertEqual(ack_env.payload["status"], "completed")
        self.assertEqual(ack_env.payload["x_mm"], 450.0)
        self.assertEqual(ack_env.payload["tick_B"], 2381)


if __name__ == "__main__":
    unittest.main()
