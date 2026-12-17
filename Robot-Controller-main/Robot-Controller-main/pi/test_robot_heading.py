import math
import unittest

import cv2
import numpy as np

from .backend import MorrisBackend
from .board_model import initial_heading_mrad, initial_heading_rad
from .board_planner import segment_heading_mrad
from .camera_service import CORNER_IDS, CameraService
from .test_camera_service import synthetic_board


def board_with_robot(robot_id: int, rotate_code=None, with_corners: bool = True) -> np.ndarray:
    frame = synthetic_board() if with_corners else np.full((480, 640, 3), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    marker = cv2.aruco.generateImageMarker(dictionary, robot_id, 70)
    if rotate_code is not None:
        marker = cv2.rotate(marker, rotate_code)
    frame[200:270, 285:355] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)  # giua anh, giua 4 marker goc
    return frame


def heading_of(frame: np.ndarray, robot_id: int = 3) -> dict:
    svc = CameraService(source=lambda: frame, calib_path="nonexistent.json")
    corners, ids = svc._detect(frame)
    return svc.robots[robot_id]


class RobotHeadingTests(unittest.TestCase):
    def assertAngle(self, actual: float, expected: float, tol: float = 5.0) -> None:
        diff = abs((actual - expected + 180) % 360 - 180)
        self.assertLess(diff, tol, "%s != %s" % (actual, expected))

    def test_drop_to_center_retains_last_diagonal_heading(self):
        from .board_model import PHYSICAL_BAYS_MM
        from .board_planner import graph_route_to_trajectory
        nodes = {6: (0, 900), 4: (450, 450)}
        path = graph_route_to_trajectory(("bay_3", 6, 4), nodes, PHYSICAL_BAYS_MM,
                                         (*PHYSICAL_BAYS_MM[3], 0))
        self.assertEqual(len(path.waypoints), 3)
        self.assertAlmostEqual(path.waypoints[-1][2], -math.pi / 4)

    def test_initial_heading_team1_zero_and_team2_pi(self):
        """Team 1 (robots 1..3) start at 0.0 rad (0 mrad); Team 2 (robots 4..6) start at pi rad (3142 mrad)."""
        backend = MorrisBackend()
        for rid in (1, 2, 3):
            self.assertAlmostEqual(initial_heading_rad(rid), 0.0, places=6)
            self.assertEqual(initial_heading_mrad(rid), 0)
            self.assertAlmostEqual(backend.robots[rid].heading_rad, 0.0, places=6)
        for rid in (4, 5, 6):
            self.assertAlmostEqual(initial_heading_rad(rid), math.pi, places=6)
            self.assertEqual(initial_heading_mrad(rid), 3142)
            self.assertAlmostEqual(backend.robots[rid].heading_rad, math.pi, places=6)

    def test_heading_persists_across_turns_and_is_not_reset_to_zero(self):
        """After a robot moves along a vertical or diagonal segment, its ending heading is preserved
        for the start of the next turn rather than being reset to 0.
        """
        backend = MorrisBackend()
        backend.join_game("pvp", player_team=1, first_player=2)
        # Team 2 Robot 4 starts in bay_4 (350, 0) with heading = pi and drops to node 5 (200, 100) via node 2 (200, 0)
        backend.request_move(2, None, 5, robot_id=4)
        # Final segment was node 2 (200, 0) -> node 5 (200, 100), so dy=+100, dx=0 -> heading = +pi/2 (1571 mrad)
        self.assertAlmostEqual(backend.robots[4].heading_rad, math.pi / 2, places=4)
        self.assertEqual(segment_heading_mrad((200.0, 0.0), (200.0, 100.0)), 1571)

    def test_image_heading_follows_marker_rotation(self):
        self.assertAngle(heading_of(board_with_robot(3))["image_heading_deg"], 0)
        self.assertAngle(heading_of(board_with_robot(3, cv2.ROTATE_90_CLOCKWISE))["image_heading_deg"], 90)
        self.assertAngle(heading_of(board_with_robot(3, cv2.ROTATE_180))["image_heading_deg"], 180)
        self.assertAngle(heading_of(board_with_robot(3, cv2.ROTATE_90_COUNTERCLOCKWISE))["image_heading_deg"], 270)

    def test_only_robot_ids_are_tracked(self):
        svc = CameraService(source=lambda: None, calib_path="nonexistent.json")
        svc._detect(board_with_robot(3))
        self.assertEqual(list(svc.robots), [3])  # marker 90-93 khong phai xe

    def test_board_pose_available_after_calibration(self):
        frame = board_with_robot(2, cv2.ROTATE_90_CLOCKWISE)
        svc = CameraService(source=lambda: frame, calib_path="nonexistent.json", detect_every=1)
        svc.start_calibration()
        for _ in range(20):
            svc._detect(frame)
        self.assertTrue(svc.calibrated)
        svc._detect(frame)
        pose = svc.robots[2]
        self.assertAngle(pose["heading_deg"], 90)
        self.assertTrue(0 < pose["board_x"] < 800 and 0 < pose["board_y"] < 800)
        self.assertIn("2", svc.status()["robots"])
        # Centered marker maps to B2 (node index 4) in camera_board
        roi = svc.board_roi_snapshot()
        self.assertEqual(roi["camera_board"][4], 2)

    def test_wrap_angle_rad_and_wp0_heading_mrad_sync(self):
        """Camera wrap_angle_rad normalizes into [-pi, pi] and wp_index == 0 carries the synchronized ArUco heading_mrad."""
        self.assertAlmostEqual(CameraService.wrap_angle_rad(0.0), 0.0, places=6)
        self.assertAlmostEqual(CameraService.wrap_angle_rad(3.0 * math.pi), math.pi, places=6)
        self.assertAlmostEqual(CameraService.wrap_angle_rad(-3.0 * math.pi), -math.pi, places=6)
        self.assertAlmostEqual(CameraService.wrap_angle_rad(math.pi + 0.5), -math.pi + 0.5, places=6)

        backend = MorrisBackend()
        events = []
        backend.subscribe(events.append)
        backend.join_game("pvp", player_team=1, first_player=2)
        # Team 2 Robot 6 starts at bay_6 with heading = pi (3142 mrad)
        backend.request_move(2, None, 8, robot_id=6)
        move_starts = [e for e in events if e.get("type") == "move_start" and e.get("robot_id") == 6]
        self.assertEqual(len(move_starts), 1)
        wp0 = move_starts[0]["waypoints"][0]
        self.assertEqual(wp0["heading_mrad"], 3142)


if __name__ == "__main__":
    unittest.main()
