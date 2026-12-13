import json
import math
import os
import tempfile
import time
import unittest
import urllib.request
from unittest.mock import patch

import cv2
import numpy as np

from .camera_geometry import CameraIntrinsics

from .camera_service import ARENA_LENGTH_MM, ARENA_WIDTH_MM, CORNER_IDS, CameraService, serve


def synthetic_board(width: int = 640, height: int = 480) -> np.ndarray:
    frame = np.full((height, width, 3), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    size = 70
    spots = [(60, 40), (width - 60 - size, 40), (width - 60 - size, height - 40 - size), (60, height - 40 - size)]
    for marker_id, (x, y) in zip(CORNER_IDS, spots):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, size)
        frame[y : y + size, x : x + size] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    return frame


class CameraServiceTests(unittest.TestCase):
    def test_heading_uses_board_mm_and_control_uses_original_frame_time(self):
        with tempfile.TemporaryDirectory() as directory:
            camera = CameraService(calib_path=os.path.join(directory, "calibration.json"))
            camera._matrix = np.eye(3)
            dx, dy = 12.0, 12.0 * ARENA_LENGTH_MM / ARENA_WIDTH_MM
            center = np.array([400.0, 400.0])
            top = np.array([dx, dy])
            side = np.array([dy, -dx])
            quad = np.float32([[center + top - side, center + top + side,
                               center - top + side, center - top - side]])
            ids = np.array([[1]])
            direct = camera._robot_poses([quad], ids)
            warped = camera._robot_poses([quad], ids, already_warped=True)
            self.assertAlmostEqual(direct[1]["heading_rad"], math.pi / 4, places=3)
            self.assertEqual(direct[1]["heading_rad"], warped[1]["heading_rad"])
            captured_at = time.monotonic() - 1.0
            camera._update_tracked_state(direct, {}, captured_at)
            self.assertIsNone(camera.get_fresh_robot_pose(1, max_age_s=0.35))
            camera._update_tracked_state(direct, {}, time.monotonic())
            self.assertIsNone(camera.get_fresh_robot_pose(1))
            camera._allow_measured_planar = True
            direct[1]["pose_source"] = "measured_planar"
            camera._update_tracked_state(direct, {}, time.monotonic())
            self.assertIsNotNone(camera.get_fresh_robot_pose(1))
            camera._using_three_corner_est = True
            self.assertIsNone(camera.get_fresh_robot_pose(1))


    def test_3d_recovers_elevated_tags_at_both_board_edges(self):
        intrinsics = CameraIntrinsics(
            np.float64([[830, 0, 480], [0, 830, 270], [0, 0, 1]]),
            np.float64([-0.13, 0.04, 0.001, -0.002, 0]), (960, 540),
        )
        center = np.float64([465, -1050, 1390])
        direction = np.float64([0, 1, -0.65])
        direction /= np.linalg.norm(direction)
        lateral = np.float64([1, 0, 0])
        rotation = np.vstack((lateral, np.cross(direction, lateral), direction))
        rvec = cv2.Rodrigues(rotation)[0]
        translation = -rotation @ center

        def pixels(board_xy, height, distortion=None):
            xyz = np.column_stack((board_xy[:, 0], -board_xy[:, 1], np.full(len(board_xy), height)))
            return cv2.projectPoints(xyz, rvec, translation, intrinsics.matrix, distortion)[0].reshape(-1, 2)

        board = np.float64([[-230, -60], [1132, -60], [1132, 962], [-230, 962]])
        anchors = pixels(board, 0)
        raw_anchors = pixels(board, 0, intrinsics.distortion)
        with tempfile.TemporaryDirectory() as directory:
            calibration = os.path.join(directory, "board.json")
            profile = os.path.join(directory, "intrinsics.json")
            with open(profile, "w") as handle:
                json.dump({
                    "image_size": intrinsics.image_size,
                    "camera_matrix": intrinsics.matrix.tolist(),
                    "dist_coeffs": intrinsics.distortion.tolist(),
                }, handle)
            with open(calibration, "w") as handle:
                json.dump({
                    "matrix": np.eye(3).tolist(), "board_size": 800, "frame_shape": [540, 960],
                    "corner_pixels": raw_anchors.tolist(),
                }, handle)
            with patch.dict(os.environ, {"MORRIS_CAMERA_INTRINSICS": profile}):
                camera = CameraService(calib_path=calibration)
                self.assertFalse(camera.calibrated)
                self.assertFalse(camera.control_calibrated)
                frame = synthetic_board(width=960, height=540)
                corrected = camera._prepare_frame(frame)
                self.assertEqual(corrected.shape, frame.shape)
                self.assertFalse(np.array_equal(corrected, frame))
                maps = camera._undistort_maps
                camera._prepare_frame(frame)
                self.assertIs(camera._undistort_maps, maps)
                camera._frame_shape = frame.shape[:2]
                camera._finish_calibration(anchors)
                reloaded = CameraService(calib_path=calibration)
                np.testing.assert_allclose(reloaded._projection.camera, center, atol=0.1)
            self.assertTrue(camera.control_calibrated)
            np.testing.assert_allclose(camera._projection.camera, center, atol=0.1)
            for x in (0.0, 450.0, 900.0):
                tag = np.float64([[x - 20, 430], [x + 20, 430], [x + 20, 470], [x - 20, 470]])
                image = pixels(tag, 60)
                pose = camera._robot_poses([np.float32([image])], np.array([[1]]))[1]
                self.assertEqual(pose["pose_source"], "3d")
                self.assertAlmostEqual(pose["mm_x"], x, places=1)
                self.assertAlmostEqual(pose["mm_y"], 450, places=1)
                self.assertAlmostEqual(pose["heading_rad"], -math.pi / 2, places=3)
                self.assertEqual(pose["tag_z_mm"], 60)
            camera._update_tracked_state({1: pose}, {}, time.monotonic())
            fresh = camera.get_fresh_robot_pose(1)
            self.assertAlmostEqual(fresh["x_mm"], 900, places=1)
            self.assertEqual(camera.status()["pose_mode"], "3d")
            camera.start_calibration()
            self.assertFalse(camera.control_calibrated)

    def setUp(self) -> None:
        self.tmp = tempfile.mkdtemp()
        self.calib = os.path.join(self.tmp, "calib.json")
        self.frame = synthetic_board()
        self.service = CameraService(source=lambda: self.frame.copy(), calib_path=self.calib, detect_every=1, stream_fps=30)

    def tearDown(self) -> None:
        self.service.stop()

    def _wait(self, predicate, timeout: float = 5.0) -> None:
        end = time.monotonic() + timeout
        while time.monotonic() < end and not predicate():
            time.sleep(0.05)
        self.assertTrue(predicate())

    def test_calibration_converges_and_persists(self) -> None:
        self.service.start_calibration()
        self.service.start()
        self._wait(lambda: self.service.calibrated)
        self.assertTrue(os.path.exists(self.calib))
        with open(self.calib) as handle:
            self.assertEqual(len(json.load(handle)["matrix"]), 3)
        reloaded = CameraService(source=lambda: self.frame, calib_path=self.calib)
        self.assertTrue(reloaded.calibrated)

    def test_missing_marker_keeps_uncalibrated(self) -> None:
        self.frame[:120, :200] = 255  # che marker góc trên-trái
        self.service.start_calibration()
        self.service.start()
        self._wait(lambda: self.service.online and len(self.service.markers_seen) > 0)
        time.sleep(0.5)
        self.assertFalse(self.service.calibrated)
        self.assertIn(CORNER_IDS[0], self.service.status()["missing_markers"])

    def test_http_endpoints(self) -> None:
        self.service.start()
        server = serve(self.service, "127.0.0.1", 0)
        import threading

        threading.Thread(target=server.serve_forever, daemon=True).start()
        port = server.server_address[1]
        try:
            self._wait(lambda: self.service.online)
            status = json.load(urllib.request.urlopen("http://127.0.0.1:%d/status" % port, timeout=3))
            self.assertTrue(status["online"])
            jpeg = urllib.request.urlopen("http://127.0.0.1:%d/snapshot.jpg" % port, timeout=3).read()
            self.assertTrue(jpeg.startswith(b"\xff\xd8"))
            stream = urllib.request.urlopen("http://127.0.0.1:%d/video" % port, timeout=3)
            self.assertIn("multipart/x-mixed-replace", stream.headers["Content-Type"])
            self.assertIn(b"--frame", stream.read(200))
            stream.close()
        finally:
            server.shutdown()

    def test_parse_device_arg_accepts_int_and_http_url(self) -> None:
        from .camera_service import parse_device_arg

        self.assertEqual(parse_device_arg("0"), 0)
        self.assertEqual(parse_device_arg(2), 2)
        self.assertEqual(parse_device_arg("http://192.168.150.1:8085/video"), "http://192.168.150.1:8085/video")
        self.assertEqual(parse_device_arg("/dev/video0"), "/dev/video0")
        self.assertIsNone(parse_device_arg(None))

    def test_parallax_height_compensation_and_arena_dimensions(self) -> None:
        from .camera_service import (
            ARENA_LENGTH_MM,
            ARENA_WIDTH_MM,
            BOARD_GRID_STEP_MM,
            ROBOT_TAG_HEIGHT_MM,
            board_mm_to_tag90_mm,
            board_mm_to_warped_px,
            compensate_robot_height,
            warped_px_to_raw_board_mm,
        )

        # Kiểm tra kích thước thực tế đã cấu hình: 1362x1022mm, bước lưới 450mm, độ cao mã QR 60mm (6cm)
        self.assertEqual(ARENA_LENGTH_MM, 1362.0)
        self.assertEqual(ARENA_WIDTH_MM, 1022.0)
        self.assertEqual(BOARD_GRID_STEP_MM, 450.0)
        self.assertEqual(ROBOT_TAG_HEIGHT_MM, 60.0)

        # Kiểm tra tọa độ A1(0,0) -> (230, -60)mm từ G90; bay_1(-140, 0) -> (90, -60)mm từ G90
        self.assertEqual(board_mm_to_tag90_mm(0.0, 0.0), (230.0, -60.0))
        self.assertEqual(board_mm_to_tag90_mm(-140.0, 0.0), (90.0, -60.0))

        # Kiểm tra quy đổi 2 chiều pixel <-> mm trên bản đồ cắt phẳng
        px_a1, py_a1 = board_mm_to_warped_px(0.0, 0.0)
        rx_a1, ry_a1 = warped_px_to_raw_board_mm(px_a1, py_a1)
        self.assertAlmostEqual(rx_a1, 0.0, places=3)
        self.assertAlmostEqual(ry_a1, 0.0, places=3)

        # Kiểm tra bù trừ sai số thị sai chiều cao xe (H_cam=1050mm, h_robot=60mm, tâm nadir tại B2=(450,450)):
        # Khi xe thật đứng ở nút góc A1 (0, 0), tia nhìn qua thẻ cao 60mm sẽ chiếu xuống mặt sàn tại điểm bị đẩy ra ngoài:
        scale = 1.0 - (60.0 / 1050.0)
        x_apparent = 450.0 + (0.0 - 450.0) / scale
        y_apparent = 450.0 + (0.0 - 450.0) / scale
        x_true, y_true = compensate_robot_height(
            x_apparent,
            y_apparent,
            camera_height_mm=1050.0,
            robot_tag_height_mm=60.0,
            nadir_x_mm=450.0,
            nadir_y_mm=450.0,
        )
        self.assertAlmostEqual(x_true, 0.0, places=3)
        self.assertAlmostEqual(y_true, 0.0, places=3)


if __name__ == "__main__":
    unittest.main()
