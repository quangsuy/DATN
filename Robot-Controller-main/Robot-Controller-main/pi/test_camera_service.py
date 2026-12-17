import json
import math
import os
import tempfile
import threading
import time
import unittest
import urllib.request
from unittest.mock import patch

import cv2
import numpy as np

from . import camera_config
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
    def test_4x4_printed_anchors_keep_board_coordinates(self):
        from unittest.mock import patch
        with patch.dict(os.environ, MORRIS_ARUCO_FAMILY="4X4_50"):
            camera = CameraService(calib_path="nonexistent.json")
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        for physical, logical in zip((1, 6, 40, 41, 42, 43), (1, 6, *CORNER_IDS)):
            image = np.full((100, 100), 255, np.uint8)
            image[20:80, 20:80] = cv2.aruco.generateImageMarker(dictionary, physical, 60)
            _, ids, _ = camera._decode_markers(image)
            self.assertEqual(ids.ravel().tolist(), [logical])

    def test_watched_roi_reacquires_real_marker_after_dark_patch(self):
        with tempfile.TemporaryDirectory() as directory:
            camera = CameraService(calib_path=os.path.join(directory, "calibration.json"))
            camera._matrix = np.eye(3)
            camera._allow_measured_planar = True
            camera.watch_robot_id = 1
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
            marker = cv2.aruco.generateImageMarker(dictionary, 1, 28)
            now = time.monotonic()
            for step, x in enumerate((150, 160, 170, 340)):
                frame = np.full((300, 480, 3), 255, np.uint8)
                frame[120:148, x:x+28] = 0 if step == 2 else marker[:, :, None]
                camera._detect(frame, captured_at=now + step * 0.02)
                pose = camera.get_fresh_robot_pose(1)
                if step == 2:
                    self.assertIsNone(pose)
                    self.assertEqual(camera._roi_tracks[1][1], now + 0.02)
                else:
                    self.assertIsNotNone(pose)
                    center, stamp = camera._roi_tracks[1]
                    self.assertAlmostEqual(center[0], x + 13.5, delta=1)
                    self.assertEqual(stamp, now + step * 0.02)

    def test_heading_uses_board_mm_and_control_uses_original_frame_time(self):
        with tempfile.TemporaryDirectory() as directory:
            camera = CameraService(calib_path=os.path.join(directory, "calibration.json"))
            camera._matrix = np.eye(3)
            from .camera_service import CORNER_PAD, WARP_HEIGHT, WARP_WIDTH
            px_per_mm_x = (WARP_WIDTH - 2 * CORNER_PAD) / ARENA_LENGTH_MM
            px_per_mm_y = (WARP_HEIGHT - 2 * CORNER_PAD) / ARENA_WIDTH_MM
            dx, dy = 12.0 * px_per_mm_x, 12.0 * px_per_mm_y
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
        self.frame = synthetic_board(*camera_config.CV_CAMERA_CALIBRATION_SIZE)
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

    def test_calibrated_is_not_published_before_file_is_written(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "calib.json")
            service = CameraService(calib_path=path)
            service._frame_shape = (480, 640)
            points = np.float32([[0, 0], [639, 0], [639, 479], [0, 479]])
            writing = threading.Event()
            finish_write = threading.Event()
            original_dump = json.dump

            def blocked_dump(data, handle):
                writing.set()
                if not finish_write.wait(2):
                    raise TimeoutError("test did not release calibration writer")
                original_dump(data, handle)

            worker = threading.Thread(target=service._finish_calibration, args=(points,))
            with patch("pi.camera_service.json.dump", side_effect=blocked_dump):
                worker.start()
                try:
                    self.assertTrue(writing.wait(2))
                    self.assertFalse(service.calibrated)
                finally:
                    finish_write.set()
                    worker.join(2)

            self.assertFalse(worker.is_alive())
            with open(path, encoding="utf-8") as handle:
                self.assertEqual(len(json.load(handle)["matrix"]), 3)
            self.assertTrue(service.calibrated)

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

    def test_rectangular_warp_is_isotropic_and_cam_height_is_1400mm(self) -> None:
        from .camera_service import (
            CAM_HEIGHT_MM,
            CAMERA_HEIGHT_MM,
            WARP_HEIGHT,
            WARP_WIDTH,
            board_mm_to_warped_px,
        )

        self.assertEqual(CAM_HEIGHT_MM, 1400.0)
        self.assertTrue(math.isnan(CAMERA_HEIGHT_MM) or CAMERA_HEIGHT_MM == 1400.0)
        self.assertEqual((WARP_WIDTH, WARP_HEIGHT), (1160, 920))

        # Ô vuông A1(0,0) -> B2(450,450) phải có cạnh pixel ngang bằng đúng cạnh pixel dọc (không dãn dọc)
        ax, ay = board_mm_to_warped_px(0.0, 0.0)
        bx, by = board_mm_to_warped_px(450.0, 450.0)
        dx_px = bx - ax
        dy_px = by - ay
        self.assertAlmostEqual(dx_px, dy_px, delta=0.5)

    def test_8_image_lens_calibration_and_3d_ray_plane_projection_at_1400mm(self) -> None:
        """Hiệu chuẩn 8 ảnh bàn cờ caro xung quanh sa bàn + giải solvePnP + chiếu tia 3D lên nóc xe (Z = -60mm)
        ở độ cao treo camera H_cam = 1400.0 mm khử sạch thị sai ở cột rìa C1(900, 0) và bãi đỗ BAY-1(-140, 8).
        """
        from .calibrate_camera import calibrate_from_frames
        from .camera_service import CORNER_3D_FLOOR_MM, CORNER_IDS, ROBOT_MARKER_HEIGHT_MM

        img_w, img_h = 960, 540
        K_true = np.array([[720.0, 0.0, 480.0], [0.0, 720.0, 270.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        dist_true = np.array([-0.14, 0.04, 0.0, 0.0, 0.0], dtype=np.float64)

        # Tạo 8 ảnh tổng hợp bàn cờ caro 7x5 (8x6 ô đen trắng) ở 8 tư thế nghiêng/xoay quanh bàn cờ
        cols, rows, sq = 7, 5, 25.0
        board_w_px, board_h_px = (cols + 1) * 60, (rows + 1) * 60
        chess_tex = np.full((board_h_px + 80, board_w_px + 80, 3), 255, dtype=np.uint8)
        for r in range(rows + 1):
            for c in range(cols + 1):
                if (r + c) % 2 == 0:
                    x0, y0 = 40 + c * 60, 40 + r * 60
                    chess_tex[y0 : y0 + 60, x0 : x0 + 60] = 0

        # Tọa độ 4 góc ngoài của mặt phẳng bàn cờ caro (có mép trắng ngoài) tương ứng trong không gian 3D:
        # Góc trong đầu tiên (0,0) nằm tại pixel (100, 100) của texture, góc trong cuối (cols-1, rows-1)
        # nằm tại pixel (40 + cols*60, 40 + rows*60) -> 4 góc (40,40)..(40+board_w_px, 40+board_h_px)
        # tương ứng với [-sq, -sq] .. [cols*sq, rows*sq]!
        tex_quad_px = np.float32(
            [
                [100, 100],
                [40 + cols * 60, 100],
                [40 + cols * 60, 40 + rows * 60],
                [100, 40 + rows * 60],
            ]
        )
        obj_quad_3d = np.float32(
            [
                [0.0, 0.0, 0.0],
                [(cols - 1) * sq, 0.0, 0.0],
                [(cols - 1) * sq, (rows - 1) * sq, 0.0],
                [0.0, (rows - 1) * sq, 0.0],
            ]
        )

        # Render 8 ảnh bị méo ống kính thực dist_true bằng cv2.initUndistortRectifyMap với lưới tọa độ méo:
        # Lưu ý: undistortPoints(dist_pts) nhận điểm ĐÃ MÉO và trả về điểm KHÔNG MÉO, nên để dựng ảnh ĐÃ MÉO
        # từ ảnh pinhole, tại mỗi pixel (u_d, v_d) ta cần map tới (u_p, v_p) = projectPoints(ray_p, dist=0)
        # với ray_p là nghiệm của projectPoints(ray_p, dist_true) == (u_d, v_d) — tức chính là undistortPoints!
        # Còn các pose_8 cần rải rộng khắp 4 góc và giữa khung hình 960x540 (như 8 ảnh chụp quanh bàn cờ)
        # để OpenCV tách biệt hoàn toàn tiêu cự f và hệ số méo radial k1, k2!
        poses_8 = [
            ([0.40, -0.18, 0.05], [-210.0, -110.0, 460.0]),  # Góc trên-trái
            ([-0.36, 0.24, -0.15], [55.0, -110.0, 465.0]),   # Góc trên-phải
            ([0.34, 0.28, 0.22], [45.0, 10.0, 460.0]),       # Góc dưới-phải
            ([-0.32, -0.32, -0.25], [-205.0, 10.0, 455.0]),  # Góc dưới-trái
            ([0.44, 0.05, 0.32], [-80.0, -115.0, 470.0]),    # Cạnh trên giữa
            ([-0.42, -0.08, 0.12], [-85.0, 15.0, 465.0]),    # Cạnh dưới giữa
            ([0.12, -0.44, -0.20], [-215.0, -50.0, 460.0]),  # Cạnh trái giữa
            ([-0.15, 0.42, 0.38], [50.0, -50.0, 465.0]),     # Cạnh phải giữa
        ]
        # Dựng map làm méo ảnh chuẩn: tại mỗi pixel ảnh méo (u_d, v_d), tra điểm ảnh pinhole (u_p, v_p)
        # sao cho projectPoints((u_p, v_p), dist_true) == (u_d, v_d).
        # Hàm cv2.initUndistortRectifyMap(K, dist) trả về map1, map2 mà tại (u_p, v_p) cho ra (u_d, v_d).
        # Còn để đi từ (u_d, v_d) -> (u_p, v_p), ta giải bằng projectPoints lặp 4 bước:
        grid_x, grid_y = np.meshgrid(np.arange(img_w, dtype=np.float32), np.arange(img_h, dtype=np.float32))
        target_uv = np.stack([grid_x, grid_y], axis=-1).reshape(-1, 2)
        est_up_vp = target_uv.copy()
        zero_vec = np.zeros((3, 1), dtype=np.float64)
        for _ in range(4):
            rays = np.column_stack(
                [
                    (est_up_vp[:, 0] - K_true[0, 2]) / K_true[0, 0],
                    (est_up_vp[:, 1] - K_true[1, 2]) / K_true[1, 1],
                    np.ones(len(est_up_vp), dtype=np.float32),
                ]
            ).astype(np.float64)
            proj_uv, _ = cv2.projectPoints(rays, zero_vec, zero_vec, K_true, dist_true)
            est_up_vp += target_uv - proj_uv.reshape(-1, 2).astype(np.float32)
        map_x = est_up_vp[:, 0].reshape(img_h, img_w)
        map_y = est_up_vp[:, 1].reshape(img_h, img_w)

        calib_frames = []
        for rv_list, tv_list in poses_8:
            rv = np.array(rv_list, dtype=np.float64).reshape(3, 1)
            tv = np.array(tv_list, dtype=np.float64).reshape(3, 1)
            proj_undist, _ = cv2.projectPoints(obj_quad_3d, rv, tv, K_true, np.zeros(5))
            H = cv2.getPerspectiveTransform(tex_quad_px, proj_undist.reshape(4, 2).astype(np.float32))
            pinhole_img = cv2.warpPerspective(chess_tex, H, (img_w, img_h), borderValue=(235, 235, 235))
            distorted_img = cv2.remap(pinhole_img, map_x, map_y, cv2.INTER_LINEAR, borderValue=(235, 235, 235))
            calib_frames.append(distorted_img)

        intrinsics_file = os.path.join(self.tmp, "camera_intrinsics.json")
        cal_res = calibrate_from_frames(
            calib_frames,
            pattern_size=(cols, rows),
            square_size_mm=sq,
            output_path=intrinsics_file,
        )
        self.assertEqual(cal_res["num_images_used"], 8)
        self.assertLess(float(cal_res["rms_error"]), 1.0)
        self.assertTrue(os.path.exists(intrinsics_file))

        # Đặt camera ảo ở độ cao 1400.0 mm hơi lệch tâm và nghiêng nhẹ (X_c=420, Y_c=510, Z_c=-1400 mm)
        R_cam, _ = cv2.Rodrigues(np.array([0.04, -0.03, 0.02], dtype=np.float64))
        C_cam = np.array([[420.0], [510.0], [-1400.0]], dtype=np.float64)
        t_cam = -R_cam @ C_cam
        rvec_cam, _ = cv2.Rodrigues(R_cam)

        corner_3d = np.array([CORNER_3D_FLOOR_MM[cid] for cid in CORNER_IDS], dtype=np.float64)
        corner_px, _ = cv2.projectPoints(corner_3d, rvec_cam, t_cam, K_true, dist_true)

        svc = CameraService(
            source=lambda: self.frame.copy(),
            width=img_w,
            height=img_h,
            calib_path=os.path.join(self.tmp, "calib_3d.json"),
            intrinsics_path=intrinsics_file,
        )
        self.assertTrue(svc.intrinsics_loaded)
        svc._frame_shape = (img_h, img_w)
        undistorted_anchors = cv2.undistortPoints(
            corner_px.reshape(-1, 1, 2), K_true, dist_true, P=K_true
        ).reshape(-1, 2)
        svc._finish_calibration(custom_points=undistorted_anchors.astype(np.float32), is_estimated=False)
        self.assertIsNotNone(svc._cam_center_3d)
        self.assertAlmostEqual(abs(float(svc._cam_center_3d[2])), 1400.0, delta=25.0)

        # Kiểm tra định vị 3D cho xe ở cột rìa C1(900, 0) và bãi đỗ BAY-1(-140, 8) có nóc cao 60mm (Z = -60mm)
        for true_x, true_y in [(900.0, 0.0), (-140.0, 8.0), (0.0, 900.0)]:
            roof_3d = np.array([[true_x, true_y, -ROBOT_MARKER_HEIGHT_MM]], dtype=np.float64)
            roof_px, _ = cv2.projectPoints(roof_3d, rvec_cam, t_cam, K_true, dist_true)
            undistorted_roof_px = cv2.undistortPoints(roof_px, K_true, dist_true, P=K_true)
            u, v = map(float, undistorted_roof_px[0, 0])
            est_xy = svc.project_pixel_to_plane_3d(u, v, ROBOT_MARKER_HEIGHT_MM)
            self.assertIsNotNone(est_xy)
            assert est_xy is not None
            err_mm = float(np.hypot(est_xy[0] - true_x, est_xy[1] - true_y))
            self.assertLess(err_mm, 5.0)

    def test_decode_filters_unknown_ids_with_corresponding_corners(self):
        from unittest.mock import Mock
        svc = CameraService(calib_path=os.path.join(self.tmp, "ids.json"))
        svc._detector = Mock()
        svc._detector.detectMarkers.return_value = (["noise", "robot", "anchor"], np.array([[88], [5], [90]]), [])
        corners, ids, _ = svc._decode_markers(self.frame)
        self.assertEqual(corners, ["robot", "anchor"])
        self.assertEqual(ids.flatten().tolist(), [5, 90])

    def test_raw_ids_are_separate_from_held_markers_seen(self) -> None:
        import threading

        svc = CameraService(calib_path=os.path.join(self.tmp, "raw.json"))
        stop = threading.Event()
        alive = threading.Thread(target=stop.wait, daemon=True)
        alive.start()
        try:
            svc._thread = alive  # bật bộ giữ chống chớp UI
            svc._tracked_robots[3] = {"last_seen": time.monotonic(), "detection_seq": svc._detection_seq}
            svc._frame_shape = self.frame.shape[:2]
            svc._detect(self.frame.copy())
            self.assertEqual(svc.raw_ids, list(CORNER_IDS))
            self.assertIn(3, svc.markers_seen)
            self.assertNotIn(3, svc.raw_ids)
            self.assertEqual(svc.held_ids, [3])
            status = svc.status()
            self.assertEqual(status["raw_ids"], list(CORNER_IDS))
            self.assertIn(3, status["held_ids"])
            self.assertIsNone(svc.get_fresh_robot_pose(3))
            svc._detection_seq += 3
            svc._tracked_robots[3]["last_seen"] = time.monotonic() - 0.2
            svc._update_tracked_state({}, {}, time.monotonic())
            self.assertTrue(svc.robots[3]["is_held"])
            svc._tracked_robots[3]["last_seen"] = time.monotonic() - 0.36
            svc._update_tracked_state({}, {}, time.monotonic())
            self.assertNotIn(3, svc.robots)
        finally:
            svc._thread = None
            stop.set()

    def test_control_loop_runs_a_single_detect_pass(self) -> None:
        class CountingDetector:
            def __init__(self, inner):
                self.inner = inner
                self.calls = 0

            def detectMarkers(self, image):
                self.calls += 1
                return self.inner.detectMarkers(image)

        counts = {}
        for multi in (False, True):
            svc = CameraService(calib_path=os.path.join(self.tmp, f"p{multi}.json"), multi_pass=multi)
            svc._frame_shape = self.frame.shape[:2]
            svc._detector = CountingDetector(svc._detector)
            svc._detect(self.frame.copy())
            counts[multi] = svc._detector.calls
        self.assertEqual(counts[False], 1)
        self.assertGreater(counts[True], 1)

    def test_diagnostics_ring_records_timing_and_dumps_when_pose_is_lost(self) -> None:
        svc = CameraService(calib_path=os.path.join(self.tmp, "diag.json"))
        svc._frame_shape = self.frame.shape[:2]
        svc._detect(self.frame.copy(), time.monotonic(), 33.0)
        svc._detect(self.frame.copy(), time.monotonic(), 41.5)
        ring = svc.diagnostics_snapshot()
        self.assertEqual(len(ring), 2)
        self.assertEqual(ring[-1]["capture_dt_ms"], 41.5)
        self.assertGreaterEqual(ring[-1]["detect_ms"], 0.0)
        for key in ("jpeg_ms", "raw_ids", "held_ids", "robot1"):
            self.assertIn(key, ring[-1])
        self.assertEqual(ring[-1]["raw_ids"], list(CORNER_IDS))

        svc.watch_robot(1)
        svc._last_diag_detection[1] = svc._detection_seq
        with self.assertNoLogs("pi.camera_service", level="WARNING"):
            for _ in range(3):
                svc._detect(self.frame.copy(), time.monotonic(), 38.0)
        with self.assertLogs("pi.camera_service", level="WARNING") as captured:
            svc._detect(self.frame.copy(), time.monotonic(), 38.0)
        text = "\n".join(captured.output)
        self.assertIn("CAMERA-DIAG", text)
        self.assertIn("capture_dt=", text)
        self.assertIn("raw=", text)


if __name__ == "__main__":
    unittest.main()
