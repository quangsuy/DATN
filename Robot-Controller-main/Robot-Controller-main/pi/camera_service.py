"""Camera service cho Raspberry Pi 3: stream MJPEG + hiệu chỉnh bàn cờ bằng ArUco.

Chạy độc lập:  python -m pi.camera_service --port 8080
Endpoint:
    /video          MJPEG trực tiếp (có overlay marker + trạng thái hiệu chỉnh)  <- web dashboard dùng
    /warped         MJPEG góc nhìn từ trên xuống (bird's-eye) sau khi nắn phẳng
    /snapshot.jpg   1 ảnh JPEG
    /status         JSON {online, fps, calibrated, markers_seen, device, ...}
    /calibrate      Bắt đầu hiệu chỉnh lại (GET/POST)

Cải tiến so với script thử nghiệm:
  * Thread capture riêng, luôn giữ frame mới nhất (không trễ hàng đợi V4L2).
  * Ép MJPG (YUYV 1080p chỉ 5 fps) + độ phân giải thấp cho Pi 3.
  * Tự dò thiết bị video có khả năng capture (bỏ qua node metadata /dev/video1, codec/ISP).
  * ArUco chạy mỗi N frame; hiệu chỉnh lấy trung vị nhiều mẫu -> ma trận homography
    ổn định, lưu JSON, nạp lại khi khởi động; che mất marker vẫn nắn phẳng được.
  * Một lần encode JPEG dùng chung cho mọi client.
  * Không có cửa sổ imshow -> chạy headless qua SSH.
"""

import argparse
import json
import logging
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np

from .calibrate_camera import (
    DEFAULT_INTRINSICS_PATH,
    build_estimated_pinhole_intrinsics,
    load_camera_intrinsics,
)

log = logging.getLogger(__name__)

CORNER_IDS: Tuple[int, ...] = (90, 91, 92, 93)  # TL, TR, BR, BL
CORNER_PAD = 40          # Chừa lề 40px quanh 4 tâm mã góc 90..93 để thấy trọn cả 4 thẻ góc ArUco
CALIB_SAMPLES = 8        # Số mẫu trung vị cho mỗi góc (gom độc lập từng góc chống chập chờn)
ROBOT_IDS = range(1, 7)  # marker gan tren 6 xe
ARROW_SCALE = 3.0        # keo dai mui ten = 3 lan tu tam toi canh tren
HOLD_TTL_S = 1.5         # Giữ dấu vị trí xe 1.5 giây nếu 1-2 frame bị lóa/mờ tạm thời
EMA_ALPHA = 0.60         # Hệ số làm mượt tọa độ & góc quay

# ─── Thông số hình học thực tế của sa bàn (đơn vị: mm) ────────────────────────
# Chiều dài (từ tâm mã 90 -> 91): 1362 mm
# Chiều rộng (từ tâm mã 91 -> 92): 1022 mm
# Kích thước bàn cờ (A1->C1, A1->A3): 90x90 cm (900x900 mm), bước lưới A1->B1 = 450 mm
# Độ rộng đường line đen: 3 cm (30 mm)
# Trong hệ quy chiếu gốc tại mã góc 90 (trục +X sang phải 90->91, trục -Y đi xuống 90->93):
#   - Nút A1 tại (230, -50) mm
#   - Tâm hình vuông đặt xe ban đầu (bay_1) tại (90, -58) mm (cách A1 140 mm về bên trái)
ARENA_LENGTH_MM = 1362.0        # Khoảng cách tâm mã 90 -> 91 (mm) (W_real_mm)
ARENA_WIDTH_MM = 1022.0         # Khoảng cách tâm mã 91 -> 92 (mm) (H_real_mm)
BOARD_GRID_STEP_MM = 450.0      # Tâm A1 đến B1 = 450 mm (bàn cờ 900x900 mm)
BOARD_SPAN_MM = 900.0           # Tâm A1 đến C1 = A1 đến A3 = 900 mm (90 cm)
LINE_WIDTH_MM = 30.0            # Độ rộng đường line = 3 cm (30 mm)
A1_FROM_TAG90_X_MM = 230.0      # Hoành độ A1 so với mã góc 90 (mm)
A1_FROM_TAG90_Y_MM = -50.0      # Tung độ A1 so với mã góc 90 (mm, dấu âm là đi xuống từ cạnh 90-91)
BAY1_FROM_TAG90_X_MM = 90.0     # Hoành độ tâm ô đặt xe ban đầu (bay_1) so với mã 90 (mm)
BAY1_FROM_TAG90_Y_MM = -58.0    # Tung độ tâm ô đặt xe ban đầu (bay_1) so với mã 90 (mm)
BAY_OFFSET_FROM_BOARD_X_MM = A1_FROM_TAG90_X_MM - BAY1_FROM_TAG90_X_MM  # 230 - 90 = 140 mm

# ─── Kích thước khung ảnh warp chữ nhật đúng tỷ lệ vật lý (đẳng hướng px/mm) ──
# Chiều cao vùng trong = 800 - 2*40 = 720 px ứng với H_real = 1022 mm (~0.7045 px/mm).
# Chiều rộng vùng trong = round(720 * 1362 / 1022) = 960 px -> WARP_WIDTH = 1040 px, WARP_HEIGHT = 800 px.
# Khi đó mọi ô vuông 450 x 450 mm trên bàn cờ hiển thị thành hình vuông chuẩn 317 x 317 px không bị dãn dọc!
WARP_HEIGHT = 800
WARP_INNER_H = WARP_HEIGHT - 2 * CORNER_PAD
WARP_INNER_W = int(round(WARP_INNER_H * ARENA_LENGTH_MM / ARENA_WIDTH_MM))
WARP_WIDTH = WARP_INNER_W + 2 * CORNER_PAD
BOARD_SIZE = WARP_HEIGHT        # Giữ hằng số tương thích ngược cho chiều cao cơ sở

# ─── Thông số chiếu 3D (Ray-Plane Intersection) ở độ cao treo camera 1400 mm ──
# Độ cao từ mặt sàn (Z = 0) đến mã ArUco trên nóc xe = 60 mm (6 cm)
ROBOT_TAG_HEIGHT_MM = float(os.environ.get("MORRIS_ROBOT_TAG_HEIGHT_MM", "60.0"))
ROBOT_MARKER_HEIGHT_MM = ROBOT_TAG_HEIGHT_MM
# Độ cao treo camera thực tế cố định ở 1400.0 mm (140 cm)
CAM_HEIGHT_MM = float(os.environ.get("MORRIS_CAMERA_HEIGHT_MM", "1400.0"))
CAMERA_HEIGHT_MM = CAM_HEIGHT_MM
# Tọa độ hình chiếu thẳng đứng của ống kính xuống mặt bàn cờ (mặc định tại tâm B2 = (450, 450) mm trong hệ gốc A1)
CAMERA_NADIR_X_MM = float(os.environ.get("MORRIS_CAMERA_NADIR_X_MM", "450.0"))
CAMERA_NADIR_Y_MM = float(os.environ.get("MORRIS_CAMERA_NADIR_Y_MM", "450.0"))

# Tọa độ thực 3D (X_i, Y_i, 0.0) của 4 mốc góc G90..G93 trên mặt bạt Z = 0
# trong hệ tọa độ bàn cờ chuẩn (gốc A1 = (0, 0), +X sang phải A1->C1, +Y xuống dưới A1->A3,
# hệ tam diện thuận => +Z hướng xuyên xuống mặt sàn, nóc xe ở mặt phẳng Z = -ROBOT_MARKER_HEIGHT_MM,
# tâm quang học camera ở trên cao Z_cam ≈ -1400.0 mm):
CORNER_3D_FLOOR_MM: Dict[int, Tuple[float, float, float]] = {
    90: (-A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM, 0.0),                                   # (-230.0, -50.0, 0.0)
    91: (-A1_FROM_TAG90_X_MM + ARENA_LENGTH_MM, A1_FROM_TAG90_Y_MM, 0.0),                 # (1132.0, -50.0, 0.0)
    92: (-A1_FROM_TAG90_X_MM + ARENA_LENGTH_MM, A1_FROM_TAG90_Y_MM + ARENA_WIDTH_MM, 0.0),# (1132.0, 972.0, 0.0)
    93: (-A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM + ARENA_WIDTH_MM, 0.0),                  # (-230.0, 972.0, 0.0)
}

NODE_CAPTURE_RADIUS_MM = 95.0   # Bán kính Euclidean (mm) nhận diện xe tại nút trên lưới 450 mm
DEFAULT_CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_calibration.json")

BOARD_NODE_NAMES: Tuple[str, ...] = ("A1", "B1", "C1", "A2", "B2", "C2", "A3", "B3", "C3")
# Hệ tọa độ điều khiển bàn cờ (gốc A1 = (0, 0) mm, +X sang phải, +Y xuống dưới):
BOARD_NODES_MM: Dict[int, Tuple[float, float]] = {
    0: (0.0, 0.0),                                      # A1: (230, -50) từ G90
    1: (BOARD_GRID_STEP_MM, 0.0),                       # B1: (680, -50) từ G90
    2: (BOARD_SPAN_MM, 0.0),                            # C1: (1130, -50) từ G90
    3: (0.0, BOARD_GRID_STEP_MM),                       # A2: (230, -500) từ G90
    4: (BOARD_GRID_STEP_MM, BOARD_GRID_STEP_MM),        # B2: (680, -500) từ G90
    5: (BOARD_SPAN_MM, BOARD_GRID_STEP_MM),             # C2: (1130, -500) từ G90
    6: (0.0, BOARD_SPAN_MM),                            # A3: (230, -950) từ G90
    7: (BOARD_GRID_STEP_MM, BOARD_SPAN_MM),             # B3: (680, -950) từ G90
    8: (BOARD_SPAN_MM, BOARD_SPAN_MM),                  # C3: (1130, -950) từ G90
}
BAY_NODES_MM: Dict[str, Tuple[float, float]] = {
    "bay_1": (-BAY_OFFSET_FROM_BOARD_X_MM, 8.0),                         # (90, -58) từ G90
    "bay_2": (-BAY_OFFSET_FROM_BOARD_X_MM, BOARD_GRID_STEP_MM),          # (90, -500) từ G90
    "bay_3": (-BAY_OFFSET_FROM_BOARD_X_MM, BOARD_SPAN_MM),               # (90, -950) từ G90
    "bay_4": (BOARD_SPAN_MM + BAY_OFFSET_FROM_BOARD_X_MM, 8.0),          # (1270, -58) từ G90
    "bay_5": (BOARD_SPAN_MM + BAY_OFFSET_FROM_BOARD_X_MM, BOARD_GRID_STEP_MM),
    "bay_6": (BOARD_SPAN_MM + BAY_OFFSET_FROM_BOARD_X_MM, BOARD_SPAN_MM),
}

FrameSource = Callable[[], Optional[np.ndarray]]


def _build_aruco_detector() -> cv2.aruco.ArucoDetector:
    """Cấu hình bộ lọc ArUco tối ưu cho bạt bóng có lóa đèn và góc nhìn nghiêng từ điện thoại."""
    params = cv2.aruco.DetectorParameters()
    # 1. Quét dải cửa sổ ngưỡng thích nghi rộng để chống bóng lóa trên mặt bạt
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 35
    params.adaptiveThreshWinSizeStep = 4
    params.adaptiveThreshConstant = 7
    # 2. Chấp nhận thẻ ở góc xa (như Goc 91) hoặc sát mép ảnh và bị méo phối cảnh
    params.minMarkerPerimeterRate = 0.012
    params.maxMarkerPerimeterRate = 4.0
    params.polygonalApproxAccuracyRate = 0.055
    params.minCornerDistanceRate = 0.02
    params.minDistanceToBorder = 1
    # 3. Tăng khả năng sửa lỗi bit & làm mịn tọa độ góc sub-pixel
    params.errorCorrectionRate = 0.80
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 30
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    return cv2.aruco.ArucoDetector(dictionary, params)


def compensate_robot_height(
    x_raw_mm: float,
    y_raw_mm: float,
    camera_height_mm: float = CAMERA_HEIGHT_MM,
    robot_tag_height_mm: float = ROBOT_TAG_HEIGHT_MM,
    nadir_x_mm: float = CAMERA_NADIR_X_MM,
    nadir_y_mm: float = CAMERA_NADIR_Y_MM,
) -> Tuple[float, float]:
    """Kéo tọa độ thẻ trên nóc xe (cao 6cm = 60mm) về đúng hình chiếu tâm xe trên mặt sàn Z = 0.

    Công thức tam giác đồng dạng 3D -> 2D:
        scale = 1.0 - (ROBOT_TAG_HEIGHT_MM / CAMERA_HEIGHT_MM)
        x_true = CAMERA_NADIR_X_MM + (x_raw_mm - CAMERA_NADIR_X_MM) * scale
        y_true = CAMERA_NADIR_Y_MM + (y_raw_mm - CAMERA_NADIR_Y_MM) * scale
    """
    if camera_height_mm <= robot_tag_height_mm or robot_tag_height_mm <= 0.0:
        return float(x_raw_mm), float(y_raw_mm)
    scale = 1.0 - (float(robot_tag_height_mm) / float(camera_height_mm))
    x_true = float(nadir_x_mm) + (float(x_raw_mm) - float(nadir_x_mm)) * scale
    y_true = float(nadir_y_mm) + (float(y_raw_mm) - float(nadir_y_mm)) * scale
    return x_true, y_true


def estimate_camera_nadir_from_b2_sample(
    x_b2_raw_mm: float,
    y_b2_raw_mm: float,
    camera_height_mm: float = CAMERA_HEIGHT_MM,
    robot_tag_height_mm: float = ROBOT_TAG_HEIGHT_MM,
    b2_true_x_mm: float = 450.0,
    b2_true_y_mm: float = 450.0,
) -> Tuple[float, float]:
    """Tính nhanh tọa độ chân đường vuông góc (CAMERA_NADIR_X_MM, CAMERA_NADIR_Y_MM)
    khi đặt xe (cao 60mm) tại đúng tâm B2 và đọc tọa độ thô (x_b2_raw_mm, y_b2_raw_mm).
    """
    if robot_tag_height_mm <= 0.0 or camera_height_mm <= robot_tag_height_mm:
        return b2_true_x_mm, b2_true_y_mm
    ratio = (camera_height_mm - robot_tag_height_mm) / robot_tag_height_mm
    dx_raw = x_b2_raw_mm - b2_true_x_mm
    dy_raw = y_b2_raw_mm - b2_true_y_mm
    return b2_true_x_mm - dx_raw * ratio, b2_true_y_mm - dy_raw * ratio


def board_mm_to_tag90_mm(mm_x: float, mm_y: float) -> Tuple[float, float]:
    """Chuyển tọa độ từ hệ bàn cờ (gốc A1 = (0,0), +Y xuống dưới) sang hệ gốc mã góc 90
    (gốc G90 = (0,0), A1 = (230, -50) mm, bay_1 = (90, -58) mm).
    """
    tag90_x = A1_FROM_TAG90_X_MM + float(mm_x)
    tag90_y = A1_FROM_TAG90_Y_MM - float(mm_y)
    return round(tag90_x, 1), round(tag90_y, 1)


def board_mm_to_warped_px(
    mm_x: float,
    mm_y: float,
    warp_width: int = WARP_WIDTH,
    corner_pad: int = CORNER_PAD,
    warp_height: int = WARP_HEIGHT,
) -> Tuple[float, float]:
    """Ánh xạ tọa độ mặt sàn (mm_x, mm_y) trong hệ gốc A1(0,0) sang tọa độ pixel trên ảnh cắt phẳng chữ nhật."""
    span_x_px = float(warp_width - 2 * corner_pad)
    span_y_px = float(warp_height - 2 * corner_pad)
    x_from_90 = A1_FROM_TAG90_X_MM + float(mm_x)
    y_down_from_90 = float(mm_y) - A1_FROM_TAG90_Y_MM  # A1_FROM_TAG90_Y_MM = -50 -> +50mm xuống từ cạnh 90-91
    bx = float(corner_pad) + (x_from_90 / ARENA_LENGTH_MM) * span_x_px
    by = float(corner_pad) + (y_down_from_90 / ARENA_WIDTH_MM) * span_y_px
    return bx, by


def warped_px_to_raw_board_mm(
    board_x: float,
    board_y: float,
    warp_width: int = WARP_WIDTH,
    corner_pad: int = CORNER_PAD,
    warp_height: int = WARP_HEIGHT,
) -> Tuple[float, float]:
    """Quy đổi tọa độ pixel trên bản đồ cắt phẳng chữ nhật (WARP_WIDTH x WARP_HEIGHT)
    sang tọa độ milimét thô (x_raw_mm, y_raw_mm) trên mặt phẳng Z = 0 (chưa bù chiều cao xe):
      - G90 -> G91 = 1362 mm
      - G91 -> G92 = 1022 mm
      - A1 cách G90 (230, -50) mm -> gốc A1 = (0, 0) mm
    """
    span_x_px = float(warp_width - 2 * corner_pad)
    span_y_px = float(warp_height - 2 * corner_pad)
    frac_x = (float(board_x) - float(corner_pad)) / span_x_px
    frac_y = (float(board_y) - float(corner_pad)) / span_y_px
    x_from_90 = frac_x * ARENA_LENGTH_MM
    y_down_from_90 = frac_y * ARENA_WIDTH_MM
    x_raw_mm = x_from_90 - A1_FROM_TAG90_X_MM
    y_raw_mm = y_down_from_90 + A1_FROM_TAG90_Y_MM  # vì A1_FROM_TAG90_Y_MM = -50.0
    return x_raw_mm, y_raw_mm


def classify_mm_zone(mm_x: float, mm_y: float) -> Tuple[str, float, float, Optional[int], Optional[str]]:
    """Khớp tọa độ thực (mm_x, mm_y) vào 9 nút bàn cờ (A1..C3, bước lưới 450mm) hoặc 6 bãi đỗ (bay_1..bay_6)."""
    # 1. Tìm nút bàn cờ gần nhất (0..8) theo khoảng cách Euclidean trên lưới 450 mm
    best_node_idx: Optional[int] = None
    best_node_dist = math.inf
    for idx, (nx, ny) in BOARD_NODES_MM.items():
        dist = math.hypot(mm_x - nx, mm_y - ny)
        if dist < best_node_dist:
            best_node_dist = dist
            best_node_idx = idx

    if best_node_idx is not None and best_node_dist <= NODE_CAPTURE_RADIUS_MM:
        node_label = BOARD_NODE_NAMES[best_node_idx]
        return node_label, round(mm_x, 1), round(mm_y, 1), best_node_idx, node_label

    # 2. Kiểm tra 6 ô bãi đỗ (bay_1..bay_6) theo khoảng cách Euclidean hoặc dải biên ngoài bàn cờ
    best_bay_name: Optional[str] = None
    best_bay_dist = math.inf
    for bay_key, (bx, by) in BAY_NODES_MM.items():
        dist = math.hypot(mm_x - bx, mm_y - by)
        if dist < best_bay_dist:
            best_bay_dist = dist
            best_bay_name = bay_key

    if best_bay_name is not None and (
        best_bay_dist <= NODE_CAPTURE_RADIUS_MM * 1.25
        or mm_x < -65.0
        or mm_x > BOARD_SPAN_MM + 65.0
    ):
        bay_num = best_bay_name.split("_")[1]
        return f"BAY-{bay_num}", round(mm_x, 1), round(mm_y, 1), None, best_bay_name

    # Đang di chuyển trên vạch giữa các nút (ngoài bán kính NODE_CAPTURE_RADIUS_MM)
    return "MOVING", round(mm_x, 1), round(mm_y, 1), None, None


def _classify_board_zone(
    board_x: float,
    board_y: float,
    apply_parallax_compensation: bool = True,
    warp_width: int = WARP_WIDTH,
    warp_height: int = WARP_HEIGHT,
) -> Tuple[str, float, float, Optional[int], Optional[str]]:
    """Quy đổi tọa độ trên bản đồ cắt phẳng chữ nhật sang tọa độ (mm_x, mm_y) đã bù chiều cao thẻ
    và khớp Euclidean vào 9 nút bàn cờ (A1..C3) hoặc 6 bãi đỗ (bay_1..bay_6).
    """
    raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(board_x, board_y, warp_width, CORNER_PAD, warp_height)
    if apply_parallax_compensation:
        mm_x, mm_y = compensate_robot_height(raw_mm_x, raw_mm_y)
    else:
        mm_x, mm_y = raw_mm_x, raw_mm_y
    return classify_mm_zone(mm_x, mm_y)


def parse_device_arg(value: Optional[object]) -> Optional[Union[int, str]]:
    """Chuyển đổi tham số --device / --camera-device thành số nguyên hoặc đường dẫn/URL."""
    if value is None:
        return None
    if isinstance(value, int):
        return value
    text = str(value).strip()
    if not text:
        return None
    return int(text) if text.isdigit() else text


def find_capture_device(
    candidates: Optional[Sequence[Union[int, str]]] = None,
) -> Optional[Tuple[cv2.VideoCapture, str]]:
    """Mở thiết bị V4L2 (/dev/videoN) hoặc luồng IP Webcam (http/https/rtsp) đầu tiên trả về frame."""
    items: Sequence[Union[int, str]] = candidates if candidates is not None else tuple(range(0, 8))
    for item in items:
        if isinstance(item, str) and not item.isdigit():
            path = item.strip()
            is_url = path.startswith(("http://", "https://", "rtsp://"))
            if is_url or os.name == "nt":
                cap = cv2.VideoCapture(path)
            else:
                cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        else:
            index = int(item)
            path = "/dev/video%d" % index
            cap = cv2.VideoCapture(path, cv2.CAP_V4L2) if os.name != "nt" else cv2.VideoCapture(index)
        if cap.isOpened():
            ok, frame = cap.read()
            if ok and frame is not None:
                return cap, path
        cap.release()
    return None


class CameraService:
    def __init__(
        self,
        source: Optional[FrameSource] = None,
        width: int = 960,
        height: int = 540,
        fps: int = 30,
        jpeg_quality: int = 75,
        stream_fps: int = 15,
        detect_every: int = 2,
        calib_path: str = DEFAULT_CALIB_PATH,
        intrinsics_path: str = DEFAULT_INTRINSICS_PATH,
        device_index: Optional[Union[int, str]] = None,
        allow_three_corner_fallback: bool = False,
    ) -> None:
        self.width, self.height, self.fps = width, height, fps
        self.warp_width = WARP_WIDTH
        self.warp_height = WARP_HEIGHT
        self.jpeg_quality = jpeg_quality
        self.stream_interval = 1.0 / max(1, stream_fps)
        self.detect_every = max(1, detect_every)
        self.calib_path = calib_path
        self.intrinsics_path = intrinsics_path
        self.device_index = device_index
        self.allow_three_corner_fallback = allow_three_corner_fallback
        self._source = source
        self._cap: Optional[cv2.VideoCapture] = None
        self.device = "custom-source" if source else None

        self._detector = _build_aruco_detector()
        self._clahe = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(8, 8))
        self._dst = np.float32([
            [CORNER_PAD, CORNER_PAD],
            [self.warp_width - CORNER_PAD, CORNER_PAD],
            [self.warp_width - CORNER_PAD, self.warp_height - CORNER_PAD],
            [CORNER_PAD, self.warp_height - CORNER_PAD],
        ])

        self._lock = threading.Condition()
        self._frame_jpeg: Optional[bytes] = None
        self._warped_jpeg: Optional[bytes] = None
        self._frame_seq = 0
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.online = False
        self.measured_fps = 0.0
        self.markers_seen: List[int] = []
        self.robots: Dict[int, Dict[str, object]] = {}
        self.corners_info: Dict[int, Dict[str, float]] = {}
        self._tracked_robots: Dict[int, Dict[str, object]] = {}
        self._tracked_corners: Dict[int, Dict[str, float]] = {}
        self._matrix: Optional[np.ndarray] = None
        self._calib_corner_px: Optional[np.ndarray] = None
        self._frame_size: Tuple[int, int] = (self.width, self.height)
        self._camera_matrix: Optional[np.ndarray] = None
        self._dist_coeffs: Optional[np.ndarray] = None
        self.intrinsics_loaded: bool = False
        self._rvec: Optional[np.ndarray] = None
        self._tvec: Optional[np.ndarray] = None
        self._R: Optional[np.ndarray] = None
        self._cam_center_3d: Optional[np.ndarray] = None
        self._samples: List[np.ndarray] = []
        self._corner_samples: Dict[int, List[np.ndarray]] = {cid: [] for cid in CORNER_IDS}
        self._calib_attempts = 0
        self._using_three_corner_est = False
        self._calibrating = False
        self._refresh_intrinsics(self.width, self.height)
        self.load_calibration()

    # ---- nội tham số ống kính & chiếu 3D (Ray-Plane Intersection) -----------
    def _refresh_intrinsics(self, frame_w: int, frame_h: int) -> None:
        self._frame_size = (int(frame_w), int(frame_h))
        loaded = load_camera_intrinsics(self.intrinsics_path, frame_w, frame_h)
        if loaded is not None:
            self._camera_matrix, self._dist_coeffs, _ = loaded
            self.intrinsics_loaded = True
        else:
            self._camera_matrix, self._dist_coeffs = build_estimated_pinhole_intrinsics(frame_w, frame_h)
            self.intrinsics_loaded = False
        if self._calib_corner_px is not None:
            self._solve_camera_extrinsics(self._calib_corner_px)

    def _solve_camera_extrinsics(self, corner_px_4x2: np.ndarray) -> bool:
        """Giải ngoại tham số 3D (R, t) của camera so với mặt sàn bàn cờ Z = 0 từ 4 mốc góc G90..G93.

        Quy ước hệ tọa độ bàn cờ phải (Right-handed):
          - Gốc A1 = (0, 0, 0), +X sang phải (A1->C1), +Y xuống dưới (A1->A3) => +Z xuyên xuống mặt sàn.
          - Camera treo phía trên sàn ở độ cao ~1400 mm có tâm quang học C_z < 0 (C_z ≈ -1400.0 mm).
          - Nóc xe gắn thẻ ArUco cao h = ROBOT_MARKER_HEIGHT_MM nằm trên mặt phẳng Z = -ROBOT_MARKER_HEIGHT_MM.
        """
        if self._camera_matrix is None or self._dist_coeffs is None:
            self._refresh_intrinsics(*self._frame_size)
        assert self._camera_matrix is not None and self._dist_coeffs is not None

        obj_pts = np.array([CORNER_3D_FLOOR_MM[cid] for cid in CORNER_IDS], dtype=np.float64)
        img_pts = np.asarray(corner_px_4x2, dtype=np.float64).reshape(4, 1, 2)

        best_R: Optional[np.ndarray] = None
        best_t: Optional[np.ndarray] = None
        best_C: Optional[np.ndarray] = None
        best_score = math.inf

        # 1. Ưu tiên SOLVEPNP_IPPE (chuyên biệt cho 4 điểm đồng phẳng) và loại nghiệm phản chiếu gương dưới sàn (C_z > 0)
        if hasattr(cv2, "solvePnPGeneric") and hasattr(cv2, "SOLVEPNP_IPPE"):
            try:
                ok_num, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                    obj_pts,
                    img_pts,
                    self._camera_matrix,
                    self._dist_coeffs,
                    flags=cv2.SOLVEPNP_IPPE,
                )
                if ok_num and rvecs:
                    for rv, tv in zip(rvecs, tvecs):
                        R_cand, _ = cv2.Rodrigues(rv)
                        tv_col = np.asarray(tv, dtype=np.float64).reshape(3, 1)
                        C_cand = (-R_cand.T @ tv_col).ravel()
                        # Camera thật luôn nằm phía trên mặt sàn (C_z < -150 mm) và nhìn xuống (t_z > 0)
                        if C_cand[2] < -150.0 and float(tv_col[2, 0]) > 100.0:
                            height_diff = abs(abs(float(C_cand[2])) - CAM_HEIGHT_MM)
                            if height_diff < best_score:
                                best_score = height_diff
                                best_R = R_cand
                                best_t = tv_col
                                best_C = C_cand
                                self._rvec = np.asarray(rv, dtype=np.float64).reshape(3, 1)
            except cv2.error:
                pass

        # 2. Dự phòng SOLVEPNP_ITERATIVE với khởi tạo ngoại tham số tại độ cao CAM_HEIGHT_MM = 1400 mm trên tâm B2(450, 450)
        if best_R is None:
            rvec_init = np.zeros((3, 1), dtype=np.float64)
            tvec_init = np.array([[-450.0], [-450.0], [CAM_HEIGHT_MM]], dtype=np.float64)
            try:
                ok, rv, tv = cv2.solvePnP(
                    obj_pts,
                    img_pts,
                    self._camera_matrix,
                    self._dist_coeffs,
                    rvec=rvec_init,
                    tvec=tvec_init,
                    useExtrinsicGuess=True,
                    flags=cv2.SOLVEPNP_ITERATIVE,
                )
                if ok:
                    R_cand, _ = cv2.Rodrigues(rv)
                    tv_col = np.asarray(tv, dtype=np.float64).reshape(3, 1)
                    C_cand = (-R_cand.T @ tv_col).ravel()
                    if C_cand[2] < -100.0:
                        best_R, best_t, best_C = R_cand, tv_col, C_cand
                        self._rvec = np.asarray(rv, dtype=np.float64).reshape(3, 1)
            except cv2.error:
                pass

        if best_R is None or best_t is None or best_C is None:
            self._R = None
            self._tvec = None
            self._cam_center_3d = None
            return False

        # Tinh chỉnh phi tuyến Levenberg-Marquardt (SOLVEPNP_ITERATIVE) từ nghiệm IPPE ban đầu
        # để triệt tiêu sai số chiếu lại (reprojection error -> ~0.00 px) trên 4 mốc góc thực!
        if self._rvec is not None:
            try:
                ok_ref, rv_ref, tv_ref = cv2.solvePnP(
                    obj_pts,
                    img_pts,
                    self._camera_matrix,
                    self._dist_coeffs,
                    rvec=self._rvec.copy(),
                    tvec=best_t.copy(),
                    useExtrinsicGuess=True,
                    flags=cv2.SOLVEPNP_ITERATIVE,
                )
                if ok_ref:
                    R_ref, _ = cv2.Rodrigues(rv_ref)
                    tv_ref_col = np.asarray(tv_ref, dtype=np.float64).reshape(3, 1)
                    C_ref = (-R_ref.T @ tv_ref_col).ravel()
                    if C_ref[2] < -150.0:
                        best_R, best_t, best_C = R_ref, tv_ref_col, C_ref
                        self._rvec = np.asarray(rv_ref, dtype=np.float64).reshape(3, 1)
            except cv2.error:
                pass

        # Nếu chưa nạp file hiệu chuẩn 8 ảnh (chỉ dùng tiêu cự ước lượng), tự tinh chỉnh đồng tỷ lệ tiêu cự f
        # sao cho độ cao quang tâm |C_z| khớp với độ cao treo thực tế CAM_HEIGHT_MM = 1400.0 mm!
        if not self.intrinsics_loaded and abs(float(best_C[2])) > 200.0:
            measured_h = abs(float(best_C[2]))
            if abs(measured_h - CAM_HEIGHT_MM) / CAM_HEIGHT_MM > 0.04:
                f_scale = CAM_HEIGHT_MM / measured_h
                if 0.35 <= f_scale <= 2.8:
                    K_adj = self._camera_matrix.copy()
                    K_adj[0, 0] *= f_scale
                    K_adj[1, 1] *= f_scale
                    self._camera_matrix = K_adj
                    try:
                        rvec_guess = self._rvec.copy() if self._rvec is not None else np.zeros((3, 1), dtype=np.float64)
                        tvec_guess = best_t.copy()
                        tvec_guess[2, 0] *= f_scale
                        ok2, rv2, tv2 = cv2.solvePnP(
                            obj_pts,
                            img_pts,
                            self._camera_matrix,
                            self._dist_coeffs,
                            rvec=rvec_guess,
                            tvec=tvec_guess,
                            useExtrinsicGuess=True,
                            flags=cv2.SOLVEPNP_ITERATIVE,
                        )
                        if ok2:
                            R2, _ = cv2.Rodrigues(rv2)
                            tv2_col = np.asarray(tv2, dtype=np.float64).reshape(3, 1)
                            C2 = (-R2.T @ tv2_col).ravel()
                            if C2[2] < -150.0:
                                best_R, best_t, best_C = R2, tv2_col, C2
                                self._rvec = np.asarray(rv2, dtype=np.float64).reshape(3, 1)
                    except cv2.error:
                        pass

        self._R = best_R
        self._tvec = best_t
        self._cam_center_3d = best_C
        return True

    def project_pixel_to_plane_3d(
        self,
        px: float,
        py: float,
        marker_height_mm: float = ROBOT_MARKER_HEIGHT_MM,
    ) -> Optional[Tuple[float, float]]:
        """Khử méo điểm ảnh (px, py) bằng (K, dist_coeffs) và tìm giao điểm tia nhìn 3D
        từ tâm quang học C_cam với mặt phẳng ngang nóc xe Z = -marker_height_mm.
        """
        if (
            self._R is None
            or self._cam_center_3d is None
            or self._camera_matrix is None
            or self._dist_coeffs is None
        ):
            return None
        pt = np.array([[[float(px), float(py)]]], dtype=np.float64)
        undist = cv2.undistortPoints(pt, self._camera_matrix, self._dist_coeffs)
        x_n, y_n = float(undist[0, 0, 0]), float(undist[0, 0, 1])
        ray_cam = np.array([x_n, y_n, 1.0], dtype=np.float64)
        d_world = self._R.T @ ray_cam
        if abs(float(d_world[2])) < 1e-6:
            return None
        plane_z = -float(marker_height_mm)
        lam = (plane_z - float(self._cam_center_3d[2])) / float(d_world[2])
        if lam <= 0.0:
            return None
        p_world = self._cam_center_3d + lam * d_world
        return float(p_world[0]), float(p_world[1])

    # ---- hiệu chỉnh -------------------------------------------------
    @property
    def calibrated(self) -> bool:
        return self._matrix is not None

    @property
    def calibrating(self) -> bool:
        return self._calibrating

    def load_calibration(self) -> bool:
        try:
            with open(self.calib_path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            saved_w = int(data.get("warp_width", data.get("board_size", 0)))
            saved_h = int(data.get("warp_height", data.get("board_size", 0)))
            corner_px = data.get("corner_points_px")
            if isinstance(corner_px, list) and len(corner_px) == 4:
                pts = np.array(corner_px, dtype=np.float32)
                if pts.shape == (4, 2):
                    self._calib_corner_px = pts
                    self._matrix = cv2.getPerspectiveTransform(pts, self._dst)
                    self._solve_camera_extrinsics(pts)
                    return True
            matrix = np.array(data["matrix"], dtype=np.float64)
            if matrix.shape == (3, 3):
                if saved_w == self.warp_width and saved_h == self.warp_height:
                    self._matrix = matrix
                elif saved_w > 0 and saved_h > 0:
                    # Nâng cấp tự động từ file calib vuông 800x800 cũ sang khung chữ nhật 1040x800 mới!
                    old_dst = np.float32([
                        [CORNER_PAD, CORNER_PAD],
                        [saved_w - CORNER_PAD, CORNER_PAD],
                        [saved_w - CORNER_PAD, saved_h - CORNER_PAD],
                        [CORNER_PAD, saved_h - CORNER_PAD],
                    ])
                    inv_m = np.linalg.inv(matrix)
                    recovered_pts = cv2.perspectiveTransform(old_dst.reshape(1, 4, 2), inv_m)[0].astype(np.float32)
                    self._calib_corner_px = recovered_pts
                    self._matrix = cv2.getPerspectiveTransform(recovered_pts, self._dst)
                    self._solve_camera_extrinsics(recovered_pts)
                    return True
                else:
                    return False
                # Khôi phục 4 điểm ảnh góc từ nghịch đảo H để kích hoạt chiếu 3D solvePnP
                inv_m = np.linalg.inv(self._matrix)
                recovered_pts = cv2.perspectiveTransform(self._dst.reshape(1, 4, 2), inv_m)[0].astype(np.float32)
                self._calib_corner_px = recovered_pts
                self._solve_camera_extrinsics(recovered_pts)
                return True
        except (OSError, ValueError, KeyError, np.linalg.LinAlgError):
            pass
        return False

    def start_calibration(self) -> None:
        """Xóa ma trận cũ và thu thập mẫu cho 4 marker góc (90..93)."""
        with self._lock:
            self._samples = []
            self._corner_samples = {cid: [] for cid in CORNER_IDS}
            self._calib_attempts = 0
            self._using_three_corner_est = False
            self._matrix = None
            self._calib_corner_px = None
            self._R = None
            self._tvec = None
            self._cam_center_3d = None
            self._calibrating = True
        log.info("Bắt đầu hiệu chỉnh camera (gom mẫu độc lập cho 4 góc 90..93)")

    def _finish_calibration(self, custom_points: Optional[np.ndarray] = None, is_estimated: bool = False) -> None:
        if custom_points is not None:
            points = custom_points.astype(np.float32)
        elif self._samples:
            points = np.median(np.stack(self._samples), axis=0).astype(np.float32)
        else:
            pts_list = [np.median(np.stack(self._corner_samples[cid]), axis=0) for cid in CORNER_IDS]
            points = np.float32(pts_list)
        self._calib_corner_px = points
        self._matrix = cv2.getPerspectiveTransform(points, self._dst)
        self._solve_camera_extrinsics(points)
        self._using_three_corner_est = is_estimated
        if not is_estimated:
            self._calibrating = False
            self._samples = []
            self._corner_samples = {cid: [] for cid in CORNER_IDS}
        try:
            with open(self.calib_path, "w", encoding="utf-8") as handle:
                json.dump(
                    {
                        "board_size": BOARD_SIZE,
                        "warp_width": self.warp_width,
                        "warp_height": self.warp_height,
                        "corner_pad": CORNER_PAD,
                        "corner_ids": list(CORNER_IDS),
                        "corner_points_px": points.tolist(),
                        "estimated_fourth_corner": is_estimated,
                        "matrix": self._matrix.tolist(),
                    },
                    handle,
                )
        except OSError as error:
            log.warning("Không lưu được hiệu chỉnh: %s", error)
        log.info(
            "Hiệu chỉnh xong (estimated=%s, warp=%dx%d, 3D_pose=%s)",
            is_estimated,
            self.warp_width,
            self.warp_height,
            self._cam_center_3d.round(1).tolist() if self._cam_center_3d is not None else None,
        )

    @staticmethod
    def _estimate_missing_corner(known: Dict[int, np.ndarray]) -> Optional[np.ndarray]:
        """Nếu camera bị khuất hoặc cắt sát mép 1 trong 4 góc (ví dụ thiếu góc 91),
        ước lượng góc thứ 4 theo hình học phối cảnh từ 3 góc còn lại để vẫn cắt phẳng được map."""
        if len(known) != 3:
            return None
        # Thứ tự: 90 (TL), 91 (TR), 92 (BR), 93 (BL)
        p90 = known.get(90)
        p91 = known.get(91)
        p92 = known.get(92)
        p93 = known.get(93)
        # Hệ số thu hẹp phối cảnh cạnh trên so với cạnh dưới (~0.92 khi camera nhìn nghiêng)
        shrink = 0.92
        if p91 is None and p90 is not None and p92 is not None and p93 is not None:
            p91 = p90 + (p92 - p93) * shrink
        elif p90 is None and p91 is not None and p92 is not None and p93 is not None:
            p90 = p91 - (p92 - p93) * shrink
        elif p92 is None and p90 is not None and p91 is not None and p93 is not None:
            p92 = p93 + (p91 - p90) / shrink
        elif p93 is None and p90 is not None and p91 is not None and p92 is not None:
            p93 = p92 - (p91 - p90) / shrink
        if p90 is None or p91 is None or p92 is None or p93 is None:
            return None
        return np.float32([p90, p91, p92, p93])

    @staticmethod
    def _heading_deg(dx: float, dy: float) -> float:
        """Goc theo chieu kim dong ho, 0 deg = huong len tren (truc y am cua anh)."""
        return float(np.degrees(np.arctan2(dx, -dy)) % 360.0)

    @staticmethod
    def wrap_angle_rad(angle: float) -> float:
        """Chuan hoa goc ve khoang [-pi, pi] khop voi code_xe/drive.cpp."""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return float(angle)

    @staticmethod
    def _board_heading_rad(dx: float, dy: float) -> float:
        """Goc huong trong he toa do ban co (x sang phai, y xuong duoi): 0 rad = +x, pi rad = -x (khop code_xe/config.h)."""
        return CameraService.wrap_angle_rad(float(math.atan2(dy, dx)))

    @staticmethod
    def _smooth_angle(old_deg: float, new_deg: float, alpha: float = EMA_ALPHA) -> float:
        old_rad = np.radians(old_deg)
        new_rad = np.radians(new_deg)
        sin_v = alpha * np.sin(new_rad) + (1.0 - alpha) * np.sin(old_rad)
        cos_v = alpha * np.cos(new_rad) + (1.0 - alpha) * np.cos(old_rad)
        return float(np.degrees(np.arctan2(sin_v, cos_v)) % 360.0)

    def _robot_poses(self, corners: list, ids: Optional[np.ndarray], already_warped: bool = False) -> Dict[int, Dict[str, object]]:
        """Vi tri + huong + thong tin QR day du cua tung xe (uu tien phep chieu tia 3D o do cao 1400mm)."""
        poses: Dict[int, Dict[str, object]] = {}
        if ids is None:
            return poses
        matrix = self._matrix
        inv_matrix: Optional[np.ndarray] = None
        if already_warped and matrix is not None and self._R is not None:
            try:
                inv_matrix = np.linalg.inv(matrix)
            except np.linalg.LinAlgError:
                inv_matrix = None

        for quad, marker_id in zip(corners, ids.flatten()):
            marker_id = int(marker_id)
            if marker_id not in ROBOT_IDS:
                continue
            pts = quad[0]
            center = pts.mean(axis=0)
            top = (pts[0] + pts[1]) / 2.0
            dx_img = float(top[0] - center[0])
            dy_img = float(top[1] - center[1])
            img_heading = self._heading_deg(dx_img, dy_img)
            pose: Dict[str, object] = {
                "id": marker_id,
                "team": 1 if marker_id <= 3 else 2,
                "px": float(center[0]),
                "py": float(center[1]),
                "image_heading_deg": float(img_heading),
                "stale": False,
            }
            if already_warped:
                raw_bx, raw_by = float(center[0]), float(center[1])
                raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(raw_bx, raw_by, self.warp_width, CORNER_PAD, self.warp_height)
                p3d_c = None
                p3d_t = None
                if inv_matrix is not None:
                    orig_pts = cv2.perspectiveTransform(np.float32([[center, top]]), inv_matrix)[0]
                    p3d_c = self.project_pixel_to_plane_3d(float(orig_pts[0][0]), float(orig_pts[0][1]), ROBOT_MARKER_HEIGHT_MM)
                    p3d_t = self.project_pixel_to_plane_3d(float(orig_pts[1][0]), float(orig_pts[1][1]), ROBOT_MARKER_HEIGHT_MM)
                if p3d_c is not None and p3d_t is not None:
                    dx_3d = float(p3d_t[0] - p3d_c[0])
                    dy_3d = float(p3d_t[1] - p3d_c[1])
                    b_heading = self._heading_deg(dx_3d, dy_3d)
                    b_heading_rad = self._board_heading_rad(dx_3d, dy_3d)
                    zone, mm_x, mm_y, node_idx, node_name = classify_mm_zone(p3d_c[0], p3d_c[1])
                    pose["projection_mode"] = "3d_ray_plane"
                else:
                    b_heading = float(img_heading)
                    b_heading_rad = self._board_heading_rad(dx_img, dy_img)
                    zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(
                        raw_bx, raw_by, True, self.warp_width, self.warp_height
                    )
                    pose["projection_mode"] = "2d_parallax"
                true_bx, true_by = board_mm_to_warped_px(mm_x, mm_y, self.warp_width, CORNER_PAD, self.warp_height)
                tag90_x, tag90_y = board_mm_to_tag90_mm(mm_x, mm_y)
                pose["raw_board_x"] = raw_bx
                pose["raw_board_y"] = raw_by
                pose["raw_mm_x"] = round(raw_mm_x, 1)
                pose["raw_mm_y"] = round(raw_mm_y, 1)
                pose["board_x"] = true_bx
                pose["board_y"] = true_by
                pose["heading_deg"] = b_heading
                pose["heading_rad"] = round(b_heading_rad, 4)
                pose["heading_mrad"] = int(round(b_heading_rad * 1000.0))
                pose["zone"] = zone
                pose["mm_x"] = mm_x
                pose["mm_y"] = mm_y
                pose["tag90_x_mm"] = tag90_x
                pose["tag90_y_mm"] = tag90_y
                pose["node_index"] = node_idx
                pose["node_name"] = node_name
            elif matrix is not None:
                warped = cv2.perspectiveTransform(np.float32([[center, top]]), matrix)[0]
                raw_bx = float(warped[0][0])
                raw_by = float(warped[0][1])
                raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(raw_bx, raw_by, self.warp_width, CORNER_PAD, self.warp_height)

                # Phép chiếu tia 3D (Ray-Plane Intersection) lên mặt phẳng nóc xe Z = -ROBOT_MARKER_HEIGHT_MM
                p3d_c = self.project_pixel_to_plane_3d(float(center[0]), float(center[1]), ROBOT_MARKER_HEIGHT_MM)
                p3d_t = self.project_pixel_to_plane_3d(float(top[0]), float(top[1]), ROBOT_MARKER_HEIGHT_MM)
                if p3d_c is not None and p3d_t is not None:
                    dx_3d = float(p3d_t[0] - p3d_c[0])
                    dy_3d = float(p3d_t[1] - p3d_c[1])
                    b_heading = self._heading_deg(dx_3d, dy_3d)
                    b_heading_rad = self._board_heading_rad(dx_3d, dy_3d)
                    zone, mm_x, mm_y, node_idx, node_name = classify_mm_zone(p3d_c[0], p3d_c[1])
                    pose["projection_mode"] = "3d_ray_plane"
                else:
                    wdx = float(warped[1][0] - warped[0][0])
                    wdy = float(warped[1][1] - warped[0][1])
                    b_heading = self._heading_deg(wdx, wdy)
                    b_heading_rad = self._board_heading_rad(wdx, wdy)
                    zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(
                        raw_bx, raw_by, True, self.warp_width, self.warp_height
                    )
                    pose["projection_mode"] = "2d_parallax"
                true_bx, true_by = board_mm_to_warped_px(mm_x, mm_y, self.warp_width, CORNER_PAD, self.warp_height)
                tag90_x, tag90_y = board_mm_to_tag90_mm(mm_x, mm_y)
                pose["raw_board_x"] = raw_bx
                pose["raw_board_y"] = raw_by
                pose["raw_mm_x"] = round(raw_mm_x, 1)
                pose["raw_mm_y"] = round(raw_mm_y, 1)
                pose["board_x"] = true_bx
                pose["board_y"] = true_by
                pose["heading_deg"] = b_heading
                pose["heading_rad"] = round(b_heading_rad, 4)
                pose["heading_mrad"] = int(round(b_heading_rad * 1000.0))
                pose["zone"] = zone
                pose["mm_x"] = mm_x
                pose["mm_y"] = mm_y
                pose["tag90_x_mm"] = tag90_x
                pose["tag90_y_mm"] = tag90_y
                pose["node_index"] = node_idx
                pose["node_name"] = node_name
            poses[marker_id] = pose
        return poses

    def _detect_markers_multi_pass(self, gray: np.ndarray) -> Tuple[list, Optional[np.ndarray]]:
        """Quét ArUco 2 lớp (ảnh xám gốc + ảnh tăng tương phản cục bộ CLAHE chống lóa đèn)."""
        corners, ids, _ = self._detector.detectMarkers(gray)
        seen_set = set(int(i) for i in ids.flatten()) if ids is not None else set()
        # Nếu chưa thấy đủ 4 góc và 6 xe, quét thêm trên ảnh CLAHE khử bóng lóa để gom nốt các mã bị mờ
        if len(seen_set) < 10:
            enhanced = self._clahe.apply(gray)
            c2, ids2, _ = self._detector.detectMarkers(enhanced)
            if ids2 is not None:
                corners_list = list(corners) if corners is not None else []
                ids_list = [int(i) for i in ids.flatten()] if ids is not None else []
                for quad, mid in zip(c2, ids2.flatten()):
                    mid_int = int(mid)
                    if mid_int not in seen_set:
                        seen_set.add(mid_int)
                        corners_list.append(quad)
                        ids_list.append(mid_int)
                if ids_list:
                    corners = corners_list
                    ids = np.array([[i] for i in ids_list], dtype=np.int32)
        return corners, ids

    def _update_tracked_state(self, raw_poses: Dict[int, Dict[str, object]], raw_corners: Dict[int, Dict[str, float]]) -> None:
        """Bộ lọc giữ dấu Anti-Flicker (TTL 1.5s) và làm mượt EMA cho 6 xe & 4 góc."""
        now = time.monotonic()
        use_hold = self._thread is not None and self._thread.is_alive()

        for cid, cinfo in raw_corners.items():
            self._tracked_corners[cid] = {**cinfo, "last_seen": now}
        if use_hold:
            expired_c = [cid for cid, info in self._tracked_corners.items() if now - info.get("last_seen", 0.0) > HOLD_TTL_S * 2]
            for cid in expired_c:
                del self._tracked_corners[cid]
            self.corners_info = {cid: dict(info) for cid, info in self._tracked_corners.items()}
        else:
            self.corners_info = dict(raw_corners)

        for rid, pose in raw_poses.items():
            prev = self._tracked_robots.get(rid)
            if prev is not None and use_hold:
                pose["px"] = EMA_ALPHA * float(pose["px"]) + (1.0 - EMA_ALPHA) * float(prev["px"])
                pose["py"] = EMA_ALPHA * float(pose["py"]) + (1.0 - EMA_ALPHA) * float(prev["py"])
                pose["image_heading_deg"] = self._smooth_angle(float(prev["image_heading_deg"]), float(pose["image_heading_deg"]))
                if "board_x" in pose and "board_x" in prev:
                    raw_bx = EMA_ALPHA * float(pose.get("raw_board_x", pose["board_x"])) + (1.0 - EMA_ALPHA) * float(prev.get("raw_board_x", prev["board_x"]))
                    raw_by = EMA_ALPHA * float(pose.get("raw_board_y", pose["board_y"])) + (1.0 - EMA_ALPHA) * float(prev.get("raw_board_y", prev["board_y"]))
                    bh = self._smooth_angle(float(prev["heading_deg"]), float(pose["heading_deg"]))
                    # Convert clock heading (0=up/-y, 90=right/+x) to board atan2(dy,dx) rad: rad = (bh - 90) deg
                    bh_rad = self.wrap_angle_rad(math.atan2(math.sin(math.radians(bh - 90.0)), math.cos(math.radians(bh - 90.0))))
                    raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(raw_bx, raw_by, self.warp_width, CORNER_PAD, self.warp_height)
                    if "mm_x" in pose and "mm_x" in prev:
                        sm_mm_x = EMA_ALPHA * float(pose["mm_x"]) + (1.0 - EMA_ALPHA) * float(prev["mm_x"])
                        sm_mm_y = EMA_ALPHA * float(pose["mm_y"]) + (1.0 - EMA_ALPHA) * float(prev["mm_y"])
                        zone, mm_x, mm_y, node_idx, node_name = classify_mm_zone(sm_mm_x, sm_mm_y)
                    else:
                        zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(
                            raw_bx, raw_by, True, self.warp_width, self.warp_height
                        )
                    true_bx, true_by = board_mm_to_warped_px(mm_x, mm_y, self.warp_width, CORNER_PAD, self.warp_height)
                    tag90_x, tag90_y = board_mm_to_tag90_mm(mm_x, mm_y)
                    pose["raw_board_x"] = raw_bx
                    pose["raw_board_y"] = raw_by
                    pose["raw_mm_x"] = round(raw_mm_x, 1)
                    pose["raw_mm_y"] = round(raw_mm_y, 1)
                    pose["board_x"] = true_bx
                    pose["board_y"] = true_by
                    pose["heading_deg"] = bh
                    pose["heading_rad"] = round(bh_rad, 4)
                    pose["heading_mrad"] = int(round(bh_rad * 1000.0))
                    pose["zone"] = zone
                    pose["mm_x"] = mm_x
                    pose["mm_y"] = mm_y
                    pose["tag90_x_mm"] = tag90_x
                    pose["tag90_y_mm"] = tag90_y
                    pose["node_index"] = node_idx
                    pose["node_name"] = node_name
            self._tracked_robots[rid] = {**pose, "last_seen": now, "stale": False, "age_ms": 0}

        if use_hold:
            active_robots: Dict[int, Dict[str, object]] = {}
            for rid, info in list(self._tracked_robots.items()):
                age = now - float(info.get("last_seen", 0.0))
                if age <= HOLD_TTL_S:
                    entry = dict(info)
                    entry["stale"] = rid not in raw_poses
                    entry["age_ms"] = int(age * 1000)
                    active_robots[rid] = entry
                else:
                    del self._tracked_robots[rid]
            self.robots = active_robots
        else:
            self.robots = {rid: {**p, "last_seen": now, "stale": False, "age_ms": 0} for rid, p in raw_poses.items()}

    def _detect(self, frame: np.ndarray) -> Tuple[list, Optional[np.ndarray]]:
        fh, fw = frame.shape[:2]
        if (fw, fh) != self._frame_size:
            self._refresh_intrinsics(fw, fh)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids = self._detect_markers_multi_pass(gray)

        raw_seen = set(int(i) for i in ids.flatten()) if ids is not None else set()
        raw_poses = self._robot_poses(corners, ids, already_warped=False)
        raw_corners: Dict[int, Dict[str, float]] = {}

        if ids is not None:
            flat = ids.flatten().tolist()
            for cid in CORNER_IDS:
                if cid in flat:
                    pt = np.mean(corners[flat.index(cid)][0], axis=0).astype(np.float32)
                    raw_corners[cid] = {"id": float(cid), "px": float(pt[0]), "py": float(pt[1])}
                    if self._calibrating or self._using_three_corner_est:
                        bucket = self._corner_samples.setdefault(cid, [])
                        if len(bucket) < CALIB_SAMPLES:
                            bucket.append(pt)

        # Kiểm tra hoàn tất hiệu chuẩn khi gom đủ mẫu cho cả 4 góc (không bắt buộc cùng 1 frame)
        if self._calibrating or self._using_three_corner_est:
            self._calib_attempts += 1
            if ids is not None:
                flat = ids.flatten().tolist()
                if all(cid in flat for cid in CORNER_IDS):
                    pts = [np.mean(corners[flat.index(cid)][0], axis=0) for cid in CORNER_IDS]
                    self._samples.append(np.float32(pts))
            if len(self._samples) >= CALIB_SAMPLES:
                self._finish_calibration(is_estimated=False)
            elif all(len(self._corner_samples.get(cid, [])) >= CALIB_SAMPLES for cid in CORNER_IDS):
                self._finish_calibration(is_estimated=False)
            elif (
                self.allow_three_corner_fallback
                and self._matrix is None
                and self._calib_attempts >= 20
                and sum(1 for cid in CORNER_IDS if len(self._corner_samples.get(cid, [])) >= 3) == 3
            ):
                known = {
                    cid: np.median(np.stack(pts), axis=0)
                    for cid, pts in self._corner_samples.items()
                    if len(pts) >= 3
                }
                est_points = self._estimate_missing_corner(known)
                if est_points is not None:
                    self._finish_calibration(custom_points=est_points, is_estimated=True)

        # Nếu đã có ma trận cắt phẳng H, quét bổ sung lần 2 trực tiếp trên ảnh đã cắt phẳng
        # để bắt dính các xe ở xa bị nghiêng phối cảnh mà Pass 1 bỏ sót.
        if self._matrix is not None and len(raw_poses) < 6:
            warped_gray = cv2.warpPerspective(gray, self._matrix, (self.warp_width, self.warp_height))
            w_corners, w_ids, _ = self._detector.detectMarkers(warped_gray)
            if w_ids is not None:
                warped_poses = self._robot_poses(w_corners, w_ids, already_warped=True)
                for rid, wpose in warped_poses.items():
                    if rid not in raw_poses:
                        raw_poses[rid] = wpose
                        raw_seen.add(rid)

        self._update_tracked_state(raw_poses, raw_corners)
        combined_seen = sorted(raw_seen | set(self.robots.keys()) | set(self.corners_info.keys()))
        self.markers_seen = combined_seen
        return corners, ids

    # ---- vòng capture -----------------------------------------------
    def _open(self) -> bool:
        if self._source is not None:
            return True
        if self.device_index is not None:
            found = find_capture_device([self.device_index])
        else:
            found = find_capture_device()
        if not found:
            return False
        cap, self.device = found
        is_url = isinstance(self.device, str) and self.device.startswith(("http://", "https://", "rtsp://"))
        if not is_url:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._cap = cap
        log.info("Camera mở tại %s", self.device)
        return True

    def _read(self) -> Optional[np.ndarray]:
        if self._source is not None:
            return self._source()
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        h, w = frame.shape[:2]
        # Giữ nguyên tỷ lệ khung hình (aspect ratio) để thẻ ArUco vuông không bị bẹp thành hình chữ nhật
        if w > self.width:
            scale = self.width / float(w)
            new_h = max(240, int(round(h * scale)))
            frame = cv2.resize(frame, (self.width, new_h), interpolation=cv2.INTER_AREA)
        return frame

    def _draw_warped_overlay(self, flat: np.ndarray) -> np.ndarray:
        """Vẽ đầy đủ thông tin QR (ID, Góc hướng vector, Tọa độ mm, Vị trí Ô/Bãi) lên bản đồ đã cắt phẳng."""
        canvas = flat.copy()
        h, w = canvas.shape[:2]

        # 1. Vẽ 4 mốc góc bàn cờ (90..93) gọn ở mép ngoài để không đè lên chữ của 6 xe
        corner_coords = [
            (90, CORNER_PAD, CORNER_PAD, (10, CORNER_PAD - 24)),
            (91, w - CORNER_PAD, CORNER_PAD, (w - CORNER_PAD - 10, CORNER_PAD - 24)),
            (92, w - CORNER_PAD, h - CORNER_PAD, (w - CORNER_PAD - 10, h - CORNER_PAD + 34)),
            (93, CORNER_PAD, h - CORNER_PAD, (10, h - CORNER_PAD + 34)),
        ]
        for cid, cx, cy, (tx, ty) in corner_coords:
            seen_now = cid in self.corners_info
            c_color = (0, 230, 118) if seen_now else (0, 200, 255)
            cv2.circle(canvas, (cx, cy), 7, c_color, 2)
            cv2.line(canvas, (cx - 11, cy), (cx + 11, cy), c_color, 1)
            cv2.line(canvas, (cx, cy - 11), (cx, cy + 11), c_color, 1)
            cv2.putText(canvas, f"G{cid}", (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.48, c_color, 2)

        # Khung viền vùng sa bàn 1362x1022mm giữa 4 mã góc 90..93
        cv2.rectangle(
            canvas,
            (CORNER_PAD, CORNER_PAD),
            (w - CORNER_PAD, h - CORNER_PAD),
            (0, 180, 120),
            1,
        )

        # 1b. Vẽ lưới bàn cờ 900x900mm (tâm A1..C3 cách nhau 450mm, A1 tại (230,-50)mm từ G90)
        # và 6 ô đặt xe ban đầu (bay_1 tại (90,-58)mm từ G90...)
        node_px_map: Dict[int, Tuple[int, int]] = {}
        for idx, (nx, ny) in BOARD_NODES_MM.items():
            px_f, py_f = board_mm_to_warped_px(nx, ny, w, CORNER_PAD, h)
            node_px_map[idx] = (int(round(px_f)), int(round(py_f)))

        board_edges = (
            (0, 1), (1, 2), (3, 4), (4, 5), (6, 7), (7, 8),
            (0, 3), (3, 6), (1, 4), (4, 7), (2, 5), (5, 8),
            (0, 4), (4, 8), (2, 4), (4, 6),
        )
        for u, v in board_edges:
            cv2.line(canvas, node_px_map[u], node_px_map[v], (90, 200, 120), 1, cv2.LINE_AA)

        for idx, (npx, npy) in node_px_map.items():
            cv2.circle(canvas, (npx, npy), 10, (0, 220, 140), 1)
            cv2.putText(
                canvas,
                BOARD_NODE_NAMES[idx],
                (npx - 10, npy - 13),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.40,
                (160, 255, 190),
                1,
            )

        for bay_key, (bmx, bmy) in BAY_NODES_MM.items():
            bpx_f, bpy_f = board_mm_to_warped_px(bmx, bmy, w, CORNER_PAD, h)
            bpx, bpy = int(round(bpx_f)), int(round(bpy_f))
            cv2.rectangle(canvas, (bpx - 14, bpy - 14), (bpx + 14, bpy + 14), (180, 180, 100), 1)

        # 2. Vẽ từng xe AGV (ID 1..6) cùng vector mũi tên hướng và bảng thông số QR không chồng lấn
        placed_boxes: List[Tuple[int, int, int, int]] = []
        for rid in sorted(self.robots.keys()):
            pose = self.robots[rid]
            if "board_x" not in pose or "board_y" not in pose:
                continue
            bx = int(round(float(pose["board_x"])))
            by = int(round(float(pose["board_y"])))
            heading = float(pose.get("heading_deg", pose.get("image_heading_deg", 0.0)))
            zone = str(pose.get("zone", "--"))
            mm_x = int(round(float(pose.get("mm_x", 0.0))))
            mm_y = int(round(float(pose.get("mm_y", 0.0))))
            is_stale = bool(pose.get("stale", False))

            # Màu theo đội: Đội 1 (Xe 1-3) Cyan, Đội 2 (Xe 4-6) Cam
            team_color = (255, 215, 0) if rid <= 3 else (0, 155, 255)
            box_half = 24
            cv2.rectangle(
                canvas,
                (bx - box_half, by - box_half),
                (bx + box_half, by + box_half),
                team_color if not is_stale else (160, 160, 160),
                2,
            )
            cv2.circle(canvas, (bx, by), 4, (0, 255, 0), -1)

            # Vector mũi tên chỉ hướng đầu xe (0 deg = hướng lên trên)
            rad = np.radians(heading)
            arrow_len = 52
            tip_x = int(round(bx + np.sin(rad) * arrow_len))
            tip_y = int(round(by - np.cos(rad) * arrow_len))
            cv2.arrowedLine(canvas, (bx, by), (tip_x, tip_y), (0, 0, 255), 3, tipLength=0.28)

            # Nhãn thông tin QR 2 dòng: Dòng 1 (#ID [Vị trí] Góc), Dòng 2 (Tọa độ bàn cờ & tọa độ G90 đã bù cao 6cm)
            t90_x = int(round(float(pose.get("tag90_x_mm", A1_FROM_TAG90_X_MM + mm_x))))
            t90_y = int(round(float(pose.get("tag90_y_mm", A1_FROM_TAG90_Y_MM - mm_y))))
            line1 = f"#{rid} [{zone}] {int(round(heading))}d"
            line2 = f"({mm_x},{mm_y}) | G90:({t90_x},{t90_y})"
            box_w, box_h = 186, 38
            # Đặt nhãn lệch vào trong bàn cờ để không bị cắt mất ở mép trái/phải
            lx = bx + 28 if bx < w // 2 else bx - 28 - box_w
            ly = by - 18
            lx = max(6, min(w - box_w - 6, lx))
            ly = max(38, min(h - 44 - box_h, ly))

            # Chống đè nhãn nếu 2 xe đứng gần nhau
            for ox1, oy1, ox2, oy2 in placed_boxes:
                if not (lx + box_w < ox1 or lx > ox2 or ly + box_h < oy1 or ly > oy2):
                    ly = min(h - 44 - box_h, oy2 + 4)
            placed_boxes.append((lx, ly, lx + box_w, ly + box_h))

            sub = canvas[ly : ly + box_h, lx : lx + box_w]
            if sub.shape[0] == box_h and sub.shape[1] == box_w:
                dark = np.zeros_like(sub)
                canvas[ly : ly + box_h, lx : lx + box_w] = cv2.addWeighted(sub, 0.25, dark, 0.75, 0)
            cv2.rectangle(canvas, (lx, ly), (lx + box_w, ly + box_h), team_color, 1)
            cv2.putText(canvas, line1, (lx + 6, ly + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.47, team_color, 2)
            cv2.putText(canvas, line2, (lx + 6, ly + 32), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (235, 235, 235), 1)

        # 3. Thanh Header trạng thái bản đồ trên cùng
        cv2.rectangle(canvas, (0, 0), (w, 32), (20, 25, 35), -1)
        mode_tag = "3-GOC UOC LUONG" if self._using_three_corner_est else "4-GOC LOCKED"
        proj_tag = "3D-1400mm" if self._R is not None else "2D-HOMO"
        cal_tag = "+8IMG" if self.intrinsics_loaded else ""
        hdr = f"MAP {w}x{h} ({mode_tag} | {proj_tag}{cal_tag}) | XE: {len(self.robots)}/6 | FPS: {self.measured_fps:.1f}"
        cv2.putText(canvas, hdr, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 240, 140), 2)

        # 4. Thanh Footer tổng hợp nhanh 6 xe dưới cùng
        cv2.rectangle(canvas, (0, h - 34), (w, h), (20, 25, 35), -1)
        slot_w = w // 6
        for rid in range(1, 7):
            sx = (rid - 1) * slot_w + 8
            p = self.robots.get(rid)
            if p and "heading_deg" in p:
                txt = f"#{rid}:{p.get('zone','--')} {int(round(float(p['heading_deg'])))}d"
                col = (255, 220, 50) if rid <= 3 else (50, 180, 255)
            else:
                txt = f"#{rid}: --"
                col = (110, 115, 125)
            cv2.putText(canvas, txt, (sx, h - 11), cv2.FONT_HERSHEY_SIMPLEX, 0.44, col, 1)

        return canvas

    def _render(self, frame: np.ndarray, corners: list, ids: Optional[np.ndarray]) -> Tuple[bytes, Optional[bytes]]:
        view = frame.copy()
        if ids is not None and len(ids):
            cv2.aruco.drawDetectedMarkers(view, corners, ids)
            for quad, marker_id in zip(corners, ids.flatten()):
                marker_id = int(marker_id)
                pts = quad[0]
                center = pts.mean(axis=0)
                if marker_id in ROBOT_IDS:
                    top = (pts[0] + pts[1]) / 2.0
                    tip = center + (top - center) * ARROW_SCALE
                    cv2.arrowedLine(view, (int(center[0]), int(center[1])), (int(tip[0]), int(tip[1])), (0, 0, 255), 2, tipLength=0.25)
                    pose = self.robots.get(marker_id)
                    deg = round(float(pose.get("heading_deg", pose.get("image_heading_deg", 0.0)))) if pose else 0
                    zone = f" [{pose['zone']}]" if pose and "zone" in pose else ""
                    label = f"#{marker_id}{zone} {deg}d"
                    cv2.putText(view, label, (int(center[0]) - 35, max(20, int(center[1]) - 22)), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 220, 0), 2)
                elif marker_id in CORNER_IDS:
                    cv2.circle(view, (int(center[0]), int(center[1])), 5, (0, 255, 255), -1)
                    cv2.putText(view, f"G{marker_id}", (int(center[0]) - 18, int(center[1]) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        c_prog = " ".join(f"{cid}:{len(self._corner_samples.get(cid, []))}/{CALIB_SAMPLES}" for cid in CORNER_IDS)
        if self.calibrating:
            text, color = f"DANG GOM 4 GOC [{c_prog}]", (0, 215, 255)
        elif self.calibrated:
            text, color = f"DA CAT MAP | XE: {len(self.robots)}/6", (0, 220, 0)
        else:
            text, color = f"CHUA HIEU CHUAN [{c_prog}]", (0, 0, 255)
        cv2.putText(view, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        params = [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
        ok, raw = cv2.imencode(".jpg", view, params)
        warped = None
        if self._matrix is not None:
            flat = cv2.warpPerspective(frame, self._matrix, (self.warp_width, self.warp_height))
            annotated_flat = self._draw_warped_overlay(flat)
            ok2, buf = cv2.imencode(".jpg", annotated_flat, params)
            warped = buf.tobytes() if ok2 else None
        return raw.tobytes(), warped

    def _run(self) -> None:
        count, last_publish, fps_mark, fps_count = 0, 0.0, time.monotonic(), 0
        corners, ids = [], None
        while not self._stop.is_set():
            if not self.online:
                if not self._open():
                    time.sleep(2.0)
                    continue
                self.online = True
            frame = self._read()
            if frame is None:
                log.warning("Mất frame, thử mở lại camera")
                self.online = False
                if self._cap is not None:
                    self._cap.release()
                    self._cap = None
                time.sleep(1.0)
                continue
            count += 1
            fps_count += 1
            if count % self.detect_every == 0:
                corners, ids = self._detect(frame)
            now = time.monotonic()
            if now - fps_mark >= 2.0:
                self.measured_fps = fps_count / (now - fps_mark)
                fps_mark, fps_count = now, 0
            if now - last_publish >= self.stream_interval:
                last_publish = now
                raw, warped = self._render(frame, corners, ids)
                with self._lock:
                    self._frame_jpeg, self._warped_jpeg = raw, warped
                    self._frame_seq += 1
                    self._lock.notify_all()
        if self._cap is not None:
            self._cap.release()

    # ---- API -------------------------------------------------------
    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="camera-capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3)

    def wait_frame(self, last_seq: int, warped: bool = False, timeout: float = 3.0) -> Tuple[int, Optional[bytes]]:
        with self._lock:
            self._lock.wait_for(
                lambda: self._frame_seq != last_seq and self._frame_jpeg is not None,
                timeout,
            )
            if warped and self._warped_jpeg is not None:
                return self._frame_seq, self._warped_jpeg
            return self._frame_seq, self._frame_jpeg

    def board_roi_snapshot(self) -> Dict[str, object]:
        """Trích xuất trạng thái 9 ô bàn cờ thực tế (camera_board: mảng 9 phần tử None hoặc robot_id)
        và danh sách pose thực tế của từng xe được camera nhận diện (xóa bỏ hoàn toàn dữ liệu giả/cứng).
        """
        camera_board: List[Optional[int]] = [None] * 9
        # Nếu 2 xe cùng gần 1 ô, chọn xe có khoảng cách Euclidean tới tâm ô nhỏ hơn
        best_dist_per_node: Dict[int, float] = {}
        robot_poses: Dict[str, Dict[str, object]] = {}

        for rid in sorted(self.robots.keys()):
            pose = self.robots[rid]
            mm_x = pose.get("mm_x")
            mm_y = pose.get("mm_y")
            node_idx = pose.get("node_index")
            node_name = pose.get("node_name")
            heading_deg = pose.get("heading_deg", pose.get("image_heading_deg"))
            heading_rad = pose.get("heading_rad")

            if isinstance(node_idx, int) and 0 <= node_idx < 9 and mm_x is not None and mm_y is not None:
                nx, ny = BOARD_NODES_MM[node_idx]
                dist = math.hypot(float(mm_x) - nx, float(mm_y) - ny)
                if dist <= NODE_CAPTURE_RADIUS_MM and dist < best_dist_per_node.get(node_idx, math.inf):
                    best_dist_per_node[node_idx] = dist
                    camera_board[node_idx] = int(rid)

            robot_poses[str(rid)] = {
                "robot_id": int(rid),
                "team": 1 if int(rid) <= 3 else 2,
                "x_mm": float(mm_x) if mm_x is not None else None,
                "y_mm": float(mm_y) if mm_y is not None else None,
                "raw_x_mm": float(pose["raw_mm_x"]) if pose.get("raw_mm_x") is not None else None,
                "raw_y_mm": float(pose["raw_mm_y"]) if pose.get("raw_mm_y") is not None else None,
                "tag90_x_mm": float(pose["tag90_x_mm"]) if pose.get("tag90_x_mm") is not None else None,
                "tag90_y_mm": float(pose["tag90_y_mm"]) if pose.get("tag90_y_mm") is not None else None,
                "heading_deg": round(float(heading_deg), 1) if heading_deg is not None else None,
                "heading_rad": float(heading_rad) if heading_rad is not None else None,
                "heading_mrad": int(round(float(heading_rad) * 1000.0)) if heading_rad is not None else None,
                "node_index": int(node_idx) if isinstance(node_idx, int) else None,
                "node_name": str(node_name) if node_name is not None else None,
                "zone": str(pose.get("zone", "--")),
                "stale": bool(pose.get("stale", False)),
                "age_ms": int(pose.get("age_ms", 0)),
                "last_seen": float(pose.get("last_seen", 0.0)),
            }

        return {
            "camera_board": camera_board,
            "robot_poses": robot_poses,
        }

    def get_fresh_robot_pose(self, robot_id: int, max_age_s: float = 0.5) -> Optional[Dict[str, object]]:
        """Trả về pose Camera ArUco thật mới nhất (đã bù chiều cao 60mm) của robot_id.

        Bắt buộc kiểm tra `stale == False` và `now - last_seen <= max_age_s` để tuyệt đối
        KHÔNG dùng dữ liệu lưu đệm HOLD_TTL_S khi thẻ đang mất dấu.
        """
        if not self.calibrated:
            return None
        pose = self.robots.get(int(robot_id))
        if not isinstance(pose, dict):
            return None
        if bool(pose.get("stale", False)):
            return None
        last_seen = pose.get("last_seen")
        if last_seen is not None:
            age = time.monotonic() - float(last_seen)
            if age > max_age_s:
                return None
        mm_x = pose.get("mm_x")
        mm_y = pose.get("mm_y")
        if mm_x is None or mm_y is None:
            return None
        heading_deg = pose.get("heading_deg", pose.get("image_heading_deg"))
        heading_rad = pose.get("heading_rad")
        return {
            "robot_id": int(robot_id),
            "x_mm": float(mm_x),
            "y_mm": float(mm_y),
            "heading_deg": round(float(heading_deg), 1) if heading_deg is not None else None,
            "heading_rad": float(heading_rad) if heading_rad is not None else None,
            "heading_mrad": int(round(float(heading_rad) * 1000.0)) if heading_rad is not None else None,
            "zone": str(pose.get("zone", "--")),
            "stale": False,
            "age_ms": int(pose.get("age_ms", 0)),
            "last_seen": float(last_seen) if last_seen is not None else time.monotonic(),
        }

    def status(self) -> Dict[str, object]:
        per_corner_min = min((len(self._corner_samples.get(cid, [])) for cid in CORNER_IDS), default=0)
        prog = max(len(self._samples), per_corner_min)
        roi = self.board_roi_snapshot()
        return {
            "online": self.online,
            "device": self.device,
            "fps": round(self.measured_fps, 1),
            "resolution": [self.width, self.height],
            "warp_size": [self.warp_width, self.warp_height],
            "intrinsics_loaded": self.intrinsics_loaded,
            "pose_3d_ready": self._R is not None,
            "camera_center_3d_mm": self._cam_center_3d.round(1).tolist() if self._cam_center_3d is not None else None,
            "calibrated": self.calibrated,
            "calibrating": self.calibrating,
            "estimated_fourth_corner": self._using_three_corner_est,
            "calibration_progress": prog,
            "arena_geometry_mm": {
                "length_90_91_mm": ARENA_LENGTH_MM,
                "width_91_92_mm": ARENA_WIDTH_MM,
                "grid_step_mm": BOARD_GRID_STEP_MM,
                "board_span_mm": BOARD_SPAN_MM,
                "line_width_mm": LINE_WIDTH_MM,
                "a1_from_tag90_mm": [A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM],
                "bay1_from_tag90_mm": [BAY1_FROM_TAG90_X_MM, BAY1_FROM_TAG90_Y_MM],
                "robot_tag_height_mm": ROBOT_TAG_HEIGHT_MM,
                "camera_height_mm": CAMERA_HEIGHT_MM,
                "camera_nadir_mm": [CAMERA_NADIR_X_MM, CAMERA_NADIR_Y_MM],
            },
            "corner_samples": {str(cid): len(self._corner_samples.get(cid, [])) for cid in CORNER_IDS},
            "corners": {str(k): v for k, v in self.corners_info.items()},
            "markers_seen": self.markers_seen,
            "robots": {str(k): v for k, v in self.robots.items()},
            "camera_board": roi["camera_board"],
            "robot_poses": roi["robot_poses"],
            "missing_markers": [
                c
                for c in CORNER_IDS
                if c not in self.markers_seen and len(self._corner_samples.get(c, [])) < 3
            ],
        }


def make_handler(service: CameraService):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args) -> None:  # tắt log mỗi request
            return

        def _json(self, payload: object, code: int = 200) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _mjpeg(self, warped: bool) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            seq = -1
            try:
                while True:
                    seq, jpeg = service.wait_frame(seq, warped)
                    if jpeg is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                return

        def do_GET(self) -> None:
            parts = self.path.split("?", 1)
            route = parts[0]
            query = parts[1] if len(parts) > 1 else ""
            if route in ("/video", "/stream"):
                # Mặc định khi đã hiệu chuẩn xong, trả về bản đồ đã cắt phẳng (top-down warped)
                # trừ khi client yêu cầu ?view=raw
                want_raw = "view=raw" in query
                self._mjpeg(warped=(service.calibrated and not want_raw))
            elif route == "/warped":
                self._mjpeg(True)
            elif route == "/raw":
                self._mjpeg(False)
            elif route == "/snapshot.jpg":
                _, jpeg = service.wait_frame(-1, warped=service.calibrated)
                if jpeg is None:
                    self._json({"error": "no frame"}, 503)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.end_headers()
                self.wfile.write(jpeg)
            elif route == "/status":
                self._json(service.status())
            elif route == "/calibrate":
                service.start_calibration()
                self._json({"ok": True})
            else:
                self._json({"error": "not found"}, 404)

        do_POST = do_GET

    return Handler


def serve(service: CameraService, host: str = "0.0.0.0", port: int = 8080) -> ThreadingHTTPServer:
    server = ThreadingHTTPServer((host, port), make_handler(service))
    server.daemon_threads = True
    return server


def main() -> None:
    parser = argparse.ArgumentParser(description="MJPEG camera + ArUco calibration service")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument(
        "--device",
        type=parse_device_arg,
        default=None,
        help="chỉ số /dev/videoN hoặc URL luồng IP Webcam http://... (mặc định: tự dò)",
    )
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=540)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--calibrate", action="store_true", help="hiệu chỉnh lại ngay khi khởi động")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    service = CameraService(
        width=args.width,
        height=args.height,
        fps=args.fps,
        device_index=args.device,
        allow_three_corner_fallback=True,
    )
    if args.calibrate or not service.calibrated:
        service.start_calibration()
    service.start()
    log.info("MJPEG: http://%s:%d/video", args.host, args.port)
    try:
        serve(service, args.host, args.port).serve_forever()
    except KeyboardInterrupt:
        service.stop()


if __name__ == "__main__":
    main()
