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
import tempfile
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, List, Optional, Sequence, Tuple, Union

import cv2
import numpy as np

from .board_model import A1_FROM_TAG90_MM, BAY1_FROM_TAG90_MM, PHYSICAL_BAYS_MM
from .board_model import in_map_bounds
from . import camera_config
from .camera_geometry import BoardProjection, CameraIntrinsics

log = logging.getLogger(__name__)

CORNER_IDS: Tuple[int, ...] = (90, 91, 92, 93)  # TL, TR, BR, BL
BOARD_SIZE = 800
CORNER_PAD = 100
ARENA_HEIGHT_PX = 720  # Giữ tỷ lệ pixel/mm của vùng giữa bốn mốc.
WARP_HEIGHT = ARENA_HEIGHT_PX + 2 * CORNER_PAD
WARP_WIDTH = round(ARENA_HEIGHT_PX * 1362.0 / 1022.0) + 2 * CORNER_PAD
CALIB_SAMPLES = 8        # Số mẫu trung vị cho mỗi góc (gom độc lập từng góc chống chập chờn)
ROBOT_IDS = range(1, 7)  # marker gan tren 6 xe
ARROW_SCALE = 3.0        # keo dai mui ten = 3 lan tu tam toi canh tren
HOLD_TTL_S = 0.35
CORNER_HOLD_S = 3.0
EMA_ALPHA = 0.60         # Hệ số làm mượt tọa độ & góc quay
RENDER_FPS = 12.0        # Luồng dựng JPEG/overlay giới hạn tối đa ~12 FPS, không bao giờ chặn luồng dò
DIAG_WINDOW_S = 0.5      # Bộ đệm vòng chẩn đoán 500 ms gần nhất

# ─── Thông số hình học thực tế của sa bàn (đơn vị: mm) ────────────────────────
# Chiều dài (từ tâm mã 90 -> 91): 1362 mm
# Chiều rộng (từ tâm mã 91 -> 92): 1022 mm
# Kích thước bàn cờ (A1->C1, A1->A3): 90x90 cm (900x900 mm), bước lưới A1->B1 = 450 mm
# Độ rộng đường line đen: 3 cm (30 mm)
# Trong hệ quy chiếu gốc tại mã góc 90 (trục +X sang phải 90->91, trục -Y đi xuống 90->93):
#   - Nút A1 tại (230, -60) mm
#   - Tâm hình vuông đặt xe ban đầu (bay_1) tại (90, -60) mm (cách A1 140 mm về bên trái)
ARENA_LENGTH_MM = 1362.0        # Khoảng cách tâm mã 90 -> 91 (mm)
ARENA_WIDTH_MM = 1022.0         # Khoảng cách tâm mã 91 -> 92 (mm)
BOARD_GRID_STEP_MM = 450.0      # Tâm A1 đến B1 = 450 mm (bàn cờ 900x900 mm)
BOARD_SPAN_MM = 900.0           # Tâm A1 đến C1 = A1 đến A3 = 900 mm (90 cm)
LINE_WIDTH_MM = 30.0            # Độ rộng đường line = 3 cm (30 mm)
A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM = A1_FROM_TAG90_MM
BAY1_FROM_TAG90_X_MM, BAY1_FROM_TAG90_Y_MM = BAY1_FROM_TAG90_MM
BAY_OFFSET_FROM_BOARD_X_MM = A1_FROM_TAG90_X_MM - BAY1_FROM_TAG90_X_MM  # 230 - 90 = 140 mm

# ─── Thông số bù trừ sai số thị sai chiều cao thẻ xe (3D -> 2D Parallax) ─────
# Độ cao từ mặt đất đến mã QR trên nóc xe = 6 cm (60 mm)
ROBOT_TAG_HEIGHT_MM = float(os.environ.get("MORRIS_ROBOT_TAG_HEIGHT_MM", "60.0"))
ROBOT_MARKER_HEIGHT_MM = ROBOT_TAG_HEIGHT_MM
CAM_HEIGHT_MM = 1400.0
CAMERA_HEIGHT_MM = float(os.environ.get("MORRIS_CAMERA_HEIGHT_MM", "nan"))
CAMERA_NADIR_X_MM = float(os.environ.get("MORRIS_CAMERA_NADIR_X_MM", "nan"))
CAMERA_NADIR_Y_MM = float(os.environ.get("MORRIS_CAMERA_NADIR_Y_MM", "nan"))
DEFAULT_INTRINSICS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_intrinsics.json")

# Tọa độ 4 mã góc 90..93 trên mặt sàn (Z = 0) trong hệ bàn cờ gốc A1 = (0, 0), +X sang phải, +Y xuống dưới
CORNER_3D_FLOOR_MM: Dict[int, Tuple[float, float, float]] = {
    90: (-A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM, 0.0),
    91: (-A1_FROM_TAG90_X_MM + ARENA_LENGTH_MM, A1_FROM_TAG90_Y_MM, 0.0),
    92: (-A1_FROM_TAG90_X_MM + ARENA_LENGTH_MM, A1_FROM_TAG90_Y_MM + ARENA_WIDTH_MM, 0.0),
    93: (-A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM + ARENA_WIDTH_MM, 0.0),
}

NODE_CAPTURE_RADIUS_MM = 95.0   # Bán kính Euclidean (mm) nhận diện xe tại nút trên lưới 450 mm
DEFAULT_CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_calibration.json")

BOARD_NODE_NAMES: Tuple[str, ...] = ("A1", "B1", "C1", "A2", "B2", "C2", "A3", "B3", "C3")
# Hệ tọa độ điều khiển bàn cờ (gốc A1 = (0, 0) mm, +X sang phải, +Y xuống dưới):
BOARD_NODES_MM: Dict[int, Tuple[float, float]] = {
    0: (0.0, 0.0),                                      # A1: (230, -60) từ G90
    1: (BOARD_GRID_STEP_MM, 0.0),                       # B1: (680, -60) từ G90
    2: (BOARD_SPAN_MM, 0.0),                            # C1: (1130, -60) từ G90
    3: (0.0, BOARD_GRID_STEP_MM),                       # A2: (230, -510) từ G90
    4: (BOARD_GRID_STEP_MM, BOARD_GRID_STEP_MM),        # B2: (680, -510) từ G90
    5: (BOARD_SPAN_MM, BOARD_GRID_STEP_MM),             # C2: (1130, -510) từ G90
    6: (0.0, BOARD_SPAN_MM),                            # A3: (230, -960) từ G90
    7: (BOARD_GRID_STEP_MM, BOARD_SPAN_MM),             # B3: (680, -960) từ G90
    8: (BOARD_SPAN_MM, BOARD_SPAN_MM),                  # C3: (1130, -960) từ G90
}
BAY_NODES_MM: Dict[str, Tuple[float, float]] = {
    "bay_1": PHYSICAL_BAYS_MM[1],                                       # (90, -60) từ G90
    "bay_2": (-BAY_OFFSET_FROM_BOARD_X_MM, BOARD_GRID_STEP_MM),          # (90, -510) từ G90
    "bay_3": (-BAY_OFFSET_FROM_BOARD_X_MM, BOARD_SPAN_MM),               # (90, -960) từ G90
    "bay_4": PHYSICAL_BAYS_MM[4],                                       # (1270, -60) từ G90
    "bay_5": (BOARD_SPAN_MM + BAY_OFFSET_FROM_BOARD_X_MM, BOARD_GRID_STEP_MM),
    "bay_6": (BOARD_SPAN_MM + BAY_OFFSET_FROM_BOARD_X_MM, BOARD_SPAN_MM),
}

FrameSource = Callable[[], Optional[np.ndarray]]


def _projected_square_center(quad):
    """Intersection of diagonals after lens correction."""
    points = np.asarray(quad).reshape(4, 2)
    a, b, c, d = points
    u, v = c - a, d - b
    det = u[0] * v[1] - u[1] * v[0]
    if abs(det) < 1e-8:
        return points.mean(axis=0)
    delta = b - a
    return a + u * ((delta[0] * v[1] - delta[1] * v[0]) / det)


def _build_aruco_detector(family="5X5_100") -> cv2.aruco.ArucoDetector:
    """Cấu hình bộ lọc ArUco tối ưu cho bạt bóng có lóa đèn và góc nhìn nghiêng từ điện thoại."""
    params = cv2.aruco.DetectorParameters()
    # 1. Quét dải cửa sổ ngưỡng thích nghi rộng để chống bóng lóa trên mặt bạt
    params.adaptiveThreshWinSizeMin = 5
    params.adaptiveThreshWinSizeMax = 21
    params.adaptiveThreshWinSizeStep = 8
    params.adaptiveThreshConstant = 7
    # 2. Chấp nhận thẻ ở góc xa (như Goc 91) hoặc sát mép ảnh và bị méo phối cảnh
    params.minMarkerPerimeterRate = 0.01
    params.maxMarkerPerimeterRate = 4.0
    params.polygonalApproxAccuracyRate = 0.08
    params.minCornerDistanceRate = 0.02
    params.minDistanceToBorder = 1
    # 3. Tăng khả năng sửa lỗi bit & làm mịn tọa độ góc sub-pixel
    params.errorCorrectionRate = 0.80
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 3
    params.cornerRefinementMaxIterations = 30
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + family))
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
    if (not all(math.isfinite(v) for v in (camera_height_mm, nadir_x_mm, nadir_y_mm))
            or camera_height_mm <= robot_tag_height_mm or robot_tag_height_mm <= 0.0):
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
    if not math.isfinite(camera_height_mm) or robot_tag_height_mm <= 0.0 or camera_height_mm <= robot_tag_height_mm:
        return b2_true_x_mm, b2_true_y_mm
    ratio = (camera_height_mm - robot_tag_height_mm) / robot_tag_height_mm
    dx_raw = x_b2_raw_mm - b2_true_x_mm
    dy_raw = y_b2_raw_mm - b2_true_y_mm
    return b2_true_x_mm - dx_raw * ratio, b2_true_y_mm - dy_raw * ratio


def board_mm_to_tag90_mm(mm_x: float, mm_y: float) -> Tuple[float, float]:
    """Chuyển tọa độ từ hệ bàn cờ (gốc A1 = (0,0), +Y xuống dưới) sang hệ gốc mã góc 90
    (gốc G90 = (0,0), A1 = (230, -60) mm, bay_1 = (90, -60) mm).
    """
    tag90_x = A1_FROM_TAG90_X_MM + float(mm_x)
    tag90_y = A1_FROM_TAG90_Y_MM - float(mm_y)
    return round(tag90_x, 1), round(tag90_y, 1)


def board_mm_to_warped_px(
    mm_x: float,
    mm_y: float,
    warp_w: int = WARP_WIDTH,
    corner_pad: int = CORNER_PAD,
    warp_h: int = WARP_HEIGHT,
) -> Tuple[float, float]:
    """Ánh xạ tọa độ mặt sàn (mm_x, mm_y) trong hệ gốc A1(0,0) sang tọa độ pixel đẳng hướng trên ảnh cắt phẳng (1040x800)."""
    span_x = float(warp_w - 2 * corner_pad)
    span_y = float(warp_h - 2 * corner_pad)
    x_from_90 = A1_FROM_TAG90_X_MM + float(mm_x)
    y_down_from_90 = float(mm_y) - A1_FROM_TAG90_Y_MM  # A1_FROM_TAG90_Y_MM = -60 -> +60mm xuống từ cạnh 90-91
    bx = float(corner_pad) + (x_from_90 / ARENA_LENGTH_MM) * span_x
    by = float(corner_pad) + (y_down_from_90 / ARENA_WIDTH_MM) * span_y
    return bx, by


def warped_px_to_raw_board_mm(
    board_x: float,
    board_y: float,
    warp_w: int = WARP_WIDTH,
    corner_pad: int = CORNER_PAD,
    warp_h: int = WARP_HEIGHT,
) -> Tuple[float, float]:
    """Quy đổi tọa độ pixel trên bản đồ cắt phẳng chữ nhật (1040x800) sang (x_raw_mm, y_raw_mm) trên mặt sàn Z = 0."""
    span_x = float(warp_w - 2 * corner_pad)
    span_y = float(warp_h - 2 * corner_pad)
    frac_x = (float(board_x) - float(corner_pad)) / span_x
    frac_y = (float(board_y) - float(corner_pad)) / span_y
    x_from_90 = frac_x * ARENA_LENGTH_MM
    y_down_from_90 = frac_y * ARENA_WIDTH_MM
    x_raw_mm = x_from_90 - A1_FROM_TAG90_X_MM
    y_raw_mm = y_down_from_90 + A1_FROM_TAG90_Y_MM  # vì A1_FROM_TAG90_Y_MM = -60.0
    return x_raw_mm, y_raw_mm


def _classify_board_zone(
    board_x: float,
    board_y: float,
    apply_parallax_compensation: bool = True,
) -> Tuple[str, float, float, Optional[int], Optional[str]]:
    """Quy đổi tọa độ trên bản đồ cắt phẳng (0..800) sang tọa độ (mm_x, mm_y) đã bù chiều cao thẻ 6cm
    và khớp Euclidean vào 9 nút bàn cờ (A1..C3, bước lưới 450mm) hoặc 6 bãi đỗ (bay_1..bay_6).
    """
    raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(board_x, board_y)
    if apply_parallax_compensation:
        mm_x, mm_y = compensate_robot_height(raw_mm_x, raw_mm_y)
    else:
        mm_x, mm_y = raw_mm_x, raw_mm_y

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
            # V4L2 exposure units and supported ranges depend on the camera.
            exposure = os.getenv("ROBOT_V4L2_EXPOSURE")
            if exposure and cap.getBackendName() == "V4L2":
                try:
                    value = float(exposure)
                    if not (math.isfinite(value) and value > 0):
                        raise ValueError
                    if not (cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
                            and cap.set(cv2.CAP_PROP_EXPOSURE, value)):
                        log.warning("Camera rejected manual exposure %s", exposure)
                except ValueError:
                    log.warning("Invalid ROBOT_V4L2_EXPOSURE=%r", exposure)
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
        detect_every: int = 1,
        calib_path: str = DEFAULT_CALIB_PATH,
        device_index: Optional[Union[int, str]] = None,
        allow_three_corner_fallback: bool = False,
        intrinsics_path: Optional[str] = None,
        multi_pass: bool = False,
    ) -> None:
        self.width, self.height, self.fps = width, height, fps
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

        self._marker_family = os.environ.get("MORRIS_ARUCO_FAMILY", "5X5_100").upper()
        if self._marker_family not in ("5X5_100", "4X4_50"):
            raise ValueError("MORRIS_ARUCO_FAMILY must be 4X4_50 or 5X5_100")
        self._detector = _build_aruco_detector(self._marker_family)
        self._clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self._dst = np.float32([
            [CORNER_PAD, CORNER_PAD],
            [WARP_WIDTH - CORNER_PAD, CORNER_PAD],
            [WARP_WIDTH - CORNER_PAD, WARP_HEIGHT - CORNER_PAD],
            [CORNER_PAD, WARP_HEIGHT - CORNER_PAD],
        ])

        self._lock = threading.Condition()
        self._frame_jpeg: Optional[bytes] = None
        self._warped_jpeg: Optional[bytes] = None
        self._frame_seq = 0
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._capture_thread: Optional[threading.Thread] = None
        self._latest_frame = None
        self._trace_enabled = os.environ.get("MORRIS_CAMERA_TRACE") == "1"
        self._trace_detection = (0, [], "full")
        self._capture_seq = 0
        self._tag_forward_mm = {
            rid: float(os.environ.get(f"ROBOT_{rid}_TAG_FORWARD_MM", "0")) for rid in ROBOT_IDS
        }
        if not all(math.isfinite(d) for d in self._tag_forward_mm.values()):
            raise ValueError("Tag offsets must be finite millimetres")
        self._detection_seq = 0
        self._processing_latency_ms = 0
        self._roi_tracks = {}
        self._frame_shape = None
        self._calibration_shape = None
        self._sync_frames = deque(maxlen=32)
        self._control_poses: Dict[int, Dict[str, object]] = {}

        self.online = False
        self.measured_fps = 0.0
        self.markers_seen: List[int] = []   # gồm cả marker giữ chống chớp UI
        self.raw_ids: List[int] = []         # chỉ ID ArUco thật sự thấy trong khung mới nhất
        self.held_ids: List[int] = []        # ID chỉ còn do bộ giữ HOLD_TTL_S
        self.multi_pass = multi_pass
        self.watch_robot_id: Optional[int] = None
        self._diag_ring: deque = deque()
        self._diag_lock = threading.Lock()
        self._last_capture_at = 0.0
        self._last_detect_ms = 0.0
        self._last_jpeg_ms = 0.0
        self._last_capture_dt_ms = 0.0
        self._last_diag_detection: Dict[int, int] = {}
        self._render_job = None
        self._render_seq = 0
        self._render_thread: Optional[threading.Thread] = None
        self.robots: Dict[int, Dict[str, object]] = {}
        self.corners_info: Dict[int, Dict[str, float]] = {}
        self._tracked_robots: Dict[int, Dict[str, object]] = {}
        self._tracked_corners: Dict[int, Dict[str, float]] = {}
        self._matrix: Optional[np.ndarray] = None
        self._intrinsics: Optional[CameraIntrinsics] = None
        self._projection: Optional[BoardProjection] = None
        self._undistort_shape = None
        self._undistort_maps = None
        self._intrinsics_fingerprint = None
        self._allow_measured_planar = (all(math.isfinite(v) for v in
            (CAMERA_HEIGHT_MM, CAMERA_NADIR_X_MM, CAMERA_NADIR_Y_MM))
            and CAMERA_HEIGHT_MM > ROBOT_TAG_HEIGHT_MM)
        profile = intrinsics_path or os.environ.get("MORRIS_CAMERA_INTRINSICS")
        try:
            if camera_config.CV_USE_CAMERA_CALIBRATION:
                self._intrinsics = (CameraIntrinsics.load(profile) if profile else CameraIntrinsics(
                    np.asarray(camera_config.CAMERA_MATRIX, dtype=np.float64),
                    np.asarray(camera_config.DISTORTION_COEFFICIENTS, dtype=np.float64).reshape(-1),
                    camera_config.CV_CAMERA_CALIBRATION_SIZE,
                ))
                self._intrinsics_fingerprint = self._intrinsics.fingerprint()
                log.info("Đã nạp hồ sơ nội tại camera: %s (%s)", profile or "pi/camera_config.py", self._intrinsics.image_size)
        except FileNotFoundError:
            log.info("Chưa có hồ sơ nội tại camera: %s", profile)
        except (OSError, ValueError, TypeError, KeyError) as error:
            log.warning("Không đọc được hồ sơ nội tại camera %s: %s", profile, error)
        self._alignment_path = os.environ.get("MORRIS_PLANAR_ALIGNMENT")
        self._alignment = None
        self._alignment_anchors = None
        self._alignment_shape = None
        self._alignment_mapping = None
        self._alignment_active = False
        if self._alignment_path:
            try:
                with open(self._alignment_path, encoding="utf-8") as handle:
                    alignment = json.load(handle)
                coefficients = np.asarray(alignment["matrix"], dtype=np.float64)
                anchors = np.asarray(alignment["corner_pixels"], dtype=np.float64)
                mapping = np.asarray(alignment["homography_samples"], dtype=np.float64)
                if (coefficients.shape != (2, 3) or anchors.shape != (4, 2)
                        or not np.isfinite(coefficients).all() or not np.isfinite(anchors).all()
                        or mapping.shape != (4, 2, 2) or not np.isfinite(mapping).all()
                        or alignment["camera_geometry_mm"] != [
                            CAMERA_HEIGHT_MM, CAMERA_NADIR_X_MM, CAMERA_NADIR_Y_MM, ROBOT_TAG_HEIGHT_MM
                        ]):
                    raise ValueError("Hồ sơ không khớp các thông số camera hiện tại")
                self._alignment = coefficients
                self._alignment_anchors = anchors
                self._alignment_shape = tuple(alignment["frame_shape"])
                self._alignment_mapping = mapping
            except (OSError, ValueError, TypeError, KeyError) as error:
                log.warning("Không áp dụng được hiệu chỉnh sa bàn: %s", error)
        self._samples: List[np.ndarray] = []
        self._corner_samples: Dict[int, List[np.ndarray]] = {cid: [] for cid in CORNER_IDS}
        self._calib_attempts = 0
        self._using_three_corner_est = False
        self._calibrating = False
        self.load_calibration()

    # ---- hiệu chỉnh -------------------------------------------------
    @property
    def calibrated(self) -> bool:
        return self._matrix is not None

    @property
    def intrinsics_loaded(self) -> bool:
        return self._intrinsics is not None

    @property
    def _cam_center_3d(self) -> Optional[np.ndarray]:
        if self._projection is None:
            return None
        c = self._projection.camera
        return np.array([float(c[0]), -float(c[1]), -float(c[2])], dtype=np.float64)

    def project_pixel_to_plane_3d(self, u: float, v: float, plane_height_mm: float = ROBOT_TAG_HEIGHT_MM) -> Optional[Tuple[float, float]]:
        if self._projection is None:
            return None
        world = self._projection.project(np.array([[u, v]], dtype=np.float64), float(plane_height_mm))
        if world is None or len(world) == 0:
            return None
        return float(world[0, 0]), float(world[0, 1])

    @property
    def control_calibrated(self) -> bool:
        return self.calibrated and not self._using_three_corner_est and (
            self._projection is not None or (
                self._allow_measured_planar
                and (not self._alignment_path or self._alignment_active)
            )
        )

    def _fit_projection(self, corner_pixels: Optional[np.ndarray]) -> None:
        self._projection = None
        if (self._intrinsics is None or self._calibration_shape is None
                or self._using_three_corner_est or corner_pixels is None):
            return
        if corner_pixels.shape != (4, 2) or not np.isfinite(corner_pixels).all():
            return
        left, top = -A1_FROM_TAG90_X_MM, A1_FROM_TAG90_Y_MM
        right, bottom = left + ARENA_LENGTH_MM, top + ARENA_WIDTH_MM
        board = np.float64([(left, top), (right, top), (right, bottom), (left, bottom)])
        try:
            self._projection = self._intrinsics.fit_board(
                corner_pixels, board, self._calibration_shape, undistorted=True
            )
            if self._projection is not None and self._projection.camera[2] <= ROBOT_TAG_HEIGHT_MM:
                self._projection = None
        except cv2.error as error:
            log.warning("Không dựng được vị trí camera 3D: %s", error)

    @property
    def calibrating(self) -> bool:
        return self._calibrating

    def load_calibration(self) -> bool:
        try:
            with open(self.calib_path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            if data.get("marker_family", "5X5_100") != self._marker_family:
                return False
            matrix = np.array(data["matrix"], dtype=np.float64)
            if (matrix.shape == (3, 3) and np.isfinite(matrix).all()
                    and data.get("board_size") == BOARD_SIZE):
                shape = data.get("frame_shape")
                points = data.get("corner_pixels")
                saved_profile = data.get("intrinsics_fingerprint")
                if saved_profile is not None and saved_profile != self._intrinsics_fingerprint:
                    log.info("Map cũ không cùng hồ sơ ống kính. Sẽ thu lại bốn mốc trên luồng hiện tại.")
                    return False
                if self._intrinsics is not None:
                    if not shape or points is None:
                        return False
                    image_matrix = self._intrinsics.matrix_for_frame(tuple(shape))
                    if image_matrix is None:
                        if saved_profile is not None:
                            return False
                    elif saved_profile != self._intrinsics_fingerprint:
                        return False
                    points = np.asarray(points, dtype=np.float64)
                    if points.shape != (4, 2) or not np.isfinite(points).all():
                        return False
                if data.get("warp_width") != WARP_WIDTH and points is None:
                    return False
                if points is not None and data.get("warp_width") != WARP_WIDTH:
                    pts_arr = np.asarray(points, dtype=np.float32)
                    if pts_arr.shape == (4, 2):
                        matrix = cv2.getPerspectiveTransform(pts_arr, self._dst)
                self._matrix = matrix
                self._using_three_corner_est = bool(data.get("estimated_fourth_corner", False))
                self._calibration_shape = tuple(shape) if shape else None
                self._fit_projection(np.asarray(points, dtype=np.float64) if points is not None else None)
                return True
        except (OSError, ValueError, TypeError, KeyError, cv2.error):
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
            self._projection = None
            self._alignment_active = False
            self._calibration_shape = None
            self._roi_tracks.clear()
            self._sync_frames.clear()
            self._control_poses = {}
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
        matrix = cv2.getPerspectiveTransform(points, self._dst)
        self._calibration_shape = self._frame_shape
        self._using_three_corner_est = is_estimated
        self._fit_projection(points.astype(np.float64))
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=os.path.dirname(os.path.abspath(self.calib_path)),
                prefix=".camera-calibration-",
                suffix=".tmp",
                delete=False,
            ) as handle:
                temp_path = handle.name
                json.dump(
                    {
                        "board_size": BOARD_SIZE,
                        "marker_family": self._marker_family,
                        "warp_width": WARP_WIDTH,
                        "warp_height": WARP_HEIGHT,
                        "frame_shape": self._calibration_shape,
                        "corner_pixels": points.tolist(),
                        "intrinsics_fingerprint": (
                            self._intrinsics_fingerprint if self._undistort_maps is not None else None
                        ),
                        "corner_pad": CORNER_PAD,
                        "corner_ids": list(CORNER_IDS),
                        "estimated_fourth_corner": is_estimated,
                        "matrix": matrix.tolist(),
                    },
                    handle,
                )
            os.replace(temp_path, self.calib_path)
            temp_path = None
        except OSError as error:
            log.warning("Không lưu được hiệu chỉnh: %s", error)
        finally:
            if temp_path is not None:
                try:
                    os.unlink(temp_path)
                except OSError as error:
                    log.warning("Không xóa được file hiệu chỉnh tạm %s: %s", temp_path, error)
        self._matrix = matrix
        if not is_estimated:
            self._calibrating = False
            self._samples = []
            self._corner_samples = {cid: [] for cid in CORNER_IDS}
        log.info("Hiệu chỉnh xong (estimated=%s)", is_estimated)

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
        """Vi tri + huong + thong tin QR day du cua tung xe."""
        poses: Dict[int, Dict[str, object]] = {}
        if ids is None:
            return poses
        matrix = self._matrix
        for quad, marker_id in zip(corners, ids.flatten()):
            marker_id = int(marker_id)
            if marker_id not in ROBOT_IDS:
                continue
            pts = quad[0]
            center = _projected_square_center(pts)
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
            if already_warped or matrix is not None:
                board_quad = pts if already_warped else cv2.perspectiveTransform(
                    np.float32([pts]), matrix
                )[0]
                board_center = _projected_square_center(board_quad)
                board_top = (board_quad[0] + board_quad[1]) / 2.0
                raw_bx, raw_by = map(float, board_center)
                wdx, wdy = board_top - board_center
                span_x = float(WARP_WIDTH - 2 * CORNER_PAD)
                span_y = float(WARP_HEIGHT - 2 * CORNER_PAD)
                metric_dx = (float(wdx) / span_x) * ARENA_LENGTH_MM
                metric_dy = (float(wdy) / span_y) * ARENA_WIDTH_MM
                raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(raw_bx, raw_by)
                if self._projection is not None:
                    image_quad = pts
                    if already_warped:
                        image_quad = cv2.perspectiveTransform(
                            np.float64([pts]), np.linalg.inv(matrix)
                        )[0]
                    world = self._projection.project(image_quad, ROBOT_TAG_HEIGHT_MM)
                    if world is None:
                        continue
                    center_world = world.mean(axis=0)
                    pose["tag_center_mm"] = center_world.tolist()
                    edge_vector = (world[0] + world[1]) / 2.0 - center_world
                    metric_dx, metric_dy = edge_vector[:2]
                    px, py = board_mm_to_warped_px(*center_world[:2])
                    zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(px, py, False)
                    pose["pose_source"] = "3d"
                    pose["tag_z_mm"] = ROBOT_TAG_HEIGHT_MM
                else:
                    zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(raw_bx, raw_by)
                    pose["pose_source"] = "measured_planar" if self._allow_measured_planar else "preview"
                    if self._alignment_active:
                        position = self._alignment @ [mm_x, mm_y, 1.0]
                        metric_dx, metric_dy = self._alignment[:, :2] @ [metric_dx, metric_dy]
                        px, py = board_mm_to_warped_px(*position)
                        zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(px, py, False)
                        pose["planar_alignment"] = True
                b_heading = self._heading_deg(metric_dx, metric_dy)
                b_heading_rad = self._board_heading_rad(metric_dx, metric_dy)
                offset = self._tag_forward_mm.get(marker_id, 0)
                if offset:
                    px, py = board_mm_to_warped_px(mm_x - offset * math.cos(b_heading_rad),
                                                  mm_y - offset * math.sin(b_heading_rad))
                    zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(px, py, False)
                true_bx, true_by = board_mm_to_warped_px(mm_x, mm_y)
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

    def _printed_id(self, marker):
        if self._marker_family == "4X4_50" and marker in CORNER_IDS:
            return marker - 50
        return marker

    def _decode_markers(self, image):
        corners, ids, rejected = self._detector.detectMarkers(image)
        if ids is not None and self._marker_family == "4X4_50":
            # Physical 40..43 refer to the existing logical anchors G90..G93.
            ids = np.where((ids >= 40) & (ids <= 43), ids + 50, ids)
        if ids is not None:
            keep = [i for i, mid in enumerate(ids.ravel()) if mid in ROBOT_IDS or mid in CORNER_IDS]
            corners = [corners[i] for i in keep]
            ids = ids[keep] if keep else None
        return corners, ids, rejected

    def _detect_markers_multi_pass(self, gray: np.ndarray, full_scan: bool = True) -> Tuple[list, Optional[np.ndarray], int]:
        """Quét ArUco 2 lớp (ảnh xám gốc + ảnh tăng tương phản cục bộ CLAHE chống lóa đèn)."""
        corners, ids, _ = self._decode_markers(gray)
        seen_set = set(int(i) for i in ids.flatten()) if ids is not None else set()
        missing_anchor = self._calibrating and not set(CORNER_IDS).issubset(seen_set)
        if not missing_anchor and (not self.multi_pass or self.watch_robot_id is not None):
            return corners, ids, 1
        # Scan extras periodically and immediately when a tracked robot disappears.
        expected_robots = set(self.robots)
        passes = 1
        if len(seen_set) < 10 and (missing_anchor or full_scan or not expected_robots.issubset(seen_set)):
            passes += 1
            enhanced = self._clahe.apply(gray)
            c2, ids2, _ = self._decode_markers(enhanced)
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
        return corners, ids, passes

    def _detect_tracked_markers(self, gray, captured_at, full_scan):
        corners, ids, passes = self._detect_markers_multi_pass(gray, full_scan)
        quads = list(corners)
        found = ids.ravel().tolist() if ids is not None else []
        height, width = gray.shape
        for rid in ROBOT_IDS:
            if rid in found or rid not in self._roi_tracks:
                continue
            center, stamp = self._roi_tracks[rid]
            if not 0 <= captured_at - stamp <= 0.5:
                self._roi_tracks.pop(rid, None)
                continue
            x, y = np.rint(center).astype(int)
            left, top = max(0, x - 120), max(0, y - 120)
            crop = gray[top:min(height, y + 120), left:min(width, x + 120)]
            if min(crop.shape) < 32:
                continue
            retry, labels, _ = self._decode_markers(self._clahe.apply(crop))
            passes += 1
            if labels is not None and rid in labels.ravel():
                index = labels.ravel().tolist().index(rid)
                quads.append(retry[index] + np.float32([left, top]))
                found.append(rid)

        for quad, rid in zip(quads, found):
            if rid in ROBOT_IDS:
                self._roi_tracks[rid] = (_projected_square_center(quad), captured_at)
        return quads, np.int32(found).reshape(-1, 1) if found else None, passes

    def _update_tracked_state(self, raw_poses: Dict[int, Dict[str, object]], raw_corners: Dict[int, Dict[str, float]], captured_at: float) -> None:
        """Bộ lọc giữ dấu Anti-Flicker (TTL 350 ms) và làm mượt EMA cho 6 xe & 4 góc."""
        now = time.monotonic()
        use_hold = self._thread is not None and self._thread.is_alive()
        held = {rid: {**pose, "stale": True} for rid, pose in self._control_poses.items()
                if rid not in raw_poses
                and 0 <= captured_at - pose["last_seen"] <= HOLD_TTL_S}
        self._control_poses = {**held, **{
            rid: {**pose, "detection_seq": self._detection_seq, "last_seen": captured_at, "stale": False}
            for rid, pose in raw_poses.items()
        }}

        with self._lock:
            self._sync_frames.append((captured_at, self._control_poses))

        for cid, cinfo in raw_corners.items():
            self._tracked_corners[cid] = {**cinfo, "last_seen": now}
        if use_hold:
            expired_c = [cid for cid, info in self._tracked_corners.items() if now - info.get("last_seen", 0.0) > CORNER_HOLD_S]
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
                if (pose.get("pose_source") != "3d" and not pose.get("planar_alignment")
                        and not self._tag_forward_mm.get(rid, 0)
                        and "board_x" in pose and "board_x" in prev):
                    raw_bx = EMA_ALPHA * float(pose.get("raw_board_x", pose["board_x"])) + (1.0 - EMA_ALPHA) * float(prev.get("raw_board_x", prev["board_x"]))
                    raw_by = EMA_ALPHA * float(pose.get("raw_board_y", pose["board_y"])) + (1.0 - EMA_ALPHA) * float(prev.get("raw_board_y", prev["board_y"]))
                    bh = self._smooth_angle(float(prev["heading_deg"]), float(pose["heading_deg"]))
                    # Convert clock heading (0=up/-y, 90=right/+x) to board atan2(dy,dx) rad: rad = (bh - 90) deg
                    bh_rad = self.wrap_angle_rad(math.atan2(math.sin(math.radians(bh - 90.0)), math.cos(math.radians(bh - 90.0))))
                    raw_mm_x, raw_mm_y = warped_px_to_raw_board_mm(raw_bx, raw_by)
                    zone, mm_x, mm_y, node_idx, node_name = _classify_board_zone(raw_bx, raw_by)
                    true_bx, true_by = board_mm_to_warped_px(mm_x, mm_y)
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
            self._tracked_robots[rid] = {**pose, "detection_seq": self._detection_seq, "last_seen": captured_at, "stale": False, "age_ms": 0}

        if use_hold:
            active_robots: Dict[int, Dict[str, object]] = {}
            for rid, info in list(self._tracked_robots.items()):
                age = now - float(info.get("last_seen", 0.0))
                if rid in raw_poses or (0 <= age <= HOLD_TTL_S):
                    entry = dict(info)
                    entry["stale"] = entry["is_held"] = rid not in raw_poses
                    entry["age_ms"] = int(age * 1000)
                    active_robots[rid] = entry
                else:
                    del self._tracked_robots[rid]
            self.robots = active_robots
        else:
            self.robots = {rid: {**p, "last_seen": now, "stale": False, "age_ms": 0} for rid, p in raw_poses.items()}

    def _detect(self, frame: np.ndarray, captured_at: Optional[float] = None,
                capture_dt_ms: float = 0.0) -> Tuple[list, Optional[np.ndarray]]:
        if captured_at is None:
            captured_at = time.monotonic()
        detect_started = time.monotonic()
        shape = frame.shape[:2]
        if ((self._calibration_shape is not None and self._calibration_shape != shape)
                or (self._frame_shape is not None and self._frame_shape != shape)):
            self.start_calibration()
        self._frame_shape = shape
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self._detection_seq += 1
        full_scan = self._matrix is None or self._calibrating or self._detection_seq % 4 == 0
        corners, ids, passes = self._detect_tracked_markers(gray, captured_at, full_scan)

        raw_seen = set(int(i) for i in ids.flatten()) if ids is not None else set()
        raw_corners: Dict[int, Dict[str, float]] = {}

        if ids is not None:
            flat = ids.flatten().tolist()
            for cid in CORNER_IDS:
                if cid in flat:
                    pt = _projected_square_center(corners[flat.index(cid)]).astype(np.float32)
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
                    pts = [_projected_square_center(corners[flat.index(cid)]) for cid in CORNER_IDS]
                    self._samples.append(np.float32(pts))
            if len(self._samples) >= CALIB_SAMPLES:
                self._finish_calibration(is_estimated=False)
            elif all(len(self._corner_samples.get(cid, [])) >= CALIB_SAMPLES for cid in CORNER_IDS):
                self._finish_calibration(is_estimated=False)
            elif (
                self.allow_three_corner_fallback
                and self._intrinsics is None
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

        if (self._alignment is not None and self._matrix is not None
                and shape == self._alignment_shape and self._projection is None):
            # Keep the last good check through brief occlusion, but a visible
            # anchor that moved is enough to disable this setup-specific fit.
            moved = any(
                np.linalg.norm([raw_corners[cid]["px"] - self._alignment_anchors[i, 0],
                                raw_corners[cid]["py"] - self._alignment_anchors[i, 1]]) > 4.0
                for i, cid in enumerate(CORNER_IDS) if cid in raw_corners
            )
            if moved:
                self._alignment_active = False
            elif all(cid in raw_corners for cid in CORNER_IDS):
                # The correction was fitted on the saved, possibly older
                # homography. Check that map separately from live anchor drift.
                mapping = self._alignment_mapping
                warped = cv2.perspectiveTransform(mapping[None, :, 0, :], self._matrix)[0]
                self._alignment_active = np.max(np.linalg.norm(warped - mapping[:, 1, :], axis=1)) <= 4.0
        else:
            self._alignment_active = False

        raw_poses = self._robot_poses(corners, ids, already_warped=False)
        detect_ms = (time.monotonic() - detect_started) * 1000.0
        self._last_detect_ms = detect_ms
        self._processing_latency_ms = round((time.monotonic() - captured_at) * 1000)
        self._update_tracked_state(raw_poses, raw_corners, captured_at)
        if self._trace_enabled:
            mode = "full_retry" if passes > 1 else "full"
            self._trace_detection = (passes, sorted(raw_seen), mode)
        combined_seen = sorted(raw_seen | set(self.robots.keys()) | set(self.corners_info.keys()))
        self.markers_seen = combined_seen
        self.raw_ids = sorted(raw_seen)
        self.held_ids = sorted(set(combined_seen) - raw_seen)
        self._record_diagnostics(capture_dt_ms, detect_ms, raw_poses)
        for rid in raw_poses:
            self._last_diag_detection[rid] = self._detection_seq
        watch = self.watch_robot_id
        last = self._last_diag_detection.get(watch)
        if last is not None and self._detection_seq - last >= 4:
            del self._last_diag_detection[watch]
            self.dump_diagnostics(f"pose robot #{watch} chuyen tu hop le sang MISSING", watch)
        return corners, ids

    # ---- bộ đệm vòng chẩn đoán 500 ms --------------------------------
    def watch_robot(self, robot_id: Optional[int]) -> None:
        self.watch_robot_id = robot_id

    def _record_diagnostics(self, capture_dt_ms: float, detect_ms: float,
                            raw_poses: Dict[int, Dict[str, object]]) -> None:
        now = time.monotonic()
        poses: Dict[str, List[float]] = {}
        for rid, pose in self._control_poses.items():
            mx, my, hr = pose.get("mm_x"), pose.get("mm_y"), pose.get("heading_rad")
            if mx is not None and my is not None and hr is not None:
                poses[str(rid)] = [float(mx), float(my), round(math.degrees(float(hr)), 1)]
        entry = {
            "t": now,
            "capture_dt_ms": round(float(capture_dt_ms), 1),
            "detect_ms": round(float(detect_ms), 1),
            "jpeg_ms": round(float(self._last_jpeg_ms), 1),
            "raw_ids": list(self.raw_ids),
            "held_ids": list(self.held_ids),
            "poses": poses,
            "robot1": poses.get("1"),
        }
        with self._diag_lock:
            self._diag_ring.append(entry)
            while self._diag_ring and now - self._diag_ring[0]["t"] > DIAG_WINDOW_S:
                self._diag_ring.popleft()

    def diagnostics_snapshot(self, window_s: float = DIAG_WINDOW_S) -> List[Dict[str, object]]:
        cutoff = time.monotonic() - window_s
        with self._diag_lock:
            return [dict(e) for e in self._diag_ring if e["t"] >= cutoff]

    def dump_diagnostics(self, reason: str, robot_id: Optional[int] = None) -> List[Dict[str, object]]:
        samples = self.diagnostics_snapshot()
        now = time.monotonic()
        log.warning("[CAMERA-DIAG] %s | %d mau / %d ms", reason, len(samples), int(DIAG_WINDOW_S * 1000))
        for e in samples:
            pose = e["poses"].get(str(robot_id)) if robot_id is not None else e.get("robot1")
            log.warning(
                "[CAMERA-DIAG]   t=-%dms capture_dt=%.1f detect=%.1f jpeg=%.1f raw=%s held=%s pose=%s",
                int((now - float(e["t"])) * 1000), e["capture_dt_ms"], e["detect_ms"], e["jpeg_ms"],
                e["raw_ids"], e["held_ids"], pose,
            )
        return samples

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
        if self._intrinsics is None and w > self.width:
            scale = self.width / float(w)
            new_h = max(240, int(round(h * scale)))
            frame = cv2.resize(frame, (self.width, new_h), interpolation=cv2.INTER_AREA)
        return frame

    def _draw_warped_overlay(self, flat: np.ndarray) -> np.ndarray:
        """Vẽ đầy đủ thông tin QR (ID, Góc hướng vector, Tọa độ mm, Vị trí Ô/Bãi) lên bản đồ đã cắt phẳng."""
        canvas = flat.copy()
        robots = dict(self.robots)
        corners_info = dict(self.corners_info)
        h, w = canvas.shape[:2]

        # 1. Vẽ 4 mốc góc bàn cờ (90..93) gọn ở mép ngoài để không đè lên chữ của 6 xe
        corner_coords = [
            (90, CORNER_PAD, CORNER_PAD, (10, CORNER_PAD - 24)),
            (91, w - CORNER_PAD, CORNER_PAD, (w - CORNER_PAD - 10, CORNER_PAD - 24)),
            (92, w - CORNER_PAD, h - CORNER_PAD, (w - CORNER_PAD - 10, h - CORNER_PAD + 34)),
            (93, CORNER_PAD, h - CORNER_PAD, (10, h - CORNER_PAD + 34)),
        ]
        for cid, cx, cy, (tx, ty) in corner_coords:
            seen_now = cid in corners_info
            c_color = (0, 230, 118) if seen_now else (0, 200, 255)
            cv2.circle(canvas, (cx, cy), 7, c_color, 2)
            cv2.line(canvas, (cx - 11, cy), (cx + 11, cy), c_color, 1)
            cv2.line(canvas, (cx, cy - 11), (cx, cy + 11), c_color, 1)
            cv2.putText(canvas, f"G{self._printed_id(cid)}", (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.48, c_color, 2)

        # Khung viền vùng sa bàn 1362x1022mm giữa 4 mã góc 90..93
        cv2.rectangle(
            canvas,
            (CORNER_PAD, CORNER_PAD),
            (w - CORNER_PAD, h - CORNER_PAD),
            (0, 180, 120),
            1,
        )

        # 1b. Vẽ lưới bàn cờ 900x900mm (tâm A1..C3 cách nhau 450mm, A1 tại (230,-60)mm từ G90)
        # và 6 ô đặt xe ban đầu (bay_1 tại (90,-60)mm từ G90...)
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
        for rid in sorted(robots.keys()):
            pose = robots[rid]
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
            line2 = f"({mm_x},{mm_y}) | G{self._printed_id(90)}:({t90_x},{t90_y})"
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
        hdr = f"MAP DA CAT PHANG ({mode_tag}) | XE NHAN DIEN: {len(robots)}/6 | FPS: {self.measured_fps:.1f}"
        cv2.putText(canvas, hdr, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 240, 140), 2)

        # 4. Thanh Footer tổng hợp nhanh 6 xe dưới cùng
        cv2.rectangle(canvas, (0, h - 34), (w, h), (20, 25, 35), -1)
        slot_w = w // 6
        for rid in range(1, 7):
            sx = (rid - 1) * slot_w + 8
            p = robots.get(rid)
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
            printed_ids = np.int32([self._printed_id(i) for i in ids.ravel()]).reshape(-1, 1)
            cv2.aruco.drawDetectedMarkers(view, corners, printed_ids)
            for quad, marker_id in zip(corners, ids.flatten()):
                marker_id = int(marker_id)
                pts = quad[0]
                center = _projected_square_center(pts)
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
                    cv2.putText(view, f"G{self._printed_id(marker_id)}", (int(center[0]) - 18, int(center[1]) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

        c_prog = " ".join(f"{self._printed_id(cid)}:{len(self._corner_samples.get(cid, []))}/{CALIB_SAMPLES}" for cid in CORNER_IDS)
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
            flat = cv2.warpPerspective(frame, self._matrix, (WARP_WIDTH, WARP_HEIGHT))
            annotated_flat = self._draw_warped_overlay(flat)
            ok2, buf = cv2.imencode(".jpg", annotated_flat, params)
            warped = buf.tobytes() if ok2 else None
        return raw.tobytes(), warped

    def _capture_frames(self) -> None:
        try:
            while not self._stop.is_set():
                if not self.online:
                    if not self._open():
                        self._stop.wait(2)
                        continue
                    self.online = True
                frame = self._read()
                if frame is None:
                    self.online = False
                    if self._cap is not None:
                        self._cap.release()
                        self._cap = None
                    self._stop.wait(1)
                    continue
                t_cap = time.monotonic()
                dt_ms = (t_cap - self._last_capture_at) * 1000.0 if self._last_capture_at else 0.0
                self._last_capture_at = t_cap
                self._last_capture_dt_ms = dt_ms
                with self._lock:
                    self._latest_frame = (frame, t_cap, dt_ms)
                    self._capture_seq += 1
                    self._lock.notify_all()
                if self._source is not None:
                    self._stop.wait(1 / max(1, self.fps))
        finally:
            if self._cap is not None:
                self._cap.release()
            self.online = False

    def _prepare_frame(self, frame: np.ndarray) -> np.ndarray:
        if self._intrinsics is None:
            return frame
        shape = frame.shape[:2]
        if shape != self._undistort_shape:
            self._undistort_shape = shape
            self._undistort_maps = None
            matrix = self._intrinsics.matrix_for_frame(shape)
            if matrix is not None:
                self._undistort_maps = cv2.initUndistortRectifyMap(
                    matrix, self._intrinsics.distortion, None, matrix, shape[::-1], cv2.CV_16SC2,
                )
            else:
                log.warning("Khung camera %s không khớp tỷ lệ hồ sơ nội tại %s",
                            shape[::-1], self._intrinsics.image_size)
        if self._undistort_maps is None:
            return frame
        return cv2.remap(frame, *self._undistort_maps, cv2.INTER_LINEAR)

    def _run(self) -> None:
        count, fps_mark, fps_count = 0, time.monotonic(), 0
        corners, ids, processed_seq = [], None, 0
        while not self._stop.is_set():
            with self._lock:
                self._lock.wait_for(
                    lambda: self._stop.is_set() or self._capture_seq != processed_seq, timeout=0.25
                )
                if self._stop.is_set() or processed_seq == self._capture_seq:
                    continue
                frame, captured_at, capture_dt_ms = self._latest_frame
                processed_seq = self._capture_seq
            if self._intrinsics and frame.shape[:2][::-1] != self._intrinsics.image_size:
                log.error("Camera %s, cấu hình %s. Dừng xử lý camera.",
                          frame.shape[:2][::-1], self._intrinsics.image_size)
                self._stop.set()
                return
            preview = self._prepare_frame(frame)
            count += 1
            fps_count += 1
            detect_ms = encode_ms = None
            if count % self.detect_every == 0:
                corners, ids = self._detect(preview, captured_at, capture_dt_ms)
                detect_ms = self._last_detect_ms
            now = time.monotonic()
            if now - fps_mark >= 2.0:
                self.measured_fps = fps_count / (now - fps_mark)
                fps_mark, fps_count = now, 0
            # Chỉ trao khung + kết quả dò cho render_thread; không dựng overlay/JPEG ở đây.
            with self._lock:
                self._render_job = (
                    preview, corners, ids, processed_seq, capture_dt_ms, detect_ms,
                    self._trace_detection,
                )
                self._render_seq += 1
                self._lock.notify_all()

    def _render_loop(self) -> None:
        min_interval = 1.0 / RENDER_FPS
        done_seq = 0
        while not self._stop.is_set():
            with self._lock:
                self._lock.wait_for(
                    lambda: self._stop.is_set() or self._render_seq != done_seq, timeout=0.25
                )
                if self._stop.is_set() or self._render_seq == done_seq or self._render_job is None:
                    continue
                frame, corners, ids, capture_seq, capture_dt_ms, detect_ms, trace = self._render_job
                done_seq = self._render_seq
            started = time.monotonic()
            try:
                raw, warped = self._render(frame, corners, ids)
            except Exception as error:  # noqa: BLE001 - luồng dựng hình không được làm chết dò điều khiển
                log.warning("Lỗi dựng JPEG: %s", error)
                self._stop.wait(min_interval)
                continue
            self._last_jpeg_ms = (time.monotonic() - started) * 1000.0
            if self._trace_enabled and detect_ms is not None:
                passes, raw_ids, mode = trace
                log.info(
                    "[CAM_TRACE] capture_seq=%d | dt_capture_ms=%.1f | dt_detect_ms=%.1f (pass=%d)"
                    " | dt_encode_ms=%.1f | raw_ids=%s | mode=%s",
                    capture_seq,
                    capture_dt_ms,
                    detect_ms,
                    passes,
                    self._last_jpeg_ms,
                    raw_ids,
                    mode,
                )
            with self._lock:
                self._frame_jpeg, self._warped_jpeg = raw, warped
                self._frame_seq += 1
                self._lock.notify_all()
            self._stop.wait(max(0.0, min_interval - (time.monotonic() - started)))

    # ---- API -------------------------------------------------------
    def start(self) -> None:
        self._capture_thread = threading.Thread(target=self._capture_frames, name="camera-capture", daemon=True)
        self._thread = threading.Thread(target=self._run, name="camera-detect", daemon=True)
        self._render_thread = threading.Thread(target=self._render_loop, name="camera-render", daemon=True)
        self._capture_thread.start()
        self._thread.start()
        self._render_thread.start()

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            self._lock.notify_all()
        if self._capture_thread:
            self._capture_thread.join(timeout=3)
        if self._thread:
            self._thread.join(timeout=3)
        if self._render_thread:
            self._render_thread.join(timeout=3)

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
                "in_map_bounds": in_map_bounds(mm_x, mm_y) if mm_x is not None and mm_y is not None else None,
                "tag_center_mm": pose.get("tag_center_mm"),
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

    def get_stationary_sync_poses(self):
        """Gom các lần đọc thật gần nhất khi đồng bộ bàn lúc xe đứng yên."""
        if not self.control_calibrated:
            return {}
        with self._lock:
            frames = list(self._sync_frames)
        cutoff = time.monotonic() - 0.4
        source = "3d" if self._projection is not None else "measured_planar"
        samples = {}
        for stamp, poses in frames:
            if stamp < cutoff:
                continue
            for rid, pose in poses.items():
                if not pose["stale"] and pose.get("pose_source") == source:
                    samples.setdefault(rid, []).append(pose)
        result = {}
        for rid, group in samples.items():
            if len(group) < 3:
                continue
            xy = np.array([[p["mm_x"], p["mm_y"]] for p in group])
            median = np.median(xy, axis=0)
            stable = np.linalg.norm(xy - median, axis=1) <= 15
            if not stable[-1] or stable.sum() < max(3, len(group) // 2 + 1):
                continue
            x, y = np.median(xy[stable], axis=0)
            result[rid] = {"x_mm": float(x), "y_mm": float(y),
                           "heading_rad": group[-1].get("heading_rad")}
        return result

    def get_segment_pose(self, robot_id: int):
        return self.get_fresh_robot_pose(robot_id, allow_held=True)

    def get_fresh_robot_pose(self, robot_id: int, max_age_s: float = 0.5, *, allow_held: bool = False) -> Optional[Dict[str, object]]:
        """Trả về pose Camera ArUco thật mới nhất (đã bù chiều cao 60mm) của robot_id.

        Bắt buộc kiểm tra `stale == False` và `now - last_seen <= max_age_s` để tuyệt đối
        KHÔNG dùng dữ liệu lưu đệm HOLD_TTL_S khi thẻ đang mất dấu.
        """
        if not self.control_calibrated:
            return None
        pose = self._control_poses.get(int(robot_id))
        if not isinstance(pose, dict):
            return None
        expected_source = "3d" if self._projection is not None else "measured_planar"
        if pose.get("pose_source") != expected_source:
            return None
        held = bool(pose.get("stale", False))
        if held and not allow_held:
            return None
        last_seen = pose.get("last_seen")
        if last_seen is not None:
            age = time.monotonic() - float(last_seen)
            if age > (min(max_age_s, HOLD_TTL_S) if held else max_age_s):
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
            "stale": held, "is_held": held,
            "age_ms": round(age * 1000) if last_seen is not None else 0,
            "in_map_bounds": in_map_bounds(mm_x, mm_y),
            "detection_seq": pose["detection_seq"],
            "last_seen": float(last_seen) if last_seen is not None else time.monotonic(),
        }

    def status(self) -> Dict[str, object]:
        per_corner_min = min((len(self._corner_samples.get(cid, [])) for cid in CORNER_IDS), default=0)
        prog = max(len(self._samples), per_corner_min)
        roi = self.board_roi_snapshot()
        return {
            "online": self.online,
            "marker_family": self._marker_family,
            "warp_size": [WARP_WIDTH, WARP_HEIGHT],
            "device": self.device,
            "fps": round(self.measured_fps, 1),
            "processing_latency_ms": self._processing_latency_ms,
            "resolution": (list(reversed(self._frame_shape)) if self._frame_shape
                           else [self.width, self.height]),
            "undistortion_active": self._undistort_maps is not None,
            "intrinsics_resolution": (list(self._intrinsics.image_size) if self._intrinsics else None),
            "calibrated": self.calibrated,
            "control_calibrated": self.control_calibrated,
            "planar_alignment_active": self._alignment_active,
            "pose_mode": "3d" if self._projection is not None else
                         "measured_planar" if self.control_calibrated else "preview",
            "camera_center_mm": ([float(self._projection.camera[0]), -float(self._projection.camera[1]),
                                  float(self._projection.camera[2])] if self._projection is not None else None),
            "board_reprojection_rms_px": self._projection.rms_px if self._projection is not None else None,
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
                "camera_height_mm": CAMERA_HEIGHT_MM if math.isfinite(CAMERA_HEIGHT_MM) else None,
                "calibration_frame_shape": self._calibration_shape,
                "camera_nadir_mm": [v if math.isfinite(v) else None for v in (CAMERA_NADIR_X_MM, CAMERA_NADIR_Y_MM)],
            },
            "corner_samples": {str(cid): len(self._corner_samples.get(cid, [])) for cid in CORNER_IDS},
            "corners": {str(k): v for k, v in self.corners_info.items()},
            "markers_seen": self.markers_seen,
            "raw_ids": self.raw_ids,
            "held_ids": self.held_ids,
            "detect_ms": round(self._last_detect_ms, 1),
            "jpeg_ms": round(self._last_jpeg_ms, 1),
            "capture_dt_ms": round(self._last_capture_dt_ms, 1),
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
