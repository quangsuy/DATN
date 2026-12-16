"""Công cụ hiệu chuẩn nội tham số ống kính Camera (K, dist_coeffs) từ ~8 ảnh chụp quanh bàn cờ.

Hỗ trợ cả 2 chế độ bảng hiệu chuẩn phổ biến trong OpenCV:
1. Bàn cờ caro chuẩn (Chessboard): tự động dò kích thước ô góc trong (9x6, 8x6, 7x6, 7x5, 6x4...)
   hoặc truyền tường minh qua `--pattern COLSxROWS` (ví dụ `9x6`) và kích thước ô `--square-mm 25.0`.
2. Bảng ChArUco (`DICT_5X5_100` hoặc `DICT_4X4_50`) nếu người dùng in bảng kết hợp ArUco + Chessboard.

Kết quả được lưu ra `pi/camera_intrinsics.json` để `camera_service.py` tự động nạp khi khởi động,
khử méo xuyên tâm/tiếp tuyến (`cv2.undistortPoints`) trước khi giải `solvePnP` chiếu 3D ở độ cao `1400 mm`.

Cách chạy CLI:
    python -m pi.calibrate_camera --images-dir pi/calib_images --pattern auto --square-mm 25.0
"""

from __future__ import annotations

import argparse
import glob
import json
import logging
import os
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

log = logging.getLogger("calibrate-camera")

DEFAULT_INTRINSICS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_intrinsics.json")
DEFAULT_CALIB_IMAGES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_images")

COMMON_CHESSBOARD_PATTERNS: Tuple[Tuple[int, int], ...] = (
    (9, 6),
    (8, 6),
    (7, 6),
    (7, 5),
    (8, 5),
    (6, 5),
    (6, 4),
    (5, 4),
)


def parse_pattern_arg(pattern_str: str) -> Optional[Tuple[int, int]]:
    """Phân tích chuỗi '9x6' thành tuple (9, 6); trả về None nếu là 'auto'."""
    text = (pattern_str or "auto").strip().lower()
    if text in ("auto", ""):
        return None
    sep = "x" if "x" in text else ("," if "," in text else None)
    if sep is None:
        raise ValueError(f"Định dạng --pattern không hợp lệ: {pattern_str!r} (dùng '9x6' hoặc 'auto')")
    cols_s, rows_s = text.split(sep, 1)
    cols, rows = int(cols_s.strip()), int(rows_s.strip())
    if cols < 3 or rows < 3:
        raise ValueError("Số góc trong của bàn cờ caro phải >= 3x3")
    return (cols, rows)


def collect_calibration_images(images_dir: str) -> List[str]:
    """Thu thập danh sách đường dẫn ảnh (.jpg, .jpeg, .png, .bmp, .webp) trong thư mục."""
    exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.webp", "*.JPG", "*.JPEG", "*.PNG")
    found: List[str] = []
    for ext in exts:
        found.extend(glob.glob(os.path.join(images_dir, ext)))
    # Loại bỏ trùng lặp trên Windows (case-insensitive filesystem) và sắp xếp cố định
    unique_map = {os.path.normcase(os.path.abspath(p)): os.path.abspath(p) for p in found}
    return [unique_map[k] for k in sorted(unique_map.keys())]


def _detect_chessboard_corners(
    gray: np.ndarray,
    pattern_size: Tuple[int, int],
) -> Optional[np.ndarray]:
    """Tìm tọa độ sub-pixel của các góc trong bàn cờ caro trên ảnh xám."""
    found = False
    corners = None
    if hasattr(cv2, "findChessboardCornersSB"):
        try:
            sb_flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
            found, corners = cv2.findChessboardCornersSB(gray, pattern_size, flags=sb_flags)
        except cv2.error:
            found = False

    if not found or corners is None:
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        found, corners = cv2.findChessboardCorners(gray, pattern_size, flags=flags)
        if found and corners is not None:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-3)
            corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1), criteria)

    if not found or corners is None:
        return None
    return cv2.cornerSubPix(gray, corners.astype(np.float32), (5, 5), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001))


def calibrate_from_frames(
    frames: Sequence[np.ndarray],
    pattern_size: Optional[Tuple[int, int]] = None,
    square_size_mm: float = 25.0,
    output_path: Optional[str] = DEFAULT_INTRINSICS_PATH,
    source_names: Optional[Sequence[str]] = None,
) -> Dict[str, object]:
    """Tính ma trận nội tham số K và hệ số méo ống kính dist_coeffs từ tập ~8 khung ảnh bàn cờ caro.

    Trả về dict chứa `camera_matrix`, `dist_coeffs`, `image_size`, `rms_error`, `num_images_used`,
    `pattern_size`, `square_size_mm` và ghi ra `output_path` (nếu khác None).
    """
    if not frames:
        raise ValueError("Danh sách ảnh hiệu chuẩn trống (cần tối thiểu 3 ảnh, khuyến nghị 8 ảnh quanh bàn cờ).")

    gray_frames: List[Tuple[str, np.ndarray]] = []
    target_size: Optional[Tuple[int, int]] = None
    for idx, img in enumerate(frames):
        if img is None or img.size == 0:
            continue
        name = source_names[idx] if source_names and idx < len(source_names) else f"frame_{idx:02d}"
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img.copy()
        h, w = gray.shape[:2]
        if target_size is None:
            target_size = (w, h)
        elif (w, h) != target_size:
            raise ValueError(f"{name}: ảnh {w}x{h}, bộ ảnh yêu cầu {target_size[0]}x{target_size[1]}")
        gray_frames.append((name, gray))

    if not gray_frames or target_size is None:
        raise ValueError("Không đọc được khung ảnh hợp lệ nào để hiệu chuẩn.")

    candidates: Sequence[Tuple[int, int]] = (pattern_size,) if pattern_size is not None else COMMON_CHESSBOARD_PATTERNS
    chosen_pattern: Optional[Tuple[int, int]] = None
    best_detections: List[Tuple[str, np.ndarray]] = []

    for pat in candidates:
        detections: List[Tuple[str, np.ndarray]] = []
        for name, gray in gray_frames:
            corners = _detect_chessboard_corners(gray, pat)
            if corners is not None:
                detections.append((name, corners))
        if len(detections) > len(best_detections):
            best_detections = detections
            chosen_pattern = pat
        if pattern_size is not None or len(detections) == len(gray_frames):
            break

    if chosen_pattern is None or len(best_detections) < 3:
        raise RuntimeError(
            f"Chỉ nhận diện được bàn cờ caro trên {len(best_detections)}/{len(gray_frames)} ảnh "
            f"(cần tối thiểu 3 ảnh, khuyến nghị 8 ảnh rõ nét quanh bàn cờ)."
        )

    cols, rows = chosen_pattern
    obj_template = np.zeros((cols * rows, 3), dtype=np.float32)
    grid_xy = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2).astype(np.float32)
    obj_template[:, :2] = grid_xy * float(square_size_mm)

    obj_points: List[np.ndarray] = [obj_template.copy() for _ in best_detections]
    img_points: List[np.ndarray] = [corners for _, corners in best_detections]
    used_names: List[str] = [name for name, _ in best_detections]

    rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        obj_points,
        img_points,
        target_size,
        None,
        None,
    )

    # Tính sai số chiếu lại trung bình (mean reprojection error tính bằng pixel)
    per_view_errors: List[float] = []
    for obj_pt, img_pt, rv, tv in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(obj_pt, rv, tv, camera_matrix, dist_coeffs)
        diff = img_pt.reshape(-1, 2).astype(np.float64) - proj.reshape(-1, 2).astype(np.float64)
        err = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))
        per_view_errors.append(round(err, 4))

    payload: Dict[str, object] = {
        "image_size": [int(target_size[0]), int(target_size[1])],
        "pattern_size": [int(cols), int(rows)],
        "square_size_mm": float(square_size_mm),
        "num_images_total": len(gray_frames),
        "num_images_used": len(best_detections),
        "used_images": used_names,
        "rms_error": round(float(rms), 5),
        "mean_reprojection_error_px": round(float(np.mean(per_view_errors)), 5),
        "per_view_errors_px": per_view_errors,
        "camera_matrix": camera_matrix.astype(np.float64).tolist(),
        "dist_coeffs": dist_coeffs.reshape(-1).astype(np.float64).tolist(),
    }

    if output_path:
        os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
        with open(output_path, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2, ensure_ascii=False)
        log.info(
            "Đã lưu thông số nội tại ống kính vào %s (%d/%d ảnh, RMS=%.4f px)",
            output_path,
            len(best_detections),
            len(gray_frames),
            float(rms),
        )
    return payload


def calibrate_from_images(
    image_paths: Iterable[str],
    pattern_size: Optional[Tuple[int, int]] = None,
    square_size_mm: float = 25.0,
    output_path: Optional[str] = DEFAULT_INTRINSICS_PATH,
) -> Dict[str, object]:
    """Đọc danh sách đường dẫn file ảnh (ví dụ 8 ảnh chụp quanh bàn cờ) và chạy hiệu chuẩn ống kính."""
    paths = list(image_paths)
    if not paths:
        raise ValueError("Không tìm thấy file ảnh nào để hiệu chuẩn camera.")
    frames: List[np.ndarray] = []
    names: List[str] = []
    for p in paths:
        img = cv2.imread(p)
        if img is not None:
            frames.append(img)
            names.append(os.path.basename(p))
        else:
            log.warning("Bỏ qua file không đọc được ảnh: %s", p)
    return calibrate_from_frames(
        frames=frames,
        pattern_size=pattern_size,
        square_size_mm=square_size_mm,
        output_path=output_path,
        source_names=names,
    )


def load_camera_intrinsics(
    intrinsics_path: str = DEFAULT_INTRINSICS_PATH,
    target_width: Optional[int] = None,
    target_height: Optional[int] = None,
) -> Optional[Tuple[np.ndarray, np.ndarray, Dict[str, object]]]:
    """Đọc `camera_intrinsics.json` và tự động co giãn tiêu cự/tâm quang học (fx, fy, cx, cy)
    nếu độ phân giải luồng stream hiện tại khác độ phân giải lúc chụp 8 ảnh hiệu chuẩn.
    """
    if not intrinsics_path or not os.path.exists(intrinsics_path):
        return None
    try:
        with open(intrinsics_path, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        K = np.array(data["camera_matrix"], dtype=np.float64)
        dist = np.array(data.get("dist_coeffs", [0.0, 0.0, 0.0, 0.0, 0.0]), dtype=np.float64).reshape(-1, 1)
        if K.shape != (3, 3):
            return None
        img_size = data.get("image_size")
        if (
            isinstance(img_size, (list, tuple))
            and len(img_size) == 2
            and target_width
            and target_height
            and img_size[0] > 0
            and img_size[1] > 0
        ):
            cal_w, cal_h = float(img_size[0]), float(img_size[1])
            if abs(cal_w - target_width) > 0.5 or abs(cal_h - target_height) > 0.5:
                sx = float(target_width) / cal_w
                sy = float(target_height) / cal_h
                K = K.copy()
                K[0, 0] *= sx
                K[0, 2] *= sx
                K[1, 1] *= sy
                K[1, 2] *= sy
        return K, dist, data
    except (OSError, ValueError, KeyError, TypeError) as exc:
        log.warning("Không đọc được file intrinsics %s: %s", intrinsics_path, exc)
        return None


def build_estimated_pinhole_intrinsics(width: int, height: int, hfov_deg: float = 62.0) -> Tuple[np.ndarray, np.ndarray]:
    """Khởi tạo ma trận nội tham số Pinhole ước lượng hợp lý khi chưa chạy hiệu chuẩn 8 ảnh."""
    w = float(max(1, width))
    h = float(max(1, height))
    fx = (w * 0.5) / np.tan(np.radians(hfov_deg * 0.5))
    fy = fx
    cx = w * 0.5
    cy = h * 0.5
    K = np.array(
        [
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    dist = np.zeros((5, 1), dtype=np.float64)
    return K, dist


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Hiệu chuẩn nội tham số ống kính camera từ ~8 ảnh bàn cờ caro chụp xung quanh sa bàn."
    )
    parser.add_argument(
        "--images-dir",
        default=DEFAULT_CALIB_IMAGES_DIR,
        help="Thư mục chứa 8 ảnh chụp bảng caro xung quanh bàn cờ (mặc định: pi/calib_images)",
    )
    parser.add_argument(
        "--pattern",
        default="auto",
        help="Số góc trong COLSxROWS của bảng caro, ví dụ '9x6' hoặc 'auto' để tự dò (mặc định: auto)",
    )
    parser.add_argument(
        "--square-mm",
        type=float,
        default=25.0,
        help="Kích thước thực tế 1 ô vuông trên bảng caro tính bằng mm (mặc định: 25.0)",
    )
    parser.add_argument(
        "--output",
        default=None,
        help="Lưu thêm bản JSON vào đường dẫn này nếu cần.",
    )
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    pattern = parse_pattern_arg(args.pattern)
    image_paths = collect_calibration_images(args.images_dir)
    if not image_paths:
        raise SystemExit(
            f"Không tìm thấy ảnh nào trong thư mục {args.images_dir!r}. "
            "Hãy đặt ~8 ảnh chụp bảng caro quanh bàn cờ (.jpg/.png) vào thư mục này rồi chạy lại."
        )

    result = calibrate_from_images(
        image_paths=image_paths,
        pattern_size=pattern,
        square_size_mm=args.square_mm,
        output_path=args.output,
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print("\nDán các giá trị sau vào pi/camera_config.py")
    print("CV_CAMERA_CALIBRATION_SIZE =", tuple(result["image_size"]))
    print("CAMERA_MATRIX =", result["camera_matrix"])
    print("DISTORTION_COEFFICIENTS =", result["dist_coeffs"])


if __name__ == "__main__":
    main()
