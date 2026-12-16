"""Chụp bộ ảnh bàn caro từ video gốc của IP Webcam để hiệu chuẩn nội tại."""
import argparse
import select
import sys
from datetime import datetime
from pathlib import Path

import cv2
import os

from .calibrate_camera import _detect_chessboard_corners

IMAGE_ROOT = Path(__file__).resolve().parent / "images_calibration"
PATTERN = (9, 6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="http://192.168.1.3:8080/video")
    parser.add_argument("--output", type=Path, help="Thư mục mới dành riêng cho lần chụp này")
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--interval", type=float, help=argparse.SUPPRESS)  # Tương thích lệnh chụp cũ.
    parser.add_argument("--no-preview", action="store_true", help="Chụp trên máy không có cửa sổ đồ họa")
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count phải lớn hơn 0")

    folder = args.output or IMAGE_ROOT / datetime.now().strftime("%Y%m%d-%H%M%S")
    source = int(args.camera) if args.camera.isdecimal() else args.camera
    camera = cv2.VideoCapture(source)
    try:
        if not camera.isOpened():
            raise SystemExit(f"Không mở được camera {source}")
        folder.mkdir(parents=True, exist_ok=False)
        print(f"Lưu ảnh vào {folder.resolve()}. Nhấn Ctrl+C để kết thúc.", flush=True)
        preview = not args.no_preview and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        if preview and hasattr(cv2, "currentUIFramework") and not cv2.currentUIFramework():
            preview = False
            print("OpenCV headless: xem video gốc trên điện thoại.")
        saved = 0
        shape = None
        print("Nhấn Space hoặc Enter trong cửa sổ ảnh để chụp." if preview else
              "Nhấn Enter trong terminal để chụp, hoặc nhập q rồi Enter để dừng.", flush=True)
        while saved < args.count:
            ok, frame = camera.read()
            if not ok:
                raise SystemExit("Luồng camera ngừng trả ảnh.")
            if shape is None:
                shape = frame.shape
            if frame.shape != shape:
                raise SystemExit("Độ phân giải đã thay đổi. Hãy bắt đầu bộ ảnh mới.")
            if not preview:
                if not select.select([sys.stdin], [], [], 0)[0]:
                    continue
                command = sys.stdin.readline()
                if not command or command.strip().lower() == "q":
                    break
                if command.strip():
                    continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners = _detect_chessboard_corners(gray, PATTERN)
            if preview:
                display = frame.copy()
                if corners is not None:
                    cv2.drawChessboardCorners(display, PATTERN, corners, True)
                cv2.putText(display, f"{saved}/{args.count}", (16, 32),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 0), 2)
                cv2.imshow("Calibration capture", display)
                key = cv2.waitKey(1) & 255
                if key in (27, ord("q")):
                    break
                if key not in (10, 13, 32):
                    continue
            if corners is None:
                print("Chưa thấy đủ 9 × 6 góc trong. Căn lại rồi nhấn chụp.", flush=True)
                continue
            path = folder / f"calibration_{saved + 1:03d}.png"
            if not cv2.imwrite(str(path), frame):
                raise SystemExit(f"Ghi ảnh thất bại: {path}")
            saved += 1
            print(f"Đã lưu {path.name} ({saved}/{args.count})", flush=True)
    except KeyboardInterrupt:
        print("Đã dừng chụp.")
    finally:
        camera.release()
        if locals().get("preview"):
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
