"""Calibrate a camera from checkerboard photos and project pixels onto arena planes."""

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    matrix: np.ndarray
    distortion: np.ndarray
    image_size: tuple[int, int]

    @classmethod
    def load(cls, path: str) -> "CameraIntrinsics":
        with open(path, encoding="utf-8") as handle:
            data = json.load(handle)
        matrix = np.asarray(data["camera_matrix"], dtype=np.float64)
        distortion = np.asarray(data["dist_coeffs"], dtype=np.float64).reshape(-1)
        width, height = data["image_size"]
        if (matrix.shape != (3, 3) or distortion.size not in (4, 5, 8, 12, 14)
                or not np.isfinite(matrix).all() or not np.isfinite(distortion).all()
                or matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or width <= 0 or height <= 0):
            raise ValueError("Invalid camera intrinsics")
        return cls(matrix, distortion, (int(width), int(height)))

    def fit_board(self, pixels: np.ndarray, board_xy: np.ndarray, frame_shape: tuple[int, int]) -> Optional["BoardProjection"]:
        height, width = frame_shape
        sx, sy = width / self.image_size[0], height / self.image_size[1]
        if abs(sx / sy - 1) > 0.005:
            return None
        matrix = np.diag([sx, sy, 1.0]) @ self.matrix
        # OpenCV uses a right-handed world frame. On the board +Y goes down.
        world = np.column_stack((board_xy[:, 0], -board_xy[:, 1], np.zeros(len(board_xy))))
        ok, rvec, tvec = cv2.solvePnP(world, pixels, matrix, self.distortion)
        if not ok:
            return None
        rotation = cv2.Rodrigues(rvec)[0]
        camera = (-rotation.T @ tvec).ravel()
        reprojection = cv2.projectPoints(world, rvec, tvec, matrix, self.distortion)[0].reshape(-1, 2)
        rms = float(np.sqrt(np.mean(np.sum((reprojection - pixels) ** 2, axis=1))))
        depth = (world @ rotation.T + tvec.ravel())[:, 2]
        if not np.isfinite(camera).all() or camera[2] <= 0 or np.any(depth <= 0) or not rms <= 4.0:
            return None
        return BoardProjection(matrix, self.distortion, rotation, camera, rms)


@dataclass(frozen=True)
class BoardProjection:
    matrix: np.ndarray
    distortion: np.ndarray
    rotation: np.ndarray
    camera: np.ndarray
    rms_px: float

    def project(self, pixels: np.ndarray, z_mm: float) -> Optional[np.ndarray]:
        normalized = cv2.undistortPoints(np.asarray(pixels, dtype=np.float64).reshape(-1, 1, 2),
                                         self.matrix, self.distortion).reshape(-1, 2)
        rays = np.column_stack((normalized, np.ones(len(normalized)))) @ self.rotation
        if self.camera[2] <= z_mm or np.any(rays[:, 2] >= -1e-8):
            return None
        distance = (z_mm - self.camera[2]) / rays[:, 2]
        world = self.camera + distance[:, None] * rays
        world[:, 1] *= -1
        return world if np.isfinite(world).all() else None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inner-cols", type=int, required=True)
    parser.add_argument("--inner-rows", type=int, required=True)
    parser.add_argument("--square-mm", type=float, required=True)
    parser.add_argument("--output", default="camera_intrinsics.json")
    parser.add_argument("images", nargs="+")
    args = parser.parse_args()
    if min(args.inner_cols, args.inner_rows) < 3 or args.square_mm <= 0:
        parser.error("Provide the number of inner corners (at least 3 per axis) and a positive square size.")
    pattern = (args.inner_cols, args.inner_rows)
    object_points = np.zeros((pattern[0] * pattern[1], 3), dtype=np.float32)
    object_points[:, :2] = np.mgrid[:pattern[0], :pattern[1]].T.reshape(-1, 2) * args.square_mm
    objects, pixels = [], []
    image_size = None
    for name in args.images:
        gray = cv2.imread(name, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            parser.error(f"Cannot read {name}")
        size = gray.shape[::-1]
        if image_size is not None and size != image_size:
            parser.error("All calibration images must have the same resolution.")
        image_size = size
        found, corners = cv2.findChessboardCornersSB(gray, pattern)
        if found:
            objects.append(object_points)
            pixels.append(corners)
    if len(pixels) < 8:
        parser.error(f"Detected the board in {len(pixels)} images. Provide at least 8 usable views.")
    rms, matrix, distortion, _, _ = cv2.calibrateCamera(objects, pixels, image_size, None, None)
    Path(args.output).write_text(json.dumps({
        "image_size": list(image_size), "camera_matrix": matrix.tolist(),
        "dist_coeffs": distortion.ravel().tolist(), "rms_px": rms,
    }, indent=2), encoding="utf-8")
    print(f"{args.output}: {len(pixels)} views, RMS {rms:.2f} px")


if __name__ == "__main__":
    main()
