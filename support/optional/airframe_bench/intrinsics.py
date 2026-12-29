"""Pinhole intrinsics from a stationary aircraft and a moving checkerboard."""

import json
import math

import cv2
import numpy as np


def fit(samples, size, grid, square_mm):
    if len(samples) < 12:
        raise ValueError("need at least 12 distinct usable checkerboard views")
    w, h = size
    centers = np.array([c.reshape(-1, 2).mean(axis=0) for c in samples])
    if np.any(np.ptp(centers, axis=0) < [0.25 * w, 0.25 * h]):
        raise ValueError("move checkerboard towards all four edges")
    coords = np.zeros((grid[0] * grid[1], 3), np.float32)
    coords[:, :2] = np.mgrid[: grid[0], : grid[1]].T.reshape(-1, 2) * square_mm / 1000
    rms, K, D, poses, translations = cv2.calibrateCamera([coords] * len(samples), samples, size, None, None)
    if not np.isfinite(K).all() or not np.isfinite(D).all() or not math.isfinite(rms):
        raise ValueError("non-finite camera calibration")
    errors = []
    normals = []
    for sample, r, t in zip(samples, poses, translations):
        projected = cv2.projectPoints(coords, r, t, K, D)[0]
        errors.append(float(np.linalg.norm(sample - projected) / math.sqrt(len(sample))))
        normals.append(cv2.Rodrigues(r)[0][:, 2])
    issues = []
    if np.any(np.ptp(np.array(normals)[:, :2], axis=0) < 0.15):
        issues.append("insufficient board tilt diversity")
    if not (0 < K[0, 2] < w and 0 < K[1, 2] < h and K[0, 0] > 0 and K[1, 1] > 0):
        issues.append("implausible camera matrix")
    if rms > 1 or max(errors) > 2:
        issues.append("large reprojection error")
    return dict(
        size=size,
        inner_corners=grid,
        square_mm=square_mm,
        rms_px=rms,
        per_view_px=errors,
        camera_matrix=K.tolist(),
        distortion=D.reshape(-1).tolist(),
        issues=issues,
    )


def calibrate(cfg, out, folder, grid, square_mm):
    if not all(3 <= n <= 30 for n in grid) or not 0 < square_mm <= 500:
        raise ValueError("check checkerboard inner corner counts and square size")
    size = tuple(cfg["camera_size"])
    points, names = [], []
    for path in sorted(folder.glob("camera-*.png")):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None or gray.shape[::-1] != size:
            raise ValueError(f"{path} size or read error")
        ok, corners = cv2.findChessboardCornersSB(gray, tuple(grid))
        if ok:
            center = corners.reshape(-1, 2).mean(axis=0)
            if any(
                np.linalg.norm(a.reshape(-1, 2).mean(axis=0) - center) < 0.015 * min(size) for a in points
            ):
                continue
            points.append(corners)
            names.append(path.name)
    result = fit(points, size, grid, square_mm)
    result.update(input=str(folder), frames_used=names)
    if not result["issues"]:
        (out / "intrinsics.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    return result
