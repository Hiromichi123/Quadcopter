"""Image-only local depth for the simulation benchmark. Inputs exclude poses and scene depth."""

import math
import cv2
import numpy as np


def bearing(uv, pitch, fov, aspect):
    """Fractions of image width and height to a camera-axis-depth, body NED ray."""
    y = (2 * uv[1] - 1) * math.tan(math.radians(fov / 2)) / aspect
    x = (2 * uv[0] - 1) * math.tan(math.radians(fov / 2))
    s, c = math.sin(math.radians(-pitch)), math.cos(math.radians(-pitch))
    return np.array([c - y * s, x, s + y * c])


def triangulate(old, new, baseline):
    """Solve d0*r0 = translation + d1*r1. Reject near-parallel or inconsistent rays."""
    norm = np.linalg.norm(baseline)
    if not np.isfinite([old, new, baseline]).all() or norm < 0.05:
        return None
    A = np.column_stack((old, -new))
    depths, _, _, S = np.linalg.lstsq(A, baseline, rcond=None)
    error = np.linalg.norm(A @ depths - baseline)
    if S[1] / S[0] < 0.004 or error > norm * 0.16 or min(depths) < 0.2:
        return None
    return float(depths[1])


def estimate(previous, current, uv, baseline, pitch, fov):
    """Robust sparse optical flow near a nominated point on a stationary structure.

    Scale is from the requested body translation, so this is advisory. Robot control
    lag, moving objects and differences between target depth and patch depth can bias it.
    """
    if (
        previous.shape != current.shape
        or previous.ndim != 2
        or not np.isfinite(uv).all()
    ):
        return None
    h, w = current.shape
    if not all(0.025 <= t <= 0.975 for t in uv):
        return None
    xy = np.array([w, h], float)
    radius = max(18, int(min(h, w) * 0.091))
    mask = np.zeros_like(current)
    cv2.circle(mask, tuple(np.rint(xy * np.array(uv)).astype(int)), radius, 255, -1)
    pts = cv2.goodFeaturesToTrack(current, 70, 0.018, 4, mask=mask)
    if pts is None or len(pts) < 7:
        return None
    params = dict(winSize=(25, 25), maxLevel=4)
    before, valid, _ = cv2.calcOpticalFlowPyrLK(current, previous, pts, None, **params)
    back, valid2, _ = cv2.calcOpticalFlowPyrLK(
        previous, current, before, None, **params
    )
    depths = []
    for i, (new, old, check) in enumerate(zip(pts[:, 0], before[:, 0], back[:, 0])):
        if (
            not valid[i, 0]
            or not valid2[i, 0]
            or np.linalg.norm(check - new) > 1.0
            or np.linalg.norm(old - new) < 2
        ):
            continue
        if np.any(old < 0) or np.any(old >= xy):
            continue
        a, b = (bearing(p / xy, pitch, fov, w / h) for p in (old, new))
        d = triangulate(a, b, baseline)
        if d is not None:
            depths.append(d)
    if len(depths) < 7:
        return None
    center = np.median(depths)
    spread = np.median(np.abs(np.array(depths) - center))
    if spread / center > 0.25:
        return None
    offset = bearing(uv, pitch, fov, w / h) * center
    return dict(
        inliers=len(depths),
        axis_m=round(float(center), 3),
        relative_mad=round(float(spread / center), 3),
        forward_right_down_m=[round(float(v), 3) for v in offset],
    )


def observation_pair(before, after, point, command, brief):
    from relative import TRANSLATIONS, goal

    op, magnitude = command
    if op not in TRANSLATIONS:
        return None
    delta = goal((0, 0, 0, 0), op, magnitude)[:3]
    a, b = [cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in (before, after)]
    if a is None or b is None:
        raise ValueError("missing camera frame")
    return estimate(a, b, point, delta, brief.pitch_degrees, brief.fov_degrees)
