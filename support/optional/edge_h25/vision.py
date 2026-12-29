"""Printed-sheet matching. No draw file or map with animals is needed on the inference path."""

import math
from pathlib import Path

import cv2 as cv
import numpy as np

N = 108
PPM = N / 0.9
SPECIES = ("elephant", "wolf", "monkey", "tiger", "peacock")
cv.setNumThreads(2)


def templates(folder, ppm=PPM, step=10):
    for name in SPECIES:
        pic = cv.imread(str(folder / (name + ".png")), -1).astype(np.float32)
        pic[:, :, 3] /= 255
        pic[:, :, :3] *= pic[:, :, 3:]
        h, w = pic.shape[:2]
        side = (0.3 if name == "elephant" else 0.15) * ppm
        size = int(np.ceil(math.hypot(w, h) * side / max(w, h))) + 3
        size += 1 - size % 2
        for angle in range(0, 360, step):
            mat = cv.getRotationMatrix2D(((w - 1) * 0.5, (h - 1) * 0.5), -angle, 1.0)
            canvas = int(size * max(w, h) / side)
            mat[:, 2] += [(canvas - w) / 2, (canvas - h) / 2]
            rot = cv.warpAffine(pic, mat, (canvas, canvas))
            out = cv.resize(rot, (size, size), interpolation=cv.INTER_AREA)
            alpha = out[:, :, 3]
            yield (
                name,
                angle,
                alpha,
                out[:, :, :3] / np.maximum(alpha[:, :, None], 0.001),
            )


def rectify(im, pose, col, row):
    # Camera reports east right and north up after GazeboVehicle.image().
    x, y, z, yaw, roll, pitch = pose
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    R = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    corners = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    plane = (corners - 0.5) * [0.9, -0.9] + [col * 0.5 - x, row * 0.5 - y]
    camera = np.c_[plane, np.full(4, -z)] @ R + [0, 0, 0.056]
    pixels = camera[:, :2] / (-camera[:, 2:]) * [320, -320] + [319.5, 239.5]
    H = cv.getPerspectiveTransform(np.float32(pixels), corners * 240 - 0.5)
    return cv.warpPerspective(im, H, (240, 240))


def register_local(img, bg):
    """Estimate up to 5 cm of horizontal pose error from terrain around the cell.

    Compare the four outer strips. Ignore the interior where the animals are,
    and prefer zero offset on terrain with little texture.
    """
    pad = 6
    scores = []
    for x, y, w, h in (
        (6, 6, 96, 17),
        (6, 85, 96, 17),
        (6, 23, 17, 62),
        (85, 23, 17, 62),
    ):
        ref = bg[y : y + h, x : x + w]
        if np.max(np.std(ref, axis=(0, 1))) < 5:
            continue
        search = img[y - pad : y + h + pad, x - pad : x + w + pad]
        scores.append(cv.matchTemplate(search, ref, cv.TM_CCOEFF_NORMED))
    if not scores:
        return img, (0.0, 0.0)
    quality = np.mean(scores, axis=0)
    _, best, _, (x, y) = cv.minMaxLoc(quality)
    if best < 0.35 or best - quality[pad, pad] < 0.025:
        return img, (0.0, 0.0)
    mat = np.float32([[1, 0, pad - x], [0, 1, pad - y]])
    # A registered object has map coordinates. Steering stays in the *local*
    # Point-LIO frame that produced the input patch. Pixel rows point south.
    local_offset = ((x - pad) / PPM, (pad - y) / PPM)
    return cv.warpAffine(img, mat, (N, N), borderMode=cv.BORDER_REPLICATE), local_offset


def register(img, bg):
    return register_local(img, bg)[0]


def template_interior(alpha, side):
    """Coordinates of the maximum-clearance point in the unrotated print (m)."""
    mask = (alpha > 127).astype("uint8")
    if mask.ndim != 2 or not mask.any():
        raise ValueError("empty alpha mask")
    # A cutout may touch the canvas edge. Include transparent exterior pixels.
    distance = cv.distanceTransform(np.pad(mask, 1), cv.DIST_L2, 5)[1:-1, 1:-1]
    y, x = np.unravel_index(distance.argmax(), distance.shape)
    h, w = mask.shape
    return (float(x) - (w - 1) * 0.5) * side / max(h, w), (
        float(y) - (h - 1) * 0.5
    ) * side / max(h, w)


def refine_hit(item, interior, local_offset, center):
    """Preserve identity and registration. Only change where to point."""
    x, y = interior
    a = math.radians(item["angle"])
    c, s = math.cos(a), math.sin(a)
    # Positive angles are clockwise on paper. Map north is image up.
    xy = [item["x"], item["y"]]
    hit = [round(xy[0] + c * x - s * y, 4), round(xy[1] - s * x - c * y, 4)]
    local = [round(v + d, 4) for v, d in zip(hit, local_offset)]
    item.update(
        aim_source="fallback",
        coarse_hit=item["hit"],
        exposure_xy=xy,
        registration=list(local_offset),
    )
    if all(abs(v - p) < 0.245 for pair in (hit, local) for v, p in zip(pair, center)):
        item.update(aim_source="template_interior", hit=hit, local_hit=local)


class Detector:
    def __init__(self, folder, blocked=((3, 3), (4, 3), (5, 3)), *, interior=False):
        self.bg = cv.imread(str(Path(folder) / "base.png"))
        for col, row in blocked:
            x, y = col * 200, (8 - row) * 200
            self.bg[y - 100 : y + 100, x - 100 : x + 100] = 180
        cv.circle(self.bg, (1800, 1400), 100, (0, 0, 255), -1)
        cv.line(self.bg, (100, 100), (1900, 100), (0, 0, 0), 6)
        cv.line(self.bg, (1900, 100), (1900, 1500), (0, 0, 0), 6)
        self.interior = {}
        if interior:
            for name in SPECIES:
                alpha = cv.imread(str(Path(folder) / (name + ".png")), -1)[:, :, 3]
                self.interior[name] = template_interior(
                    alpha, 0.30 if name == "elephant" else 0.15
                )
        self.bank = []
        for name, angle, alpha, T in templates(Path(folder)):
            a = np.ascontiguousarray(alpha**2)
            if not a.any():
                raise ValueError("empty reference")
            y, x = np.unravel_index(
                cv.distanceTransform(
                    (alpha > 0.6).astype("uint8"), cv.DIST_L2, 5
                ).argmax(),
                a.shape,
            )
            mid = len(a) // 2
            self.bank.append(
                (
                    name,
                    angle,
                    a,
                    T * a[:, :, None],
                    float((a[:, :, None] * T * T).sum()),
                    (x - mid, mid - y),
                )
            )

    def detect(self, patch, col, row, *, quality=None):
        x, y = col * 200, (8 - row) * 200

        def small(im):
            return cv.resize(im, (N, N), interpolation=cv.INTER_AREA).astype("float32")

        bg = small(self.bg[y - 180 : y + 180, x - 180 : x + 180])
        img, local_offset = register_local(small(patch), bg)
        # Accommodate mild renderer gain and local illumination changes.
        img -= np.median(img - bg, axis=(0, 1))
        diff = np.sum((img - bg) ** 2, axis=2)
        # Reject empty interiors before the slower multi-angle comparison.
        residual = float(cv.blur(diff, (7, 7))[28:-28, 28:-28].max())
        if quality is not None:
            quality["foreground_ratio"] = residual / 820.0
        if residual < 820:
            return []
        energy = np.sum(img**2, axis=2)
        out = []

        def match(im, w):
            return cv.matchTemplate(im, w, cv.TM_CCORR)

        for name, angle, a, ta, t2, spot in self.bank:
            err = np.maximum(0, match(energy, a) - 2 * match(img, ta) + t2)
            base = match(diff, a)
            score = (base - err) / (base + err + 700 * a.sum())
            # Only accept centres within the current cell, despite the wider image.
            pad = max(0, len(score) // 2 - int(PPM * 0.25))
            area = score[pad : pad + int(PPM * 0.5), pad : pad + int(PPM * 0.5)]
            peak = cv.dilate(area, np.ones((9, 9), np.uint8))
            for iy, ix in zip(*np.where((area == peak) & (area > 0.385))):
                dx = (ix + pad - (len(score) - 1) / 2) / PPM
                dy = ((len(score) - 1) / 2 - iy - pad) / PPM
                if max(abs(dx), abs(dy)) > 0.225 or (
                    name == "elephant" and area[iy, ix] < 0.49
                ):
                    continue
                out.append(
                    dict(
                        name=name,
                        score=round(float(area[iy, ix]), 3),
                        angle=angle,
                        x=round(col * 0.5 + dx, 4),
                        y=round(row * 0.5 + dy, 4),
                        hit=[
                            round(col * 0.5 + dx + spot[0] / PPM, 4),
                            round(row * 0.5 + dy + spot[1] / PPM, 4),
                        ],
                    )
                )
        keep = []
        for item in sorted(
            out, key=lambda x: -x["score"] * (1.32 if x["name"] == "elephant" else 1)
        ):
            if any(
                math.hypot(item["x"] - p["x"], item["y"] - p["y"])
                < (0.18 if "elephant" in (item["name"], p["name"]) else 0.115)
                for p in keep
            ):
                continue
            item["local_hit"] = [
                round(a + shift, 4) for a, shift in zip(item["hit"], local_offset)
            ]
            if self.interior:
                refine_hit(
                    item,
                    self.interior[item["name"]],
                    local_offset,
                    (col * 0.5, row * 0.5),
                )
            keep.append(item)
        return keep
