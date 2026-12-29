"""Seeded independent locations and angles on the raw terrain; no draw.json or simulation labels."""

import json
import random
import time
from collections import Counter
from pathlib import Path

import cv2 as cv
import numpy as np

from vision import SPECIES, Detector

rng = random.Random(20250730)
noise = np.random.default_rng(20250730)
det = Detector("assets")
out = []
# Keep 5 negative patches, five species with four independent angles each, five same-cell pairs.
for i in range(30):
    a, b = rng.randint(2, 8), rng.randint(5, 6)
    x, y = a * 200, (8 - b) * 200
    patch = det.bg[y - 180 : y + 180, x - 180 : x + 180].astype("float32")
    labels = (
        []
        if i < 5
        else [SPECIES[i % 5]]
        if i < 25
        else [
            ("monkey", "wolf"),
            ("tiger", "tiger"),
            ("peacock", "peacock"),
            ("monkey", "monkey"),
            ("wolf", "wolf"),
        ][i - 25]
    )
    for j, label in enumerate(labels):
        sprite = cv.imread(f"assets/{label}.png", -1).astype("float32")
        sprite[:, :, :3] *= sprite[:, :, 3:] / 255.0
        h, w = sprite.shape[:2]
        R = cv.getRotationMatrix2D(
            ((w - 1) / 2, (h - 1) / 2),
            rng.uniform(-180, 180),
            (120 if label == "elephant" else 60) / max(w, h),
        )
        R[:, 2] += [
            (360 - w) / 2 + (rng.randint(-46, 46) if len(labels) == 1 else 90 * j - 45),
            (360 - h) / 2 + rng.randint(-45, 45),
        ]
        pic = cv.warpAffine(sprite, R, (360, 360))
        patch = patch * (1 - pic[:, :, 3:] / 255.0) + pic[:, :, :3]
    patch = cv.resize(patch, (240, 240), interpolation=cv.INTER_AREA)
    patch = np.clip(
        patch * rng.uniform(0.9, 1.07) + noise.normal(0, 3, patch.shape), 0, 255
    ).astype("uint8")
    patch = cv.imdecode(cv.imencode(".jpg", patch, [cv.IMWRITE_JPEG_QUALITY, 88])[1], 1)
    t = time.monotonic()
    found = det.detect(patch, a, b)
    out.append(
        dict(
            case=i,
            truth=labels,
            predicted=[o["name"] for o in found],
            ms=(time.monotonic() - t) * 1000,
        )
    )
Path("stress.json").write_text(json.dumps(out))
print(
    "exact",
    sum(Counter(i["truth"]) == Counter(i["predicted"]) for i in out),
    "of",
    len(out),
)
