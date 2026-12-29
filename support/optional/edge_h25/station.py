"""Local simulation station: render the edge's plan, observations and flight path; no decision logic."""

import json
from collections import Counter

import cv2 as c
import numpy as np


def draw(folder, plan, blocked, cells, track):
    im = np.full((664, 1100, 3), (36, 27, 20), np.uint8)

    def label(x, y, txt, size=0.48, color=(220, 234, 239)):
        c.putText(im, txt, (x, y), c.FONT_HERSHEY_SIMPLEX, size, color, 1, c.LINE_AA)

    def pixel(pt):
        return (int(16 + pt[0] * 160), int(690 - pt[1] * 160))

    label(56, 40, "NUEDC 2025   /   H     +     ORIN  /  PX4 SITL", 0.78)
    for a in range(1, 10):
        for b in range(1, 8):
            k = f"A{a}B{b}"
            x, y = pixel((a / 2, b / 2))
            col = (60, 47, 36) if k not in cells else (66, 79, 33)
            if k in blocked:
                col = (50, 52, 125)
            c.rectangle(im, (x - 39, y - 39), (x + 39, y + 39), col, -1)
            label(x - 34, y - 21, k, 0.39)
            if k in blocked:
                label(x - 24, y + 6, "NFZ", 0.59)
    for points, col, w in [
        (plan["points"], (130, 127, 92), 2),
        (track, (120, 224, 245), 1),
    ]:
        if len(points) > 1:
            c.polylines(
                im, [np.int32([pixel(p) for p in points])], False, col, w, c.LINE_AA
            )
    counts = Counter()
    for k, objs in cells.items():
        x, y = pixel((int(k[1]) / 2, int(k[3]) / 2))
        for n, o in enumerate(objs):
            counts[o["name"]] += 1
            c.circle(im, pixel((o["x"], o["y"])), 5, (30, 96, 255), -1)
            label(x - 35, y + 17 * n + 11, o["name"], 0.45, (254, 251, 247))
    if track:
        c.circle(im, pixel(track[-1]), 7, (60, 40, 240), 2)
    label(810, 101, "AGX  /  " + plan["axis"].upper(), 0.8)
    label(810, 160, f"{len(cells)} / 60 cells", 0.66)
    label(810, 205, f"{sum(counts.values())} animals", 0.66)
    for i, k in enumerate(["elephant", "tiger", "wolf", "monkey", "peacock"]):
        label(810, 272 + i * 42, f"{k:<14} {counts[k]}", 0.55)
    label(810, 532, "Red: targets / NFZ: blocked", 0.45)
    label(810, 570, "Yellow: actual trajectory", 0.45, (120, 224, 245))
    label(810, 608, "Grey: planned route", 0.45)
    if not c.imwrite(str(folder / "new.png"), im):
        raise OSError("station PNG encoding failed")
    (folder / "new.png").replace(folder / "grid.png")
    (folder / "counts.tmp").write_text(
        json.dumps(dict(cells=cells, totals=counts), ensure_ascii=False)
    )
    (folder / "counts.tmp").replace(folder / "counts.json")
