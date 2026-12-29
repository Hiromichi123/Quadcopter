"""Replay existing H25 observations without a simulator or hardware. No labels at inference."""

import argparse
import json
import random
import time
from pathlib import Path

import cv2 as cv
from mission_planner.contract import encode
from review import center_crop, identify, review


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "folder", type=Path, help="Saved H25 run with A?B?.png and cells.json"
    )
    parser.add_argument("task", choices=("review", "grid", "roi"))
    args = parser.parse_args()
    if args.task == "review":
        candidates = json.loads((args.folder / "cells.json").read_text())
        for k, found in candidates.items():
            if len(found) > 1:
                image = cv.imread(str(args.folder / (k + ".png")))
                print(encode(dict(cell=k, reply=review(image, found))), flush=True)
        return
    frames = sorted(args.folder.glob("A[1-9]B[1-7].png"))
    if len(frames) != 60:
        raise ValueError("expected all 60 H25 first views")
    random.Random(2025).shuffle(frames)
    for path in frames:
        row = dict(cell=path.stem, time=time.time())
        try:
            im = cv.imread(str(path))
            # Fixed 0.5 m central cell in the 0.9 m rectified view. No input labels.
            if args.task == "roi":
                im = center_crop(im)
            row.update(identify(im))
        except Exception as exc:
            row["error"] = str(exc)[:200]
        print(encode(row), flush=True)


if __name__ == "__main__":
    main()
