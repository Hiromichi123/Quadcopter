"""Test Gazebo fixed views with a radial error in the reported camera position."""

import json
import math
import time
from pathlib import Path

import cv2 as cv

from vision import Detector, rectify


def main():
    root = Path.home() / "quad-edge"
    det = Detector(root / "assets")
    start = time.time()
    data = []
    for image in sorted((root / "calibration").glob("A?B?.png")):
        a, b = int(image.stem[1]), int(image.stem[3])
        im = cv.imread(str(image))
        for mm in (0, 10, 20, 40):
            for yaw in [0] if mm == 0 else [0, 90, 180, 270]:
                theta = math.radians(yaw)
                pose = (
                    a * 0.5 + math.cos(theta) * mm * 0.001,
                    b * 0.5 + math.sin(theta) * mm * 0.001,
                    1.253,
                    0.0,
                    0.0,
                    0.0,
                )
                begin = time.perf_counter()
                found = det.detect(rectify(im, pose, a, b), a, b)
                data.append(
                    dict(
                        cell=image.stem,
                        error_mm=mm,
                        direction=yaw,
                        found=found,
                        ms=(time.perf_counter() - begin) * 1000,
                    )
                )
    (root / "robustness.json").write_text(
        json.dumps(dict(begin=start, end=time.time(), samples=data))
    )
    print(len(data), "views", round(time.time() - start, 2), "seconds")


if __name__ == "__main__":
    main()
