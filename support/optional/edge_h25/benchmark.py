import json
import time

import cv2 as cv

from vision import Detector


def bench():
    det = Detector("assets")
    result = {}
    costs = []
    for b in range(1, 8):
        for a in range(1, 10):
            key = f"A{a}B{b}"
            if key in ("A3B3", "A4B3", "A5B3"):
                continue
            patch = cv.imread(f"static/{key}.png")
            t = time.perf_counter()
            result[key] = det.detect(patch, a, b)
            costs.append(time.perf_counter() - t)
            if result[key]:
                print(key, result[key], flush=True)
    json.dump(dict(cells=result, times=costs), open("static.json", "w"))
    print("seconds", sum(costs))


if __name__ == "__main__":
    bench()
