"""Post-flight only. Test the fixed camera attitude assumed by visual parallax.

Use corresponding RGB features and the actual displacement from completed logs.
No code from this module is imported by the controller. Outlier errors are
reported in pixels at half resolution. A mismatch cannot identify its cause.
"""

import argparse
import json
import math
from pathlib import Path

import cv2 as cv
import numpy as np

from grounding import region
from parallax import estimate
from relative import TRANSLATIONS, goal


def basis(yaw, pitch, roll=0):
    """Columns are camera right, down and optical axis in NED."""
    y, p, r = map(math.radians, (yaw, pitch, roll))
    cy, sy, cp, sp, cr, sr = (
        math.cos(y),
        math.sin(y),
        math.cos(p),
        math.sin(p),
        math.cos(r),
        math.sin(r),
    )
    forward = np.array([cy * cp, sy * cp, -sp])
    right = np.array([-sy, cy, 0])
    down = np.cross(forward, right)
    return np.column_stack((cr * right + sr * down, cr * down - sr * right, forward))


def mounted(body, pitch):
    """Use measured body attitude with fixed pitch in the body frame."""
    return basis(**body)[:, [2, 0, 1]] @ basis(0, pitch)


def error(a, b, first, second, offset, width, height, hfov):
    """Point-to-epipolar-line distance. The pose argument is never a reference waypoint."""
    f = width / (2 * math.tan(math.radians(hfov) / 2))
    K = np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])
    inv = np.linalg.inv(K)
    x, y, z = -second.T @ np.asarray(offset)
    tx = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    F = inv.T @ tx @ second.T @ first @ inv
    lines = np.column_stack([a, np.ones(len(a))]) @ F.T
    norms = np.linalg.norm(lines[:, :2], axis=1)
    if not len(lines) or np.min(norms) < 1e-10 or not np.all(np.isfinite(lines)):
        raise ValueError("degenerate motion or feature")
    return np.abs(np.sum(np.column_stack([b, np.ones(len(b))]) * lines, axis=1)) / norms


def features(image):
    h, w = image.shape
    mask = np.zeros_like(image)
    mask[round(h * 0.05) : round(h * 0.95), round(0.10 * w) : round(0.90 * w)] = 255
    kp, desc = cv.SIFT_create(nfeatures=950).detectAndCompute(image, mask)
    return np.array([p.pt for p in kp]), desc


def matches(old, new, shape):
    """Mutual nearest neighbours, 0.75 ratio both ways, coherent dominant patch."""
    x, dx = old
    y, dy = new
    if len(x) < 16 or len(y) < 16:
        return None

    def keep(a, b):
        return {
            (u.queryIdx, u.trainIdx)
            for u, v in cv.BFMatcher().knnMatch(a, b, k=2)
            if u.distance < 0.75 * v.distance
        }

    pairs = sorted(keep(dx, dy) & {(i, j) for j, i in keep(dy, dx)})
    if len(pairs) < 16:
        return None
    i, j = np.array(pairs).T
    a, b = x[i], y[j]
    model, mask = cv.findHomography(a, b, cv.RANSAC, 3)
    if model is None:
        return None
    good = mask.ravel() > 0
    a, b = a[good], b[good]
    if len(a) < 16 or len(a) < len(pairs) * 0.4:
        return None
    h, w = shape
    spread = np.minimum(np.ptp(a, axis=0), np.ptp(b, axis=0))
    if max(spread / [w, h]) < 0.12:
        return None
    projected = cv.perspectiveTransform(a[:, None, :], model)[:, 0]
    return a, b, float(np.median(np.linalg.norm(projected - b, axis=1)))


def read(path):
    return json.loads(path.read_text())


def replay(folder):
    trial = read(folder / "trial.json")
    if not (folder / "result.json").is_file():
        raise ValueError("unfinished trial")
    config = read(
        folder / "settings.json"
        if (folder / "settings.json").is_file()
        else folder / "home/Documents/AirSim/settings.json"
    )
    cam = config["Vehicles"]["SimpleFlight"]["Cameras"]["0"]
    pitch = cam["Pitch"]
    hfov = next(c["FOV_Degrees"] for c in cam["CaptureSettings"] if c["ImageType"] == 0)
    if any(cam.get(k, 0) != 0 for k in ("X", "Y", "Z", "Yaw", "Roll")):
        raise ValueError("unsupported camera extrinsics")
    out = []
    prev = old = prior = old_body = None
    for i in range(len(list(folder.glob("state-*.json")))):
        img = cv.imread(str(folder / f"eye-{i:02d}.jpg"), 0)
        h, w = img.shape
        small = cv.resize(img, (w // 2, h // 2), interpolation=cv.INTER_AREA)
        state = read(folder / f"state-{i:02d}.json")
        now, body = state["actual"], state.get("body")
        current = features(small)
        if prev is not None:
            op, m = read(folder / f"choice-{i - 1:02d}.json")["actor"]["action"].split()
            if op not in TRANSLATIONS:
                raise ValueError("expected translation-only trajectory")
            delta = np.subtract(now[:3], prior[:3])
            info = {"frame": i, "command": op + " " + m, "depth": None, "matched": None}
            choice = folder / f"choice-{i:02d}.json"
            if choice.is_file():
                obs = read(choice)["actor"]["observation"]
                roi = region(obs)
                if roi:
                    baseline = goal((0, 0, 0, 0), op, float(m))[:3]
                    info["depth"] = estimate(prev, img, roi[:2], baseline, pitch, hfov)
            if np.linalg.norm(delta) > 0.5:
                match = matches(old, current, small.shape)
                if match is not None:
                    a, b, fit = match
                    d = error(
                        a,
                        b,
                        basis(prior[3], pitch),
                        basis(now[3], pitch),
                        delta,
                        w // 2,
                        h // 2,
                        hfov,
                    )
                    info["matched"] = {
                        "pairs": len(a),
                        "fit_px": round(fit, 3),
                        "fixed_error_px": round(float(np.median(d)), 3),
                        "within_3px": int(np.sum(d <= 3)),
                    }
                    if old_body is not None and body is not None:
                        corrected = error(
                            a,
                            b,
                            mounted(old_body, pitch),
                            mounted(body, pitch),
                            delta,
                            w // 2,
                            h // 2,
                            hfov,
                        )
                        info["matched"]["body_error_px"] = round(
                            float(np.median(corrected)), 3
                        )
            out.append(info)
        old, prev, prior, old_body = current, img, now, body
    return {"run": folder.name, "episode": trial["episode"], "transitions": out}


def settle_series(folder):
    """Pair each exposure with the last completed hover frame before that move."""
    outcome = read(folder / "outcome.json")
    plan = read(folder / "plan.json")
    if plan.get("kind") != "development_camera_probe":
        raise ValueError("unsupported probe")
    rec = [read(path) for path in sorted(folder.glob("sample-*.json"))]
    if not rec or len(rec) > 1 + len(plan["wait_s"]) * len(plan["moves"]):
        raise ValueError("unexpected measurement count")

    def extract(j):
        gray = cv.imread(str(folder / f"eye-{j:02d}.jpg"), 0)
        if gray is None or gray.shape != (1080, 1920):
            raise ValueError("missing probe image")
        return features(cv.resize(gray, (960, 540), interpolation=cv.INTER_AREA))

    def rotation(sample, mode):
        if mode == "body":
            return mounted(sample["body"], -45)
        if mode == "measured":
            return basis(**sample["camera"])
        return basis(sample["body"]["yaw"], -45)

    base = rec[0]
    previous = extract(0)
    samples = []
    delays = plan["wait_s"]
    if outcome["complete"] and len(rec) != 1 + len(delays) * len(plan["moves"]):
        raise ValueError("incomplete successful probe")
    for i, s in enumerate(rec[1:], 1):
        group, k = divmod(i - 1, len(delays))
        if (s["step"], s["move"], s["wait_s"]) != (i, group + 1, delays[k]):
            raise ValueError("out of order probe")
        item = {
            "index": i,
            "action": plan["moves"][group],
            "wait_s": s["wait_s"],
            "pitch_error_deg": round(abs(s["camera"]["pitch"] + 45), 4),
            "roll_deg": round(s["camera"]["roll"], 4),
            "delta_position_m": round(math.dist(base["position"], s["position"]), 4),
        }
        current = extract(i)
        match = matches(previous, current, (540, 960))
        if match is not None:
            a, b, fit = match
            item.update(pairs=len(a), fit_px=round(fit, 4))
            for mode in ("fixed", "measured", "body"):
                d = error(
                    a,
                    b,
                    rotation(base, mode),
                    rotation(s, mode),
                    np.subtract(s["camera_position"], base["camera_position"])
                    if mode == "measured"
                    else np.subtract(s["position"], base["position"]),
                    960,
                    540,
                    90,
                )
                item[mode + "_px"] = round(float(np.median(d)), 4)
        samples.append(item)
        if k == len(delays) - 1:
            base = s
            previous = current
    return {"outcome": outcome, "samples": samples}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folders", type=Path, nargs="+")
    args = p.parse_args()
    cv.setNumThreads(1)
    cv.setRNGSeed(0)
    print(
        json.dumps(
            [replay(folder) for folder in args.folders], indent=2, allow_nan=False
        )
    )
