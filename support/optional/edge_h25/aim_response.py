"""Exploratory replay of local motion, without simulator truth or extrapolating past a receipt.

Only changes from the logged command drive a delayed linear response model.
Unmeasured disturbances are held constant. This cannot certify spot coverage.
"""

import argparse
import json
import math
from pathlib import Path
import numpy as np

from aim_control import Approach


def local_series(rows):
    if any("aim_control" in r for r in rows):
        raise ValueError("need classic reference windows")
    goal = rows[0]["target"][:2]
    nav = [r["lio"] for r in rows]
    if any(
        r["target"][:2] != goal or r["lio"]["source"] != "point_lio" or "pose_gap" in r
        for r in rows
    ):
        raise ValueError("changed reference, navigation source or reset")
    t = np.array([v["t"] for v in nav], float)
    gaps = np.diff(np.rint(t * 1_000_000_000))
    if len(t) < 16 or not np.all((gaps > 0) & (gaps <= 100_000_000)):
        raise ValueError("incomplete local trajectory")
    error = goal - np.array([v["xyz"][:2] for v in nav])
    vel = np.array([v["vel"][:2] for v in nav])
    trim = np.zeros_like(error)
    for i, r in enumerate(rows):
        if "trim" in r:
            trim[i] = r["trim"]
        elif i:
            trim[i] = trim[i - 1]
    cmd = np.clip(2 * (error + trim) - 0.51 * vel, -0.58, 0.58)
    if not all(np.all(np.isfinite(x)) for x in (cmd, error, vel)):
        raise ValueError("nonfinite reference")
    label = rows[0]["label"]
    return (
        t,
        error,
        vel,
        cmd,
        np.array(goal),
        (0.5 * int(label[1]), 0.5 * int(label[3])),
    )


def fit(series):
    scores = []
    for delay in range(9):
        X = []
        Y = []
        for t, e, v, u, _, _ in series:
            # Average acceleration over five intervals. Remove the unknown
            # constant offset independently along each axis of each approach.
            end = len(t) - 5
            dv = (v[14:] - v[9:end]) / (t[14:] - t[9:end])[:, None]
            inp = sum(u[9 + i - delay : end + i - delay] for i in range(5)) / 5
            state = sum(v[9 + i : end + i] for i in range(5)) / 5
            a = np.stack([inp, state], axis=-1)
            X.extend((a - a.mean(axis=0)).reshape(-1, 2))
            Y.extend((dv - dv.mean(axis=0)).ravel())
        pars, _, rank, _ = np.linalg.lstsq(X, Y, rcond=None)
        if rank != 2:
            raise ValueError("insufficient motion to identify response")
        rms = np.sqrt(np.mean((np.array(X) @ pars - Y) ** 2))
        scores.append(
            dict(
                lag_frames=delay,
                command=round(float(pars[0]), 5),
                drag=round(float(-pars[1]), 5),
                rms=round(float(rms), 7),
            )
        )
    return min(scores, key=lambda x: x["rms"])


def simulate(data, *, delay=4, compensate=True, classic=False):
    t, e, v, u, goal, center = data
    a = Approach(compensate=compensate)
    dv = np.zeros(2)
    dx = np.zeros(2)
    last = u[0]
    changes = []
    entered = None
    start = None
    for i, now in enumerate(t):
        dt = t[i] - t[i - 1] if i else 0.0
        inp = changes[i - 1 - delay] if i > delay else 0.0
        acc = 1.9 * inp - 1.8 * dv
        dx += dt * (dv + 0.5 * dt * acc)
        dv += dt * acc
        error = e[i] - dx
        speed = v[i] + dv
        if not classic:
            offset = a.steer(now, goal, goal - error, speed, last, center)
            last = np.clip(2 * (error + offset) - 0.51 * speed, -0.58, 0.58)
        else:
            last = u[i]
        changes.append(last - u[i])
        inside = math.hypot(*error) <= 0.009
        if inside and entered is None:
            entered = round(math.hypot(*speed) * 1000, 3)
        if inside and math.hypot(*speed) <= 0.05:
            if start is None:
                start = now
            if round(now * 1_000_000_000) - round(start * 1_000_000_000) >= 120_000_000:
                return entered, True
        else:
            start = None
    return entered, False


def compare(data, **kwargs):
    pairs = [simulate(row, **kwargs) for row in data]
    speeds = [v for v, _ in pairs if v is not None]
    return dict(
        windows=len(pairs),
        entered=len(speeds),
        entered_p90_mm_s=round(float(np.percentile(speeds, 90)), 2) if speeds else None,
        dwell_before_record_ends=sum(1 for _, passed in pairs if passed),
    )


def run(fixtures):
    if len(fixtures) < 2:
        raise ValueError("need multiple archived flights")

    def group(sources):
        data = [local_series(w["rows"]) for f in sources for w in f["windows"]]
        return dict(
            runs=[f["run"] for f in sources],
            fit=fit(data),
            observed=compare(data, classic=True),
            damped=compare(data),
            damping_only=compare(data, compensate=False),
            lag_three=compare(data, delay=3),
            lag_five=compare(data, delay=5),
        )

    return dict(earlier=group(fixtures[:-1]), latest=group(fixtures[-1:]))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("sources", type=Path, nargs="+")
    print(
        json.dumps(
            run([json.loads(path.read_text()) for path in p.parse_args().sources]),
            allow_nan=False,
            indent=2,
        )
    )
