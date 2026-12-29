"""Offline diagnostics for isolated PX4 1.13.2 SITL / Gazebo circuit trials."""

import argparse
import json
from pathlib import Path

import numpy as np


def first_stop(t, speed):
    """First stationary sample after motion. Startup and incomplete laps are excluded."""
    if (
        not np.all(np.isfinite(speed))
        or not np.all(np.isfinite(t))
        or not np.all(np.diff(t) > 0)
    ):
        raise ValueError("invalid platform timeline")
    moving = np.flatnonzero(speed > 0.04)
    if not moving.size:
        raise ValueError("missing moving platform")
    stop = np.flatnonzero((t > t[moving[0]]) & (speed < 0.001))
    if not stop.size:
        raise ValueError("no observed stop")
    return float(t[stop[0]])


def accel_window(t, mag, lo, hi):
    idx = (lo <= t) & (t < hi)
    v = mag[idx]
    times = t[idx]
    # A sparse default ULog cannot establish whether preflight would pass.
    gaps = np.diff(np.r_[lo, times, hi])
    complete = (
        len(v) >= (hi - lo) * 200
        and np.all(np.isfinite(v))
        and np.all(np.diff(times) > 0)
        and gaps.max() <= 0.012001
    )
    if not complete:
        return {"n": len(v), "complete": False}
    # Same strict interval as the bundled 1.13.2 accelerometerCheck.cpp.
    # This count is a diagnostic, not a substitute for actual arming results.
    outside = (v <= 4.0) | (v >= 15.0)
    return dict(
        n=len(v),
        complete=True,
        min=round(float(v.min()), 4),
        max=round(float(v.max()), 4),
        sd=round(float(v.std()), 4),
        out_of_range=int(outside.sum()),
    )


def contact_window(rows, lo, hi):
    x = rows[(rows["t"] >= lo) & (rows["t"] < hi)]
    if (
        len(x) < (hi - lo) * 240
        or not np.all(np.diff(x["t"]) > 0)
        or np.diff(np.r_[lo, x["t"], hi]).max() > 0.012001
        or not all(np.isfinite(x[k]).all() for k in ("points", "force_z_N", "depth_m"))
    ):
        return {"n": len(x), "complete": False}
    return dict(
        n=len(x),
        complete=True,
        points=[int(x["points"].min()), int(x["points"].max())],
        force_sd_N=round(float(x["force_z_N"].std()), 5),
        depth_max_mm=round(float(x["depth_m"].max()) * 1000, 5),
    )


def load(folder):
    from pyulog import ULog

    files = list(folder.glob("*.ulg"))
    if len(files) != 1:
        raise ValueError("expected one continuous --trace-deck ULog")
    rows = np.genfromtxt(folder / "deck-contact.csv", names=True, delimiter=",")
    stop = first_stop(rows["t"], rows["cart_mps"])
    log = ULog(
        str(files[0]),
        message_name_filter_list=[
            "sensor_accel",
            "actuator_armed",
            "vehicle_command",
            "vehicle_command_ack",
        ],
    )
    sensors = {}
    for d in log.data_list:
        if d.name == "sensor_accel":
            t = d.data["timestamp_sample"].astype(float) / 1e6
            mag = np.linalg.norm([d.data[c] for c in "xyz"], axis=0)
            sensors[str(d.multi_id)] = (t, mag)
    if not sensors:
        raise ValueError("no raw accelerometer samples")
    return rows, stop, log, sensors


def analyze(folder):
    rows, stop, log, sensors = load(folder)
    task = json.loads((folder / "request.json").read_text())
    result = json.loads((folder / "result.json").read_text())
    audit = json.loads((folder / "audit.json").read_text())
    armed = log.get_dataset("actuator_armed").data
    state = armed["armed"].astype(bool)
    transitions = np.flatnonzero(np.diff(state)) + 1
    edges = [[float(armed["timestamp"][i]) / 1e6, bool(state[i])] for i in transitions]
    acks = []
    for d in log.data_list:
        if d.name == "vehicle_command_ack":
            data = d.data
            for i in np.flatnonzero(data["command"] == 400):
                t = float(data["timestamp"][i]) / 1e6
                if t >= stop:
                    acks.append([round(t - stop, 4), int(data["result"][i])])
    warnings = (
        (folder / "px4.log")
        .read_text(errors="replace")
        .count("Preflight Fail: Accel Range")
    )
    summary = dict(
        id=folder.name,
        profile=task.get("deck_trace", "stock"),
        speed=task["speed"],
        model=result["model"],
        passed=audit["passed"],
        reason=audit.get("reason"),
        stop_s=stop,
        armed=edges,
        arm_disarm_acks_after_stop=acks,
        accel_warnings=warnings,
        ulog_dropouts=len(log.dropouts),
        windows={},
    )
    windows = [
        ("moving", -2.0, -0.2),
        ("braking", -0.08, 0.18),
        ("parked", 0.3, 2.1),
    ]
    # 400 is the common arm/disarm command. An ACK alone does not identify
    # direction or prove which sample the commander used.
    if acks:
        offset = acks[0][0]
        windows.append(("before_ack", round(offset - 0.2, 6), offset))
    for key, a, b in windows:
        # PX4 timestamps have microsecond precision. Avoid including the last
        # sample of a half-open window due to binary floating-point addition.
        lo, hi = round(stop + a, 6), round(stop + b, 6)
        stamps = armed["timestamp"].astype(float) / 1e6
        prior = np.flatnonzero(stamps <= lo)
        disarmed = bool(
            prior.size
            and stamps[-1] >= hi
            and not state[prior[-1]]
            and not np.any(state[(stamps > lo) & (stamps < hi)])
        )
        summary["windows"][key] = dict(
            relative_s=[a, b],
            disarmed=disarmed,
            contact=contact_window(rows, lo, hi),
            accel_mps2={
                k: accel_window(t, mag, lo, hi) for k, (t, mag) in sensors.items()
            },
        )
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    print(
        json.dumps([analyze(folder) for folder in args.runs], indent=2, allow_nan=False)
    )
