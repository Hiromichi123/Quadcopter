"""Offline comparison only. No fit of yaw, scale or translation to the reference trajectory."""

import json
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog


def describe(x):
    a = np.asarray(x)
    return {
        k: round(float(v), 5)
        for k, v in zip(
            ("rms", "median", "p95", "peak"),
            (
                np.sqrt(np.mean(a**2)),
                np.median(np.abs(a)),
                np.percentile(np.abs(a), 95),
                np.max(np.abs(a)),
            ),
        )
    }


def at(ts, values, t):
    return values[np.maximum(0, np.searchsorted(ts, t, side="right") - 1)]


def px4(folder):
    log = ULog(
        str(next(folder.glob("*.ulg"))),
        message_name_filter_list=[
            "vehicle_status",
            "estimator_selector_status",
            "estimator_status_flags",
            "vehicle_visual_odometry",
        ],
    )
    status = log.get_dataset("vehicle_status").data
    selection = log.get_dataset("estimator_selector_status").data
    armed = status["timestamp"][status["arming_state"] == 2]
    outputs = log.get_dataset("vehicle_visual_odometry").data["timestamp"]
    begin = armed[0] if len(armed) else outputs[0] + 2000000
    end = armed[-1] if len(armed) else outputs[-1]
    t = np.arange(begin, end, 20000, dtype="int64")
    if not len(t):
        raise RuntimeError("missing flight interval")
    ids = at(selection["timestamp"], selection["primary_instance"], t)
    flags = {}
    for k in ("cs_ev_pos", "cs_ev_hgt", "cs_ev_yaw", "cs_gps", "cs_baro_hgt"):
        flag = np.zeros(len(ids), dtype=bool)
        for i in np.unique(ids):
            d = log.get_dataset("estimator_status_flags", int(i)).data
            mask = ids == i
            if d["timestamp"][0] > t[mask][0]:
                raise RuntimeError("missing estimator flags")
            flag[mask] = at(d["timestamp"], d[k], t[mask])
        flags[k] = round(float(flag.mean()), 6)
    return dict(
        config={
            k: log.initial_parameters[k]
            for k in ("EKF2_AID_MASK", "EKF2_HGT_MODE", "EKF2_EV_DELAY")
        },
        armed_samples=len(armed),
        vision_hz=round((len(outputs) - 1) * 1e6 / float(outputs[-1] - outputs[0]), 2),
        estimator_ids=np.unique(ids).tolist(),
        active_fraction=flags,
        failsafe_armed=bool(np.any(status["failsafe"][status["arming_state"] == 2])),
        final_disarmed=bool(status["arming_state"][-1] == 1),
    )


def evaluate(folder):
    records = [
        json.loads(s) for s in (folder / "ground.jsonl").read_text().splitlines()
    ]
    valid = [v for v in records if v.get("lio")]
    if not valid:
        raise ValueError("no LIO feedback")

    def array(k):
        return np.array([v[k] for v in valid])

    def nav(k):
        return np.array([v["lio"][k] for v in valid])

    delta = nav("xyz") - array("xyz")
    # Report the application-time error, including latency. A second metric
    # interpolates reference positions at the IMU-propagation timestamps.
    inside = (nav("t") >= array("t")[0]) & (nav("t") <= array("t")[-1])
    ref = np.stack(
        [np.interp(nav("t")[inside], array("t"), v) for v in array("xyz").T], axis=1
    )
    angles = np.angle(np.exp(1j * (nav("rpy") - array("rpy"))))
    moving = np.linalg.norm(array("vel"), axis=1) > 0.15
    distance = np.linalg.norm(delta, axis=1)
    return dict(
        samples=len(valid),
        missing=len(records) - len(valid),
        position_cm=describe(distance * 100),
        moving_cm=describe(distance[moving] * 100) if moving.any() else None,
        time_aligned_cm=describe(
            np.linalg.norm(nav("xyz")[inside] - ref, axis=1) * 100
        ),
        horizontal_cm=describe(np.linalg.norm(delta[:, :2], axis=1) * 100),
        vertical_cm=describe(delta[:, 2] * 100),
        yaw_deg=describe(np.rad2deg(angles[:, 2])),
        sensor_delay_ms=describe((array("t") - nav("t")) * 1000),
        correction_age_ms=describe((array("t") - nav("correction")) * 1000),
        final_offset_cm=(100 * delta[-1]).round(3).tolist(),
        px4=px4(folder),
    )


if __name__ == "__main__":
    print(json.dumps(evaluate(Path(sys.argv[1])), indent=2))
