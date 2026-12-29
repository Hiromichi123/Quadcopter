"""Read-only H25 SITL ULog cross-check. Never infer one receipt per control tick."""

import argparse
import json
import math
from pathlib import Path
from bisect import bisect_left

from audit_station import audit, load_rows

TOPICS = (
    "vehicle_local_position_groundtruth",
    "offboard_control_mode",
    "trajectory_setpoint",
    "vehicle_control_mode",
    "vehicle_status",
)


def local_motion(points, ground):
    """Check timing and relative displacement, allowing different map origins."""
    times = [int(v) for v in ground["timestamp"]]
    if not times or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("invalid PX4 simulation timestamps")
    errors = []
    positions = []
    for row in points:
        stamp = round(row["t"] * 1e6)
        i = bisect_left(times, stamp)
        j = min(
            [k for k in (i - 1, i) if 0 <= k < len(times)],
            key=lambda k: abs(times[k] - stamp),
        )
        errors.append(abs(times[j] - stamp))
        # NED to horizontal ENU; no use of this data in the control loop.
        positions.append((float(ground["y"][j]), float(ground["x"][j])))
    if max(errors) > 12000:
        raise ValueError("missing corresponding PX4 truth samples")

    def relative(a, b):
        return (a[0] - b[0], a[1] - b[1])

    residuals = [
        math.dist(relative(p, positions[0]), relative(r["xyz"], points[0]["xyz"]))
        for p, r in zip(positions, points)
    ]
    if not all(math.isfinite(x) for x in residuals):
        raise ValueError("inconsistent PX4 and simulated displacement")
    return dict(
        matched=len(points),
        within_limit=max(residuals) <= 0.040,
        max_float32_step_mm=round(
            1000
            * max(
                (2.0 ** (math.frexp(abs(x))[1] - 24) if x else 0.0)
                for pair in positions
                for x in pair
            ),
            6,
        ),
        max_time_difference_ms=max(errors) / 1000,
        max_relative_error_mm=round(1000 * max(residuals), 2),
        displacement_m=round(math.dist(positions[0], positions[-1]), 5),
    )


def aligned_truth(points, ground):
    trace = local_motion(points, ground)
    if not trace["within_limit"] or trace["max_float32_step_mm"] > 40:
        raise ValueError("inconsistent PX4 and simulated displacement")
    return trace


def global_motion(points, stream):
    """Low-rate diagnostic only. Never replace or promote a failed local check."""
    times = [round(r["t"] * 1e6) for r in points]
    xy = []
    ll = []
    stamps = []
    max_interval = 0
    for i, time_us in enumerate(stream["timestamp"]):
        t = int(time_us)
        if t < times[0] or t > times[-1]:
            continue
        j = max(1, bisect_left(times, t))
        dt = times[j] - times[j - 1]
        if not 0 < dt <= 100000:
            raise ValueError("cannot interpolate across missing simulator samples")
        max_interval = max(max_interval, dt)
        fraction = (t - times[j - 1]) / dt
        xy.append(
            [
                a + fraction * (b - a)
                for a, b in zip(points[j - 1]["xyz"][:2], points[j]["xyz"][:2])
            ]
        )
        ll.append((float(stream["lat"][i]), float(stream["lon"][i])))
        stamps.append(t)
    if (
        len(stamps) < 2
        or any(not 0 < b - a <= 120000 for a, b in zip(stamps, stamps[1:]))
        or stamps[0] - times[0] > 120000
        or times[-1] - stamps[-1] > 120000
    ):
        raise ValueError("missing global simulator samples")
    lat0, lon0 = ll[0]
    residuals = []
    for (lat, lon), (x, y) in zip(ll, xy):
        east = 6371000 * math.radians(lon - lon0) * math.cos(math.radians(lat0))
        north = 6371000 * math.radians(lat - lat0)
        residuals.append(math.hypot(east - (x - xy[0][0]), north - (y - xy[0][1])))
    if not all(math.isfinite(z) for z in residuals):
        raise ValueError("invalid global simulator samples")
    return dict(
        samples=len(ll),
        max_interp_span_ms=max_interval / 1000,
        max_relative_error_mm=round(1000 * max(residuals), 2),
    )


def examine(points, topics, *, report_aim=False):
    if len(points) < 2 or any(
        a["seq"] + 1 != b["seq"] or a["t"] >= b["t"] for a, b in zip(points, points[1:])
    ):
        raise ValueError("need advancing consecutive control samples")
    start, end = [round(r["t"] * 1e6) for r in (points[0], points[-1])]
    trace = (local_motion if report_aim else aligned_truth)(points, topics[TOPICS[0]])

    def select(name, fields):
        stream = topics[name]
        idx = [i for i, t in enumerate(stream["timestamp"]) if start <= int(t) <= end]
        if not idx:
            raise ValueError("no ULog samples in interval for " + name)
        rows = []
        for i in idx:
            values = [float(stream[f][i]) for f in fields]
            if not all(map(math.isfinite, values)):
                raise ValueError("invalid ULog sample in " + name)
            time_us = int(stream["timestamp"][i])
            if rows and time_us <= rows[-1]["time_us"]:
                raise ValueError("unordered ULog samples")
            rows.append(dict(time_us=time_us, **dict(zip(fields, values))))
        return rows

    modes = select("offboard_control_mode", ["velocity"])
    targets = select("trajectory_setpoint", ["vx", "vy", "vz"])
    control = select(
        "vehicle_control_mode",
        [
            "flag_armed",
            "flag_control_velocity_enabled",
            "flag_control_offboard_enabled",
        ],
    )
    status = select("vehicle_status", ["failsafe"])
    return dict(
        first=points[0]["seq"],
        last=points[-1]["seq"],
        sim_us=[start, end],
        relative_motion=trace,
        logged_modes_ok=all(r["velocity"] == 1 for r in modes)
        and all(r["failsafe"] == 0 for r in status)
        and all(r[f] == 1 for r in control for f in r if f.startswith("flag_")),
        offboard_control_mode=modes,
        trajectory_setpoint=targets,
        vehicle_control_mode=control,
        vehicle_status=status,
    )


def verify(folder):
    from pyulog import ULog

    checks = audit(folder)
    if len(checks["pauses"]) != 1:
        raise ValueError("expected a verified station pause")
    (event,) = [e for e in load_rows(folder / "station.jsonl") if "pause_ns" in e]
    points = [
        s
        for s in load_rows(folder / "ground.jsonl")
        if "setpoint_ns" in s
        and event["pause_ns"]
        <= s["sample_ns"]
        <= s["setpoint_ns"]
        <= event["resume_ns"]
    ]
    (path,) = folder.glob("*.ulg")
    ulog = ULog(str(path), message_name_filter_list=list(TOPICS))
    topics = {topic: ulog.get_dataset(topic).data for topic in TOPICS}
    return dict(
        run=folder.name,
        ulog=path.name,
        dropouts=len(ulog.dropouts),
        **examine(points, topics),
    )


def aim_groups(log):
    """Keep target identities separate, including two animals in the same cell."""
    groups = {}
    for row in log:
        tag = row.get("target_id")
        if not tag:
            continue
        rows = groups.setdefault(tag, [])
        if (
            row["phase"] != "aim"
            or not row["armed"]
            or row["mode"] != 6
            or "setpoint_ns" not in row
            or (
                rows
                and (
                    rows[-1]["seq"] + 1 != row["seq"]
                    or rows[-1]["label"] != row["label"]
                    or "indication" in rows[-1]
                )
            )
        ):
            raise ValueError("broken target interval " + tag)
        rows.append(row)
    if not groups or any(
        v[-1].get("indication") not in ("settled", "expired") for v in groups.values()
    ):
        raise ValueError("missing terminal receipt")
    return groups


def verify_aims(folder):
    from pyulog import ULog

    groups = aim_groups(load_rows(folder / "ground.jsonl"))
    (path,) = folder.glob("*.ulg")
    optional = "vehicle_global_position_groundtruth"
    ulog = ULog(str(path), message_name_filter_list=[*TOPICS, optional])
    topics = {topic: ulog.get_dataset(topic).data for topic in TOPICS}
    stream = next((ds.data for ds in ulog.data_list if ds.name == optional), None)
    local = topics[TOPICS[0]]
    refs = sorted(
        {
            (float(lat), float(lon), float(alt))
            for lat, lon, alt in zip(
                local["ref_lat"], local["ref_lon"], local["ref_alt"]
            )
        }
    )
    targets = []
    for tag, rows in groups.items():
        result = examine(rows, topics, report_aim=True)
        motion = result["relative_motion"]
        ok = (
            motion["within_limit"]
            and motion["max_float32_step_mm"] <= 40
            and result["logged_modes_ok"]
        )
        other = None
        if stream is not None:
            try:
                other = global_motion(rows, stream)
            except ValueError as err:
                other = dict(error=str(err))
        targets.append(
            dict(
                id=tag,
                cell=rows[0]["label"],
                receipt=rows[-1]["indication"],
                local_check=ok,
                global_diagnostic=other,
                **result,
            )
        )
    return dict(
        run=folder.name,
        ulog=path.name,
        dropouts=len(ulog.dropouts),
        reference=refs,
        targets=targets,
        passed=not ulog.dropouts and all(t["local_check"] for t in targets),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument(
        "--aim",
        action="store_true",
        help="Check every target interval instead of the station pause.",
    )
    args = parser.parse_args()
    output = (verify_aims if args.aim else verify)(args.run)
    print(json.dumps(output, allow_nan=False, indent=2))
    if args.aim and not output["passed"]:
        raise SystemExit(2)
