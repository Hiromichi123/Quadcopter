"""AGX on-airframe preparation. No vehicle command transport."""

import argparse
import datetime as dt
import fcntl
import json
import math
import os
import shutil
import signal
import subprocess
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix

from equipment import camera, config_issues, doctor, fcu, link_status

ROOT = Path.home() / "quad-bench"
HERE = Path(__file__).resolve().parent
PROFILE = ROOT / "board.json"


def paths():
    livox = Path(get_package_prefix("livox_ros_driver2"))
    lio = Path(get_package_prefix("point_lio"))
    return {
        "livox": livox / "lib/livox_ros_driver2/livox_ros_driver2_node",
        "livox_json": livox / "share/livox_ros_driver2/config/MID360_config.json",
        "mapping": lio / "lib/point_lio/pointlio_mapping",
        "mapping_yaml": lio / "share/point_lio/config/mid360.yaml",
        **{k: ROOT / "build/bench" / k for k in ("fixture", "preview_bridge", "heartbeat")},
    }


def load_config():
    if not PROFILE.exists():
        with PROFILE.open("x") as f:
            f.write((HERE / "board.json").read_text())
    cfg = json.loads(PROFILE.read_text())
    if cfg.keys() != json.loads((HERE / "board.json").read_text()).keys():
        raise ValueError("board.json keys differ from template")
    arm = cfg["base_to_imu_m"]
    if arm is not None:
        if (
            not isinstance(arm, list)
            or len(arm) != 3
            or not all(type(v) in (float, int) and math.isfinite(v) and abs(v) < 1 for v in arm)
        ):
            raise ValueError("invalid base_to_imu_m")
        cfg["base_to_imu_m"] = list(map(float, arm))
    return cfg


def run(args, cfg, files, out):
    if args.action == "doctor":
        return doctor(cfg, files)
    if args.action == "fcu":
        return fcu(cfg, files)
    if args.action == "camera":
        return camera(cfg, out, args.collect)
    if args.action == "calibrate":
        from intrinsics import calibrate

        return calibrate(
            cfg, out, Path(os.environ["BENCH_CALLER_DIR"]) / args.folder, args.grid, args.square_mm
        )
    import lidar

    if args.action == "lidar":
        issues = config_issues(cfg, files)
        if issues:
            return {"issues": issues}
        if not link_status(cfg)["seen"]:
            raise RuntimeError("check MID-360 IP, Ethernet and power before starting Livox")
    if (
        subprocess.run(
            ["pgrep", "-fx", "(.*/)?(livox_ros_driver2_node|pointlio_mapping)( .*)?"],
            stdout=subprocess.DEVNULL,
        ).returncode
        != 1
    ):
        raise RuntimeError("sensor or mapping already running")
    # This installed Point-LIO opens three fixed diagnostic files on startup.
    for name in ("pos_log.txt", "mat_out.txt", "imu_pbp.txt"):
        log = Path.home() / "utils/slam/Point-LIO/Log" / name
        if log.exists() and log.stat().st_size:
            shutil.copy2(log, out / ("previous-" + name))
    for name in ("livox_json", "mapping_yaml"):
        shutil.copyfile(files[name], out / files[name].name)
    if args.bag and shutil.disk_usage(out).free < 3 * 1024**3:
        raise RuntimeError("need at least 3 GiB free for recording")
    return lidar.run(out, cfg, files, args.action == "selftest", args.seconds, args.bag)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    s = p.add_subparsers(dest="action", required=True)
    s.add_parser("doctor", help="inventory only, never opens camera or serial")
    cal = s.add_parser("calibrate", help="offline pinhole calibration from camera-*.png")
    cal.add_argument("folder", type=Path)
    cal.add_argument("--grid", type=int, nargs=2, required=True, metavar=("COLS", "ROWS"))
    cal.add_argument("--square-mm", type=float, required=True)
    for name in ("selftest", "lidar", "camera", "fcu"):
        sp = s.add_parser(name)
        if name != "selftest":
            sp.add_argument("--props-removed", required=True, action="store_true")
        if name == "camera":
            sp.add_argument("--collect", action="store_true", help="collect 30 calibration images")
        if name in ("selftest", "lidar"):
            sp.add_argument("--seconds", type=int, default=10 if name == "selftest" else 30)
            sp.add_argument("--bag", action="store_true")
    args = p.parse_args()
    if not 5 <= getattr(args, "seconds", 10) <= 120:
        p.error("duration must be 5..120 seconds")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    stamp = dt.datetime.now().astimezone().strftime("%Y%m%d-%H%M%S-%f")
    out = ROOT / "runs" / (stamp + "-" + args.action)
    out.mkdir()
    print(out)
    report = dict(
        action=args.action,
        flight_enabled=False,
        hardware_verified=False,
        domain=os.environ["ROS_DOMAIN_ID"],
        issues=[],
    )
    try:
        with (ROOT / "active.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            cfg = load_config()
            (out / "board.json").write_text(json.dumps(cfg, indent=2))
            report.update(run(args, cfg, paths(), out))
    except (Exception, KeyboardInterrupt) as exc:
        report["issues"].append(f"{type(exc).__name__}: {exc}")
    report["status"] = "BLOCKED" if report["issues"] else "PASS"
    text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)
    (out / "report.json").write_text(text + "\n")
    print(text)
    return 2 if report["issues"] else 0


if __name__ == "__main__":
    sys.exit(main())
