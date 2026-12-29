"""Run paired isolated H25 flights from the same print and a staged AGX build."""

import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import batch

ROOT = Path(__file__).resolve().parents[2]
EDGE = ROOT / "support/optional/edge_h25"
ART = Path.home() / "quad-sim/artifacts"
CONFIG = Path.home() / ".config/quad-workbench/ssh_config"
FILES = (
    "events.jsonl",
    "journal.jsonl",
    "result.json",
    "targets.json",
    "cells.json",
    "panel.png",
    "route.json",
)


def check_idle():
    state = batch.request()
    if batch.active(state) or not batch.ready(state):
        raise RuntimeError("AGX model or flight resources changed")


def run_pair(
    folder,
    trial,
    control,
    modes=("first", "review"),
    drop_first=False,
    lio_test="off",
    slow_station=False,
    aim_profile="classic",
):
    if aim_profile not in ("classic", "damped", "interior") or (
        aim_profile != "classic" and (lio_test != "guard" or slow_station or drop_first)
    ):
        raise ValueError("aim comparison requires --lio-test guard without faults")
    if slow_station and (lio_test != "guard" or modes != ("first",) or drop_first):
        raise ValueError(
            "station delay requires --lio-test guard --mode first without other faults"
        )
    if lio_test not in ("off", "guard", "short", "long") or (
        lio_test != "off" and (drop_first or len(modes) != 1)
    ):
        raise ValueError(
            "run a single, isolated timing probe without detector interference"
        )
    if not re.fullmatch("survey[0-9]{19}", trial) or not control.is_socket():
        raise ValueError(
            "expected a staged AGX trial and existing paired admin connection"
        )
    image = folder / "habitat.png"
    truth = json.loads((folder / "draw.json").read_text())
    digest = hashlib.sha256(image.read_bytes()).hexdigest()
    if digest != truth["texture_sha256"]:
        raise ValueError("print and draw do not match")
    admin = ["ssh", "-T", "-F", str(CONFIG), "-S", str(control), "quad-agx"]
    subprocess.run(admin[:-1] + ["-O", "check", admin[-1]], check=True)
    with (ART / "flight/lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    out = folder.parent
    if (out / "STOP").exists():
        raise InterruptedError("STOP")
    with batch.model(True):
        for mode in modes:
            if (out / "STOP").exists():
                raise InterruptedError("STOP")
            check_idle()
            name = f"wb-sitl-{time.time_ns()}"
            print("begin", mode, name, flush=True)
            env = dict(
                os.environ,
                QUAD_H25_TEXTURE=str(image.resolve()),
                QUAD_H25_TRIAL=trial,
                QUAD_WORKBENCH_SSH=str(CONFIG),
                EDGE_CONTROL=str(control),
                QUAD_H25_MODEL="8b",
                QUAD_H25_POLICY="adaptive",
                H25_EMPTY_REVIEW=str(int(mode == "review")),
                H25_SITL_DROP=str(int(drop_first)),
                H25_SITL_RAM="1",
                H25_LIO_TEST=lio_test,
                H25_AIM_PROFILE=aim_profile,
                H25_SLOW_STATION=str(int(slow_station)),
                EDGE_TEST_POSE_GAP="0",
            )
            log = out / (mode + "-" + name + ".log")
            run = ART / "edge-h25" / name
            with (ART / "flight/lock").open("a") as lock, log.open("xb") as stream:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                check_idle()
                meta = dict(
                    trial=trial,
                    mode=mode,
                    texture_sha256=digest,
                    drop_first=drop_first,
                    temporary_storage="shm",
                    lio_test=lio_test,
                    slow_station=slow_station,
                    aim_profile=aim_profile,
                    navigation_transport="unix_datagram",
                    host_sha256={
                        script: hashlib.sha256((EDGE / script).read_bytes()).hexdigest()
                        for script in (
                            "link.py",
                            "sim.py",
                            "lio_channel.py",
                            "lio_recovery.py",
                            "field.json",
                            "station.py",
                            "station_io.py",
                            "routes.py",
                        )
                    },
                )
                # Record how to identify a partial run even if this process is stopped.
                (out / (name + ".json")).write_text(json.dumps(meta))
                try:
                    status = subprocess.run(
                        [sys.executable, str(EDGE / "link.py"), name],
                        env=env,
                        pass_fds=(lock.fileno(),),
                        stdout=stream,
                        stderr=subprocess.STDOUT,
                    )
                finally:
                    if run.is_dir():
                        (run / "experiment.json").write_text(json.dumps(meta))
            if run.exists():
                for file in FILES:
                    data = subprocess.run(
                        admin + ["cat", f"quad-edge/runs/{name}/{file}"],
                        capture_output=True,
                        timeout=25,
                    )
                    if data.returncode == 0:
                        (run / ("edge-" + file)).write_bytes(data.stdout)
                timing = run.with_name(name + "-host") / "lio-sent.csv"
                if timing.is_file():
                    (run / "lio-sent.csv").write_bytes(timing.read_bytes())
            status.check_returncode()
            if (
                json.loads((run / "survey/fixture.json").read_text())["texture_sha256"]
                != digest
            ):
                raise RuntimeError("incorrect Gazebo texture")
            result = json.loads((run / "edge-result.json").read_text())
            if result["status"] != "succeeded":
                raise RuntimeError("failed edge run")
            print("finished", mode, name, flush=True)
            batch.wait(lambda state: batch.ready(state) and not batch.active(state), 30)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("trial")
    parser.add_argument("control", type=Path)
    parser.add_argument("--mode", choices=["first", "review", "both"], default="both")
    parser.add_argument("--drop-first", action="store_true")
    parser.add_argument(
        "--lio-test", choices=("off", "guard", "short", "long"), default="off"
    )
    parser.add_argument(
        "--slow-station",
        action="store_true",
        help="pause one background redraw for 1100 ms after the last cell, isolated guard baseline only",
    )
    parser.add_argument(
        "--aim-profile", choices=("classic", "damped", "interior"), default="classic"
    )
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, batch.stop)
    run_pair(
        args.folder,
        args.trial,
        args.control,
        ("first", "review") if args.mode == "both" else (args.mode,),
        args.drop_first,
        args.lio_test,
        args.slow_station,
        args.aim_profile,
    )
