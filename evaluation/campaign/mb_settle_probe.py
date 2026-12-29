"""Short private MissionBench camera timing diagnostic on development scene 0 only.

Do not call a model or write a held-out result. This is a reproduction of the
first four previously completed relative moves, sampling several hover delays.
"""

import argparse
import fcntl
import json
import math
import signal
import subprocess
import time
from pathlib import Path
from urllib.request import urlopen

import batch
import mb_resource
from mb_run import connect, interrupted, launch, observe, pose, warmup, write
from missionbench import catalog
from relative import command, goal

ACTIONS = ("move_forward 3",) * 3 + ("move_down 1.5",)
DELAYS = (0.4, 1.2, 2.0)


def require_idle(root):
    if (root / "STOP").exists():
        raise InterruptedError("STOP")
    s = batch.request()
    if s["profile"] != "local" or batch.active(s):
        raise RuntimeError("workbench busy")
    with urlopen("http://127.0.0.1:18771/api/gazebo/status", timeout=3) as r:
        if json.load(r):
            raise RuntimeError("Gazebo present")
    if (
        subprocess.run(
            ["pgrep", "-x", "Blocks|gzserver|px4|rsync"],
            stdout=subprocess.DEVNULL,
            check=False,
        ).returncode
        != 1
    ):
        raise RuntimeError("other process")
    util, free = map(
        int,
        subprocess.check_output(
            [
                "nvidia-smi",
                "-i",
                "0",
                "--query-gpu=utilization.gpu,memory.free",
                "--format=csv,noheader,nounits",
            ],
            text=True,
        ).split(","),
    )
    if util > 10 or free < 8192:
        raise RuntimeError("busy graphics")
    cg = Path("/sys/fs/cgroup") / Path("/proc/self/cgroup").read_text().strip().split(
        "::"
    )[1].lstrip("/")
    if (
        not 0
        < int((cg / "memory.high").read_text())
        <= int((cg / "memory.max").read_text())
        <= 2600 * 1024**2
    ):
        raise RuntimeError("require private, limited user service")
    if mb_resource.preflight("NHEnv") < mb_resource.reserve() + 2600:
        raise RuntimeError("insufficient host reserve")


def snapshot(c, out, index, move, delay):
    # All queries happen with physics paused. No telemetry is sent to the actor.
    observe(c, out, index)
    import cosysairsim as sim

    body = c.simGetVehiclePose()
    camera = c.simGetCameraInfo("0")

    def rotation(q):
        roll, pitch, yaw = map(math.degrees, sim.quaternion_to_euler_angles(q))
        return {"pitch": pitch, "roll": roll, "yaw": yaw}

    def xyz(p):
        return [p.x_val, p.y_val, p.z_val]

    data = {
        "step": index,
        "move": move,
        "wait_s": delay,
        "time_ns": time.time_ns(),
        "body": rotation(body.orientation),
        "position": xyz(body.position),
        "camera": rotation(camera.pose.orientation),
        "camera_position": xyz(camera.pose.position),
        "fov": camera.fov,
    }
    write(out / f"sample-{index:02d}.json", data)
    print(index, move, delay, data["camera"], flush=True)


def probe(args):
    root, out = args.root, args.output
    episode = catalog(root / "test_dataset.zip")[0]
    if episode.environment != "NHEnv" or episode.code != "5cfea642462f":
        raise ValueError("wrong development scene")
    require_idle(root)
    out.mkdir(parents=False, exist_ok=False)
    write(
        out / "plan.json",
        {
            "episode": episode.code,
            "kind": "development_camera_probe",
            "moves": ACTIONS,
            "wait_s": DELAYS,
        },
    )
    try:
        with launch(args.upstream, root, episode, out) as port:
            c = connect(args.upstream, port, episode)
            warmup(c, out, episode)
            old = c.simGetCollisionInfo().time_stamp
            snapshot(c, out, 0, 0, 0)
            i = 0
            for k, action in enumerate(ACTIONS, 1):
                if (root / "STOP").exists():
                    raise InterruptedError("STOP")
                op, n = command(episode.brief, action, ACTIONS[: k - 1])
                x, y, z, yaw = goal(pose(c), op, n)
                c.simPause(False)
                if op == "move_down":
                    c.moveToZAsync(
                        z, min(2.25, max(0.8, n * 0.65)), timeout_sec=20
                    ).join()
                else:
                    c.moveToPositionAsync(
                        x, y, z, min(2.25, max(0.6, n * 0.5)), timeout_sec=28
                    ).join()
                c.hoverAsync().join()
                last = 0
                for delay in DELAYS:
                    if (root / "STOP").exists():
                        raise InterruptedError("STOP")
                    if last:
                        c.simPause(False)
                    time.sleep(delay - last)
                    last = delay
                    c.simPause(True)
                    actual = pose(c)
                    if (
                        c.simGetCollisionInfo().time_stamp > old
                        or math.dist(actual[:3], (x, y, z)) > 1.5
                        or abs(math.remainder(actual[3] - yaw, 360)) > 9
                    ):
                        raise RuntimeError("motion guard")
                    i += 1
                    snapshot(c, out, i, k, delay)
    except Exception as exc:
        write(out / "outcome.json", {"complete": False, "error": str(exc)[:200]})
        raise
    write(
        out / "outcome.json",
        {"complete": True, "samples": i + 1, "official_score": None},
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("upstream", type=Path)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    params = parser.parse_args()
    for sig in [signal.SIGINT, signal.SIGTERM]:
        signal.signal(sig, interrupted)
    lock = Path.home() / "quad-sim" / "artifacts" / "flight"
    with (lock / "mb-batch.lock").open("a") as one, (lock / "lock").open("a") as two:
        for fh in (one, two):
            fcntl.flock(fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
        probe(params)
