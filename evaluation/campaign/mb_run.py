"""Isolated smoke runner for public MissionBench environments. Local metrics, not official scores."""

import argparse
from contextlib import contextmanager
import fcntl
import importlib.util
import io
import json
import math
import os
from pathlib import Path
import socket
import signal
import hashlib
import subprocess
import sys
import mb_resource
import time
from urllib.request import urlopen

from PIL import Image, ImageStat
from missionbench import catalog
from relative import choose, command, goal, DONE


def write(path, doc):
    path.write_text(json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False))


@contextmanager
def launch(upstream, root, episode, out):
    if episode.environment not in {"NHEnv", "CityEnv", "ForestEnv"}:
        raise ValueError("unknown environment")
    exe = root / "envs" / episode.environment / "Blocks/Binaries/Linux/Blocks"
    if not exe.is_file():
        raise FileNotFoundError(exe)
    runtime = out / "home"
    settings = runtime / "Documents/AirSim/settings.json"
    settings.parent.mkdir(parents=True)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    cfg = json.loads((upstream / "configs/settings_multirotor.json").read_text())
    cfg.update(ApiServerPort=port, LocalHostIp="127.0.0.1", EnableRpc=True)
    write(settings, cfg)
    args = [
        str(exe),
        "-nosound",
        "-RenderOffscreen",
        "-unattended",
        "-nosplash",
        "-NoCrashDialog",
        "-graphicsadapter=0",
        "-settings=" + str(settings),
        "-UserDir=" + str(runtime / "user"),
    ]
    with (out / "scene.log").open("wb") as log:
        env = dict(
            os.environ,
            HOME=str(runtime),
            XDG_CONFIG_HOME=str(runtime / ".config"),
            XDG_CACHE_HOME=str(runtime / ".cache"),
        )
        mb_resource.preflight(episode.environment)
        proc = subprocess.Popen(
            [sys.executable, "-B", str(Path(mb_resource.__file__).resolve()), *args],
            env=env,
            cwd=exe.parent,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            with mb_resource.Watch(proc, out, root / "STOP"):
                end = time.monotonic() + 135
                while time.monotonic() < end:
                    if proc.poll() is not None:
                        raise RuntimeError(f"scene exited {proc.returncode}")
                    try:
                        with socket.create_connection(("127.0.0.1", port), timeout=0.5):
                            break
                    except OSError:
                        time.sleep(0.8)
                else:
                    raise TimeoutError("private simulator did not start")
                yield port
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5)


def connect(upstream, port, episode):
    import cosysairsim as sim

    spec = importlib.util.spec_from_file_location(
        "mbcompat", upstream / "simulator_interface/airsim_compat.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.patch_cosysairsim_msgpack(sim)
    c = sim.MultirotorClient(ip="127.0.0.1", port=port, timeout_value=35)
    if not c.ping():
        raise ConnectionError("cannot ping scene")
    # The RPC port may open before the render thread finishes the initial
    # scene load. Wait for two completed frames before enabling SimpleFlight.
    for _ in range(2):
        if not c.simGetImage("0", sim.ImageType.Scene):
            raise ValueError("renderer not ready")
    c.enableApiControl(True)
    c.armDisarm(True)
    c.takeoffAsync(timeout_sec=12).join()
    x, y, z, yaw = episode.spawn
    spawn = sim.Pose(
        sim.Vector3r(x, y, z),
        sim.Quaternionr(
            0.0, 0.0, math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2)
        ),
    )
    c.simPause(True)
    c.simSetVehiclePose(spawn, True)
    # Pose writes on a paused physics thread can remain queued. First let the
    # reset reach SimpleFlight, then actively settle at the requested altitude.
    # The spawn command is never repeated once the episode has started.
    c.simPause(False)
    # Wait until the game thread has actually applied the requested start
    # position. Avoid a long climb from the engine's default start pose.
    deadline = time.monotonic() + 8
    while math.dist(pose(c)[:2], episode.spawn[:2]) > 0.5:
        if time.monotonic() > deadline:
            raise ValueError("requested start pose was not applied")
        time.sleep(0.05)
    for _ in range(3):
        c.moveToZAsync(z, 2.0, timeout_sec=9).join()
        c.hoverAsync().join()
        time.sleep(0.45)
        c.simPause(True)
        actual = pose(c)
        if (
            math.dist(actual[:3], episode.spawn[:3]) < 0.5
            and abs(math.remainder(actual[3] - yaw, 360.0)) < 1
        ):
            return c
        c.simPause(False)
    raise ValueError(f"scene failed to initialize at spawn ({actual})")


def pose(c, *, attitude=None):
    """Keep full attitude in the audit log only, using the existing pose RPC."""
    p = c.simGetVehiclePose()
    q = p.orientation
    yaw = math.degrees(
        math.atan2(
            2 * (q.w_val * q.z_val + q.x_val * q.y_val),
            1 - 2 * (q.y_val * q.y_val + q.z_val * q.z_val),
        )
    )
    if attitude is not None:
        sin_pitch = 2 * (q.w_val * q.y_val - q.z_val * q.x_val)
        attitude.update(
            pitch=math.degrees(math.asin(max(-1.0, min(1.0, sin_pitch)))),
            roll=math.degrees(
                math.atan2(
                    2 * (q.w_val * q.x_val + q.y_val * q.z_val),
                    1 - 2 * (q.x_val * q.x_val + q.y_val * q.y_val),
                )
            ),
            yaw=yaw,
        )
    return p.position.x_val, p.position.y_val, p.position.z_val, yaw


def warmup(c, out, episode):
    """Let auto-exposure converge before action zero. Keep a log of raw luminance."""
    import cosysairsim as sim

    samples = []
    for i in range(4):
        image = Image.open(io.BytesIO(c.simGetImage("0", sim.ImageType.Scene))).convert(
            "L"
        )
        mean = ImageStat.Stat(image).mean[0]
        current = pose(c)
        samples.append(
            dict(
                mean=round(mean, 2),
                position_error=math.dist(current[:3], episode.spawn[:3]),
            )
        )
        write(out / "init.json", samples)
        if (
            samples[-1]["position_error"] >= 0.5
            or abs(math.remainder(current[3] - episode.spawn[3], 360.0)) >= 1.0
        ):
            raise ValueError("position drift while preparing camera")
        if 16 <= mean <= 240:
            return
        if i < 3:
            c.simPause(False)
            c.hoverAsync().join()
            time.sleep(2.0)
            c.simPause(True)
    raise ValueError("invalid initial exposure")


def observe(c, out, index):
    import cosysairsim as sim

    raw = c.simGetImage("0", sim.ImageType.Scene)
    image = Image.open(io.BytesIO(raw)).convert("RGB")
    if image.size != (1920, 1080) or max(b - a for a, b in image.getextrema()) < 5:
        raise ValueError(f"invalid scene frame {image.size}")
    path = out / f"eye-{index:02d}.jpg"
    image.save(path, quality=92)
    return path.read_bytes()


def preview(photo):
    image = Image.open(io.BytesIO(photo))
    image.thumbnail((896, 504), Image.Resampling.LANCZOS)
    dst = io.BytesIO()
    image.save(dst, format="JPEG", quality=91)
    return dst.getvalue()


def run(args, episode, out):
    with launch(args.upstream, args.root, episode, out) as port:
        c = connect(args.upstream, port, episode)
        warmup(c, out, episode)
        history = []
        old_collision = c.simGetCollisionInfo().time_stamp
        limit = min(args.steps, episode.brief.max_actions)
        reason = "step_limit"
        for i in range(limit + 1):
            if (args.root / "STOP").exists():
                raise InterruptedError("STOP file present")
            photo = observe(c, out, i)
            attitude = {}
            origin = pose(c, attitude=attitude)
            write(
                out / f"state-{i:02d}.json", dict(actual=origin, step=i, body=attitude)
            )
            if i == limit:
                if not i:
                    reason = "observation_only"
                break
            start = time.monotonic()
            sample = photo if args.full else preview(photo)
            if args.grounded:
                if args.compare_approach:
                    from mb_approach import decide
                else:
                    from grounding import decide

                step = decide(episode.brief, photo, sample, history)
                if args.confirm_read:
                    from grounding import confirm_read

                    step = confirm_read(episode.brief, step, history, photo)
                if not step["action"]:
                    write(
                        out / f"choice-{i:02d}.json",
                        dict(actor=step, wall_sec=round(time.monotonic() - start, 3)),
                    )
                    reason = "unresolved_target"
                    break
            else:
                step = choose(episode.brief, sample, history)
            if not args.grounded and step["action"] == DONE and not args.full:
                write(out / f"proposal-{i:02d}.json", step)
                step = choose(episode.brief, photo, history)
            action, magnitude = command(episode.brief, step["action"], history)
            elapsed = round(time.monotonic() - start, 3)
            write(out / f"choice-{i:02d}.json", dict(actor=step, wall_sec=elapsed))
            print(i, step["action"], elapsed, flush=True)
            history.append(step)
            if action == DONE:
                reason = "reported"
                break
            if (args.root / "STOP").exists():
                raise InterruptedError("STOP file present")
            x, y, z, yaw = goal(origin, action, magnitude)
            c.simPause(False)
            if action.startswith("turn_"):
                c.rotateToYawAsync(yaw, timeout_sec=9, margin=2).join()
            elif args.grounded and action in ("move_down", "move_up"):
                c.moveToZAsync(
                    z, min(2.25, max(0.8, magnitude * 0.65)), timeout_sec=20
                ).join()
            else:
                c.moveToPositionAsync(
                    x, y, z, min(2.25, max(0.6, magnitude * 0.5)), timeout_sec=28
                ).join()
            c.hoverAsync().join()
            time.sleep(0.4)
            c.simPause(True)
            collision = c.simGetCollisionInfo()
            actual = pose(c)
            write(
                out / f"move-{i:02d}.json",
                dict(
                    actual=actual,
                    goal=[x, y, z, yaw],
                    translation_m=math.dist(actual[:3], origin[:3]),
                    residual_m=math.dist(actual[:3], (x, y, z)),
                    collision=collision.time_stamp > old_collision,
                ),
            )
            if collision.time_stamp > old_collision:
                reason = "collision"
                break
            if (
                math.dist(actual[:3], (x, y, z)) > 1.5
                or abs(math.remainder(actual[3] - yaw, 360.0)) > 9
            ):
                reason = "movement_error"
                break
        return dict(
            episode=episode.code,
            actions=len(history),
            reason=reason,
            history=history,
            official_score=None,
        )


def interrupted(sig, _frame):
    signal.signal(sig, signal.SIG_IGN)
    raise InterruptedError(f"host interrupted trial ({sig})")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("upstream", type=Path)
    p.add_argument("root", type=Path)
    task = p.add_mutually_exclusive_group()
    task.add_argument("--unit", type=int, choices=range(3), default=0)
    task.add_argument(
        "--held-out", metavar="ID", help="first attempt at an unseen visual inspection"
    )
    task.add_argument(
        "--retry-init", metavar="RUN", help="diagnostic retry of a guarded startup"
    )
    task.add_argument("--compare-approach", metavar="RUN")
    p.add_argument("--steps", type=int, choices=range(21), default=0)
    p.add_argument("--full", action="store_true")
    p.add_argument("--grounded", action="store_true")
    p.add_argument(
        "--confirm-read",
        action="store_true",
        help="require two independent views on transcription tasks",
    )
    args = p.parse_args()
    if args.confirm_read and not args.grounded:
        p.error("--confirm-read requires --grounded")
    args.root = args.root.resolve(strict=True)
    args.upstream = args.upstream.resolve(strict=True)
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGINT, interrupted)
    inspection = any(
        arg is not None
        for arg in (args.held_out, args.retry_init, args.compare_approach)
    )
    if inspection and (
        not args.grounded or args.full or args.confirm_read or args.steps != 20
    ):
        p.error(
            "held-out inspections require --steps 20 --grounded and automatic read selection"
        )
    lock = Path.home() / "quad-sim/artifacts/flight/lock"
    with lock.open("a") as fd:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if (args.root / "STOP").exists():
            raise InterruptedError("STOP file present")
        if inspection:
            from mb_split import select, needs_read, retry_init

            if args.compare_approach is not None:
                from mb_split import select_approach

                episode = select_approach(args.root, args.compare_approach)
            elif args.retry_init is not None:
                episode = retry_init(args.root, args.retry_init)
            else:
                (episode,) = select(args.root, [args.held_out])
            args.confirm_read = needs_read(episode.brief)
        else:
            episode = catalog(args.root / "test_dataset.zip")[args.unit]
        mb_resource.preflight(episode.environment)
        route = json.load(urlopen("http://127.0.0.1:18773/routing", timeout=3))
        world = json.load(
            urlopen("http://127.0.0.1:18771/api/gazebo/status", timeout=3)
        )
        if world or route["profile"] == "bench":
            raise RuntimeError("workbench occupied")
        if args.steps and (
            route["profile"] != "edge"
            or route["target"] != "8b"
            or not route["online"]
            or route.get("slot", {}).get("is_processing")
        ):
            raise RuntimeError("AGX simulation 8B is required")
        out = args.root / "runs" / str(time.time_ns())
        out.mkdir(parents=True)
        print(out, flush=True)
        write(
            out / "trial.json",
            dict(
                episode=episode.code,
                split="comparison"
                if args.compare_approach
                else "retry"
                if args.retry_init
                else ("held_out" if inspection else "unit"),
                selection="inspection-v1" if inspection else "manual",
                **({"retry_of": args.retry_init} if args.retry_init else {}),
                **(
                    {"comparison_of": args.compare_approach}
                    if args.compare_approach
                    else {}
                ),
                full=args.full,
                limit=args.steps,
                model="8b",
                velocity_cap_mps=2.25,
                source_sha256={
                    name: hashlib.sha256(
                        Path(__file__).with_name(name).read_bytes()
                    ).hexdigest()
                    for name in (
                        "mb_run.py",
                        "missionbench.py",
                        "relative.py",
                        "grounding.py",
                        "mb_split.py",
                        "mb_resource.py",
                        *(("mb_approach.py",) if args.compare_approach else ()),
                    )
                },
                protocol="approach-v1"
                if args.compare_approach
                else "read-v4"
                if args.confirm_read
                else ("visual-servo-v2" if args.grounded else "relative-v2"),
            ),
        )
        try:
            result = run(args, episode, out)
        except Exception as exc:
            write(
                out / "result.json",
                dict(
                    episode=episode.code,
                    reason="error",
                    detail=str(exc)[:300],
                    official_score=None,
                ),
            )
            raise
        write(out / "result.json", result)
        print(result["reason"], flush=True)


if __name__ == "__main__":
    main()
