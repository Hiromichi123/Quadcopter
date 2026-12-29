"""PC orchestration. The raw MID-360 stream and the planner use separate SSH channels."""

import os
import re
import select
import shutil
import socket
import subprocess
import sys
import threading
from pathlib import Path

name = sys.argv[1]
if not re.fullmatch("[a-zA-Z0-9_-]{1,45}", name):
    raise ValueError(name)
stationary = sys.argv[2:] == ["--stationary"]
if not stationary and sys.argv[2:]:
    raise ValueError("use <run_id> [--stationary]")
here = Path(__file__).resolve().parent
dest = Path.home() / "quad-sim/artifacts/edge-h25"
dest.mkdir(exist_ok=True)
if (dest / name).exists():
    raise FileExistsError(name)
fixture = os.environ.get("QUAD_H25_TEXTURE")
host = dest
if fixture:
    host = dest / (name + "-host")
    host.mkdir()
    shutil.copyfile(fixture, host / "habitat.png")
for item in [
    "sim.py",
    "field.json",
    "routes.py",
    "station.py",
    "station_io.py",
    "lio_channel.py",
    "lio_recovery.py",
]:
    shutil.copy(here / item, host / item)
address = dest / (name + ".sock")
estimate = dest / (name + ".estimate")
peer = ["ssh", "-T", "-oBatchMode=yes", "-oServerAliveInterval=5"]
if os.getenv("EDGE_CONTROL"):
    peer += ["-F", "/dev/null", "-S", os.environ["EDGE_CONTROL"]]
peer.append(os.environ.get("EDGE_SSH", "jetson@192.168.1.50"))
scripts = "~/ros2/quadcopter/support/optional/edge_h25/"
lio_cmd = [scripts + "lio/run-lio.sh", name]
agent_cmd = [scripts + "run.sh", "sitl", name]
if os.getenv("QUAD_WORKBENCH_SSH"):
    peer = ["ssh", "-T", "-F", os.environ["QUAD_WORKBENCH_SSH"], "quad-agx"]
    lio_cmd = ["lio", name]
    agent_cmd = ["sitl", name]
    if os.getenv("QUAD_H25_MODEL"):
        model = os.environ["QUAD_H25_MODEL"]
        policy = os.environ["QUAD_H25_POLICY"]
        if model not in ("8b", "30b") or policy not in ("agent", "adaptive"):
            raise ValueError("invalid scheduling profile")
        agent_cmd.extend([model, policy])
brain_peer = peer
timing = os.getenv("H25_LIO_TEST", "off")
trial = os.environ.get("QUAD_H25_TRIAL")
if timing != "off" and (
    timing not in {"guard", "short", "long"}
    or not trial
    or os.getenv("H25_SITL_RAM") != "1"
):
    raise ValueError("timing tests require isolated SITL")
slow = os.getenv("H25_SLOW_STATION", "0")
if slow not in ("0", "1") or (
    slow == "1"
    and (
        timing != "guard"
        or os.getenv("H25_SITL_DROP", "0") != "0"
        or os.getenv("H25_EMPTY_REVIEW", "0") != "0"
    )
):
    raise ValueError("station delay requires an isolated baseline with timing guards")
profile = os.getenv("H25_AIM_PROFILE", "classic")
if profile not in ("classic", "damped", "interior") or (
    profile != "classic"
    and (
        not trial
        or timing != "guard"
        or slow != "0"
        or os.getenv("H25_SITL_DROP", "0") != "0"
    )
):
    raise ValueError("experimental aim needs a guarded trial without injected faults")
if trial:
    # Only a pre-staged, isolated experiment may opt into a different build.
    # Keep the paired Point-LIO route and the board's model and workbench guards.
    review = os.environ.get("H25_EMPTY_REVIEW", "0")
    drop = os.environ.get("H25_SITL_DROP", "0")
    if (
        not re.fullmatch(r"survey[0-9]{19}", trial)
        or not re.fullmatch(r"wb-sitl-[0-9]{19}", name)
        or not os.getenv("QUAD_WORKBENCH_SSH")
        or not os.getenv("EDGE_CONTROL")
        or agent_cmd != ["sitl", name, "8b", "adaptive"]
        or review not in ("0", "1")
        or drop not in ("0", "1")
        or not fixture
        or stationary
    ):
        raise ValueError("invalid isolated trial")
    brain_peer = peer[:-1] + ["-S", os.environ["EDGE_CONTROL"], "quad-agx"]
    agent_cmd = [
        f"cd ~/quad-edge/trials/{trial} && H25_EMPTY_REVIEW={review} H25_SITL_DROP={drop} H25_AIM_PROFILE={profile} "
        f"""python3 -c 'import workbench_agent as w; w.main("sitl {name} 8b adaptive")'"""
    ]
cmd = [
    "docker",
    "exec",
    "-i",
    "-e",
    "LIBGL_ALWAYS_SOFTWARE=1",
    "-e",
    f"H25_LIO_TEST={timing}",
    "-e",
    f"H25_SLOW_STATION={slow}",
    "-e",
    "H25_SITL_RAM=" + ("1" if trial and os.getenv("H25_SITL_RAM") == "1" else "0"),
    "-e",
    "EDGE_TEST_POSE_GAP=" + ("1" if os.getenv("EDGE_TEST_POSE_GAP") == "1" else "0"),
    "-e",
    f"QUAD_MID360_SOCKET=/artifacts/edge-h25/{address.name}",
    "-e",
    f"QUAD_STATIONARY={int(stationary)}",
    "quad-sim-sim-1",
    "/entry",
    "xvfb-run",
    "-a",
    "python3",
    "-Bu",
    str(Path("/artifacts/edge-h25") / host.relative_to(dest) / "sim.py"),
    name,
]


def stream(listener, pipe):
    try:
        with listener.accept()[0] as client:
            while data := client.recv(65536):
                pipe.write(data)
                pipe.flush()
    except (BrokenPipeError, OSError) as exc:
        print("MID-360 channel closed", exc, file=sys.stderr)
    finally:
        pipe.close()


def publish(pipe):
    if trial and os.getenv("H25_SITL_RAM") == "1":
        from lio_channel import Publisher

        channel = Publisher(estimate.with_suffix(".nav"), host / "lio-sent.csv")
        try:
            for raw in pipe:
                if raw.startswith(b"LIO "):
                    channel.send(raw)
                else:
                    print(raw[:180], file=sys.stderr)
        finally:
            channel.close()
            print(
                f"LIO sent={channel.sent} dropped={channel.dropped} longest_interval={channel.longest:.4f}",
                file=sys.stderr,
            )
        return
    tmp = estimate.with_suffix(".next")
    for raw in pipe:
        if not raw.startswith(b"LIO "):
            print(raw[:180], file=sys.stderr)
            continue
        tmp.write_bytes(raw)
        tmp.replace(estimate)


with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
    server.bind(str(address))
    address.chmod(0o600)
    server.listen(1)
    server.settimeout(35)
    try:
        with subprocess.Popen(
            peer + lio_cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
        ) as gate:
            if os.getenv("QUAD_WORKBENCH_SSH"):
                print("Waiting for AGX to launch Point-LIO", file=sys.stderr)
                if (
                    not select.select([gate.stdout], [], [], 100)[0]
                    or gate.stdout.readline(128).strip() != b"LIO_LAUNCHED"
                ):
                    gate.terminate()
                    raise RuntimeError("Point-LIO launch not confirmed")
                print(
                    "Point-LIO launched, waiting for stable odometry", file=sys.stderr
                )
            threads = [
                threading.Thread(target=stream, args=(server, gate.stdin), daemon=True),
                threading.Thread(target=publish, args=(gate.stdout,), daemon=True),
            ]
            for t in threads:
                t.start()
            try:
                with subprocess.Popen(
                    cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE
                ) as sim:
                    if stationary:
                        sim.stdin.close()
                        b = 0
                        sim.stdout.read()
                    else:
                        with subprocess.Popen(
                            brain_peer + agent_cmd,
                            stdin=sim.stdout,
                            stdout=sim.stdin,
                        ) as brain:
                            sim.stdin.close()
                            sim.stdout.close()
                            b = brain.wait()
                    s = sim.wait()
            finally:
                threads[0].join(1)
                if threads[0].is_alive():
                    gate.stdin.close()
                try:
                    g = gate.wait(8)
                except subprocess.TimeoutExpired:
                    gate.terminate()
                    g = gate.wait()
                threads[1].join(2)
            if b or s or g:
                diag = dest / name / "simulation.log"
                if diag.exists():
                    print(diag.read_text(errors="replace")[-1600:], file=sys.stderr)
                raise SystemExit(f"edge={b} simulator={s} lidar={g}")
    finally:
        address.unlink(missing_ok=True)
        estimate.unlink(missing_ok=True)
