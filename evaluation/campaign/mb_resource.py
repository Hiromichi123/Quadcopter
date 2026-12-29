"""Linux resource guard for the private simulator only. No host settings are modified."""

import json
import os
from pathlib import Path
from threading import Event, Thread
import time
import sys

BUDGET = {"NHEnv": 2400, "ForestEnv": 2600, "CityEnv": 4352}
DEFAULT_RESERVE = 8704


def available():
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) // 1024
    raise RuntimeError("MemAvailable not available")


def reserve():
    return max(DEFAULT_RESERVE, int(os.environ.get("MB_RESERVE_MIB", DEFAULT_RESERVE)))


def pressure():
    # Background services can be throttled independently of the app slice.
    p = (
        Path("/sys/fs/cgroup/user.slice")
        / f"user-{os.getuid()}.slice"
        / f"user@{os.getuid()}.service/app.slice/memory.pressure"
    )
    if not p.exists():
        p = Path("/proc/pressure/memory")
    full = next(line for line in p.read_text().splitlines() if line.startswith("full "))
    return float(full.split()[1].split("=")[1])


def rendering(proc=Path("/proc")):
    for task in proc.glob("[0-9]*/comm"):
        try:
            if task.read_text(errors="replace").strip() == "blender":
                return True
        except (ProcessLookupError, FileNotFoundError, PermissionError):
            continue
    return False


def preflight(scene):
    if rendering():
        raise RuntimeError("defer simulator while Blender is active")
    free = available()
    needed = reserve() + BUDGET[scene]
    if free < needed or pressure() >= 2:
        raise RuntimeError(
            f"defer {scene}: memory pressure or inadequate headroom ({free} MiB available, {needed} MiB required)"
        )
    return free


class Watch:
    """Own exactly one Popen handle. Stop only that renderer on loss of headroom."""

    def __init__(self, proc, out, stop):
        self.proc = proc
        self.path = out / "resources.jsonl"
        self.stop = stop
        self.done = Event()
        self.trigger = None
        self.thread = Thread(target=self.run, daemon=True)
        self.floor = reserve()

    def reason(self, free, psi):
        if self.stop.exists():
            return "stop file"
        if free < self.floor:
            return "low host memory"
        if psi >= 3:
            return "application pressure"
        return None

    def run(self):
        last = 0
        try:
            with self.path.open("x", buffering=1) as out:
                while not self.done.is_set() and self.proc.poll() is None:
                    free = available()
                    psi = pressure()
                    self.trigger = self.reason(free, psi)
                    now = time.monotonic()
                    if not self.trigger and now - last >= 1 and rendering():
                        self.trigger = "competing renderer"
                    if self.trigger or now - last >= 1:
                        print(
                            json.dumps(
                                dict(
                                    time=time.time(),
                                    available_mib=free,
                                    reserve_mib=self.floor,
                                    pressure=psi,
                                    abort=self.trigger,
                                )
                            ),
                            file=out,
                        )
                        last = now
                    if self.trigger:
                        break
                    self.done.wait(0.2)
        except Exception as exc:
            self.trigger = f"resource monitor unavailable: {exc}"
        if self.trigger and self.proc.poll() is None:
            # Release GPU and RAM even during an outstanding inference RPC.
            print("Stopping private scene:", self.trigger, file=sys.stderr, flush=True)
            self.proc.kill()

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.done.set()
        self.thread.join(timeout=3)
        if self.trigger:
            raise RuntimeError(self.trigger)


if __name__ == "__main__":
    # Run in the renderer child, never the agent server or another user process.
    if (
        len(sys.argv) < 2
        or Path(sys.argv[1]).name != "Blocks"
        or not Path(sys.argv[1]).is_absolute()
    ):
        raise SystemExit("expected the private Blocks executable")
    score = Path("/proc/self/oom_score_adj")
    score.write_text("1000")
    if int(score.read_text().strip()) != 1000:
        raise SystemExit("could not set scene OOM preference")
    os.execv(sys.argv[1], sys.argv[1:])
