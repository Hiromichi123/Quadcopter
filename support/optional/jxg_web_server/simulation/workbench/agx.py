"""Host-side connection to the single locally paired Jetson. No browser-supplied SSH arguments."""

import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from functools import lru_cache
from pathlib import Path

EDGE = Path(__file__).resolve().parents[3] / "edge_h25"
CONFIG = Path.home() / ".config/quad-workbench/ssh_config"
SSH = ["ssh", "-T", "-F", str(CONFIG), "quad-agx"]
FRESH = 5


def rpc(command, timeout, body=None):
    raw = json.dumps(body, ensure_ascii=False).encode() if body else b""
    result = subprocess.run(
        SSH + [command], input=raw, capture_output=True, timeout=timeout
    )
    if result.returncode:
        raise ValueError(result.stderr.decode(errors="replace")[-430:] or "AGX 无应答")
    return json.loads(result.stdout)


def recommendation(peer):
    """Decide at idle from MemAvailable, never swap an active model behind the operator."""
    if not peer.get("connected"):
        return dict(reason="offline")
    if (
        peer.get("conflict")
        or peer.get("processes")
        or peer.get("job", {}).get("running")
        or peer.get("slot", {}).get("is_processing")
    ):
        return dict(reason="busy")
    if peer.get("model"):
        return dict(
            model=peer["model"], reason="resident" if peer.get("ready") else "loading"
        )
    available = peer.get("stats", {}).get("available", 0)
    installed = peer.get("available_models", [])
    # MiB. Measured incremental peaks plus reserve for perception and middleware.
    for name, minimum in (("30b", 22528), ("8b", 13312)):
        if name in installed and available >= minimum:
            return dict(model=name, reason="capacity", threshold_mib=minimum)
    return dict(reason="memory" if installed else "missing")


def ground(folder):
    try:
        path = folder / "ground.jsonl"
        with path.open("rb") as stream:
            stream.seek(max(0, path.stat().st_size - 8192))
            for row in reversed(stream.read().splitlines()):
                try:
                    frame = json.loads(row)
                except ValueError:
                    continue
                age = time.time() - frame["wall"]
                return {"age": round(age, 2), "frame": frame if -1 <= age < 3 else None}
    except (OSError, KeyError, TypeError):
        pass
    return {}


@lru_cache(maxsize=4)
def timing(path, version):
    """Summarise only finished runs. Index by the file version, off the control path."""
    cycles, shots = [], []
    with path.open("rb") as f:
        for line in f:
            sample = json.loads(line)
            if sample.get("phase") in ("takeoff", "descent", "auto_land"):
                continue
            ms = sample["ms"]
            if not (math.isfinite(ms) and ms >= 0):
                raise ValueError("invalid cycle time")
            cycles.append(ms)
            if sample.get("image_sent", sample.get("camera")):
                shots.append(ms)
    if not cycles:
        return None

    def quantile(data, q):
        if not data:
            return None
        data.sort()
        index = (len(data) - 1) * q
        i = int(index)
        return round(data[i] + (data[math.ceil(index)] - data[i]) * (index - i), 2)

    return {
        "cycles": len(cycles),
        "p99_ms": quantile(cycles, 0.99),
        "over_40_ms": sum(t > 40 for t in cycles),
        "frames": len(shots),
        "image_p50_ms": quantile(shots, 0.5),
    }


class Jetson:
    def __init__(self, art, log):
        self.folder = art / "edge-h25"
        self.log = log / "web-edge.log"
        self.lock = threading.RLock()
        self.wanted = False
        self.wake = threading.Event()
        self.reader = None
        self.seen = 0
        self.started = 0
        self.data = {}
        self.error = ""
        self.job = {}
        self.address = ""
        if CONFIG.is_file():
            for line in CONFIG.read_text().splitlines():
                if line.strip().startswith("HostName "):
                    self.address = line.split()[1]
        threading.Thread(target=self._watch, daemon=True).start()

    def connect(self, on):
        with self.lock:
            if on and not CONFIG.is_file():
                raise ValueError("请先在工作站运行 tools/pair_agx.sh 配对")
            self.wanted = on
            self.data = {}
            self.error = ""
            self.seen = 0
            if self.reader and self.reader.poll() is None:
                self.reader.terminate()
            self.wake.set()

    def _watch(self):
        while True:
            with self.lock:
                self.wake.clear()
                enabled = self.wanted
            if not enabled:
                self.wake.wait()
                continue
            try:
                with subprocess.Popen(
                    SSH + ["watch"],
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                ) as proc:
                    try:
                        with self.lock:
                            self.reader = proc
                            self.started = time.monotonic()
                            if not self.wanted or self.wake.is_set():
                                continue
                        for line in proc.stdout:
                            item = json.loads(line)
                            with self.lock:
                                if self.wake.is_set():
                                    break
                                self.data = item
                                self.seen = time.monotonic()
                                self.error = ""
                        if proc.poll() is not None or not self.wake.is_set():
                            raise ValueError(
                                proc.stderr.read(600).decode(errors="replace").strip()
                                or "连接已关闭"
                            )
                    finally:
                        if proc.poll() is None:
                            proc.terminate()
            except (OSError, ValueError) as exc:
                with self.lock:
                    self.data = {}
                    self.error = str(exc) if self.wanted else ""
            self.wake.wait(3)

    def status(self):
        with self.lock:
            age = time.monotonic() - self.seen if self.seen else None
            online = bool(self.wanted and self.data and age is not None and age < FRESH)
            if (
                self.wanted
                and not online
                and self.reader
                and self.reader.poll() is None
                and (self.data or time.monotonic() - self.started > 12)
            ):
                self.error = "AGX 状态超时，正在重新连接"
                self.reader.terminate()
            job = dict(self.job)
            info = dict(
                connected=online,
                wanted=self.wanted,
                paired=CONFIG.is_file(),
                address=self.address,
                age=round(age, 1) if age is not None else None,
                error=self.error,
                job=job,
                **(self.data if online else {}),
            )
        run = info.get("run", {}).get("id", "")
        if re.fullmatch(r"wb-sitl-[0-9]{19}", run):
            folder = self.folder / run
            info["gridRun"] = run
            info["grid"] = (folder / "grid.png").is_file()
            try:
                info["coverage"] = len(
                    json.loads((folder / "counts.json").read_bytes())["cells"]
                )
            except (OSError, ValueError, KeyError, TypeError):
                pass
            if job.get("running") and job["id"] == run:
                info["ground"] = ground(folder)
            elif info.get("run", {}).get("result"):
                path = folder / "ground.jsonl"
                try:
                    info["timing"] = timing(path, path.stat().st_mtime_ns)
                except (ValueError, TypeError, KeyError, OSError):
                    pass
        if job.get("action") == "sitl":
            try:
                with self.log.open("rb") as f:
                    f.seek(max(0, self.log.stat().st_size - 1200))
                    info["simulation"] = f.read().decode(errors="replace")
                with (self.folder / job["id"] / "simulation.log").open("rb") as f:
                    f.seek(max(0, os.fstat(f.fileno()).st_size - 1100))
                    info["simulation"] += "\n" + f.read().decode(errors="replace")
            except OSError:
                pass
        info["recommendation"] = recommendation(info)
        return info

    def run(self, action, model, guard, policy="agent"):
        """Take ownership of the flight lock until the command has really exited."""
        name = f"wb-{action}-{time.time_ns()}"
        self.job = dict(
            id=name,
            action=action,
            model=model,
            policy=policy if action in ("sitl", "static") else None,
            running=True,
            at=time.time(),
        )

        def worker():
            error = ""
            try:
                if action == "sitl":
                    with self.log.open("wb") as log:
                        proc = subprocess.run(
                            [sys.executable, str(EDGE / "link.py"), name],
                            env=dict(
                                os.environ,
                                QUAD_WORKBENCH_SSH=str(CONFIG),
                                QUAD_H25_MODEL=model,
                                QUAD_H25_POLICY=policy,
                                EDGE_TEST_POSE_GAP="0",
                            ),
                            stdin=subprocess.DEVNULL,
                            stdout=log,
                            stderr=subprocess.STDOUT,
                            pass_fds=(guard.fileno(),),
                        )
                    if proc.returncode:
                        raise ValueError("联调退出，请检查仿真日志和 AGX 回执")
                elif action == "static":
                    rpc(f"static {name} {model} {policy}", 260)
                elif action == "doctor":
                    rpc("doctor", 35)
                else:
                    rpc("model " + model, 235)
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                error = str(exc)
            finally:
                with self.lock:
                    guard.close()
                    self.job = dict(
                        self.job, running=False, error=error, ended=time.time()
                    )

        threading.Thread(target=worker, daemon=True).start()
