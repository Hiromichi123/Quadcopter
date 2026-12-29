"""Restricted Jetson peer. Invoked only through the workbench SSH key."""

import fcntl
import http.client
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import monitor

HERE = Path(__file__).resolve().parent
ROOT = Path.home() / "quad-edge"
BENCH = Path.home() / "quad-bench"
MODELS = {
    "8b": ("quad-h25.service", "Qwen3VL-8B-Instruct-Q8_0.gguf", "model.log"),
    "30b": (
        "quad-h25-30b.service",
        "Qwen3VL-30B-A3B-Instruct-Q4_K_M.gguf",
        "model-30b.log",
    ),
}
UNITS = [m[0] for m in MODELS.values()]
MAX_REQUEST = 5 * 1024**2


def read(path, fallback=None):
    try:
        return json.loads(path.read_bytes())
    except (ValueError, OSError):
        return fallback


def tail(path, size=1500):
    try:
        with path.open("rb") as stream:
            stream.seek(max(0, os.fstat(stream.fileno()).st_size - size))
            return stream.read(size).decode(errors="replace")
    except OSError:
        return ""


def lines(path):
    for line in tail(path, 65536).splitlines():
        try:
            yield json.loads(line)
        except ValueError:
            continue


def report(action):
    path = max((BENCH / "runs").glob("*-" + action + "/report.json"), default=None)
    if not path:
        return {}
    obj = read(path, {})
    return dict(
        time=path.stat().st_mtime,
        run=path.parent.name,
        status=obj.get("status"),
        issues=obj.get("issues", [])[:12],
        streams=obj.get("streams"),
        network=obj.get("network", obj.get("link")),
    )


def board():
    cfg = read(BENCH / "board.json", {})

    def node(key, prefix):
        name = cfg.get(key)
        return dict(
            name=Path(name).name if name else None,
            present=bool(
                name
                and Path(name).parent == Path(prefix)
                and Path(name).is_char_device()
            ),
        )

    return dict(
        fcu=node("fcu_by_id", "/dev/serial/by-id"),
        camera=node("camera_by_id", "/dev/v4l/by-id"),
        lidar=cfg.get("mid360_ip"),
        offset=cfg.get("base_to_imu_m"),
        reports={
            key: report(key) for key in ("doctor", "lidar", "camera", "fcu", "selftest")
        },
    )


def latest():
    runs = [
        p for p in (ROOT / "runs").glob("*/events.jsonl") if not p.parent.is_symlink()
    ]
    if not runs:
        return {}
    log = max(runs, key=lambda p: p.stat().st_mtime)
    folder = log.parent
    items = list(lines(log))
    events = []
    for item in lines(folder / "journal.jsonl"):
        kind, data = item["event"], item["data"]
        if kind == "decision":
            events.append(
                [
                    item["ms"],
                    kind,
                    dict(data["decision"], elapsed_ms=data.get("elapsed_ms")),
                ]
            )
        elif kind == "receipt":
            events.append([item["ms"], kind, data["result"].get("observation", {})])
        elif kind == "request":
            events.append([item["ms"], kind, dict(role=data.get("role"))])
    traces = [entry["schedule"] for entry in items if "schedule" in entry]
    schedule = traces[-1].copy() if traces else None
    if schedule and "aim_settled" in schedule:
        for outcome in ("settled", "expired", "adjusted"):
            schedule["aim_" + outcome] = sum(row.get("aim") == outcome for row in items)
    return dict(
        scheduling=schedule,
        recent=traces[-6:],
        model=items[0].get("model") if items else None,
        id=folder.name,
        at=log.stat().st_mtime,
        mode=items[0].get("begin") if items else None,
        events=events[-8:],
        result=read(folder / "result.json"),
        cells=len({r["cell"] for r in items if r.get("cell")}),
        last=items[-1:],
    )


def llama(path, payload=None):
    conn = http.client.HTTPConnection(
        "127.0.0.1", 18080, timeout=96 if payload else 0.7
    )
    try:
        conn.request(
            "POST" if payload else "GET",
            path,
            payload,
            {"Content-Type": "application/json"},
        )
        response = conn.getresponse()
        data = json.loads(response.read(1024**2))
        if response.status != 200:
            raise ValueError(str(data.get("error", "模型尚未就绪"))[:200])
        return data
    finally:
        conn.close()


def model_state():
    service = subprocess.run(
        ["systemctl", "--user", "is-active", *UNITS],
        capture_output=True,
        text=True,
        timeout=3,
    )
    values = service.stdout.split()
    if len(values) != 2:
        raise ValueError("无法读取板端用户服务")
    units = dict(zip(MODELS, values))
    active = [
        k
        for k, v in units.items()
        if v in ("active", "activating", "deactivating", "reloading")
    ]
    key = active[0] if len(active) == 1 else None
    state = dict(model=key, units=units, ready=False, slot={}, conflict=len(active) > 1)
    try:
        if not key:
            with socket.create_connection(("127.0.0.1", 18080), timeout=0.25):
                state["conflict"] = True
        elif llama("/health").get("status") == "ok":
            props = llama("/props")
            if Path(props.get("model_path", "")).name != MODELS[key][1]:
                state["conflict"] = True
            else:
                slot = llama("/slots")[0]
                state.update(
                    ready=True,
                    slot={
                        k: slot.get(k)
                        for k in ("n_ctx", "is_processing", "n_prompt_tokens")
                    },
                )
                state["slot"]["decoded"] = (slot.get("next_token") or [{}])[0].get(
                    "n_decoded"
                )
    except (
        OSError,
        ValueError,
        http.client.HTTPException,
        KeyError,
        IndexError,
        TypeError,
    ):
        pass
    return state


def processes():
    # Observe only service names, never publish process arguments.
    names = set()
    for proc in Path("/proc").glob("[0-9]*"):
        args = monitor.read(proc / "cmdline").split("\0")
        if not args or not args[0]:
            continue
        first = Path(args[0]).name
        if first in (
            "pointlio_mapping",
            "livox_ros_driver2_node",
            "mavros_node",
            "mission_runner",
        ):
            names.add(first)
        if first.startswith("python") and any(
            a.endswith("/edge.py") or a == "edge.py" for a in args[1:4]
        ):
            names.add("edge.py")
    return sorted(names)


def loading_info():
    # procfs exposes elapsed time and I/O wait, not the percentage of tensors loaded.
    for proc in Path("/proc").glob("[0-9]*"):
        if monitor.read(proc / "comm") != "llama-server":
            continue
        try:
            info = monitor.read(proc / "stat").rsplit(")", 1)[1].split()
            since = int(info[19]) / os.sysconf("SC_CLK_TCK")
            return dict(
                seconds=max(0, round(time.clock_gettime(time.CLOCK_BOOTTIME) - since)),
                io_wait=info[0] == "D",
            )
        except (IndexError, ValueError):
            continue
    return {}


def snapshot(previous):
    stats = monitor.sample()
    cpu = None
    if previous and stats["ticks"] > previous["ticks"]:
        cpu = round(
            100
            * (stats["busy"] - previous["busy"])
            / (stats["ticks"] - previous["ticks"]),
            1,
        )
    state = model_state()
    key = state["model"] or next(
        (k for k, v in state["units"].items() if v == "failed"), None
    )
    if state["model"] and not state["ready"]:
        state["loading"] = loading_info()
    state.update(
        host=socket.gethostname(),
        device=monitor.read("/proc/device-tree/model").strip("\0"),
        stats=dict(stats, cpu=cpu, disk=round(shutil.disk_usage(ROOT).free / 2**30, 1)),
        board=board(),
        available_models=[key for key in MODELS if weights(key)],
        processes=processes(),
        run=latest(),
        log=tail(ROOT / "logs" / MODELS[key][2]) if key else "",
    )
    return state


def weights(key):
    model = MODELS[key][1]
    files = [model, "mmproj-" + model.rsplit("-Q", 1)[0] + "-F16.gguf"]
    return all((ROOT / "models" / f).is_file() for f in files)


def change_model(target):
    state = model_state()
    if state["conflict"] or state["slot"].get("is_processing") or processes():
        raise ValueError("板端有任务、传感器或其他服务占用")
    current = state["model"]
    if target == current:
        return {"ok": True, "ready": state["ready"]}
    if current and not state["ready"] and target != "stop":
        raise ValueError("当前模型正在加载，请先等待就绪或手动停止")
    if target in MODELS:
        if not weights(target):
            raise ValueError("未找到目标权重或视觉投影器")
    if current:
        subprocess.run(
            ["systemctl", "--user", "stop", MODELS[current][0]], check=True, timeout=30
        )
    if target in MODELS:
        subprocess.run(
            ["systemctl", "--user", "start", MODELS[target][0]], check=True, timeout=10
        )
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            state = model_state()
            if state["model"] == target and state["ready"]:
                return {"ok": True, "ready": True}
            if state["units"][target] in ("failed", "inactive") or state["conflict"]:
                break
            time.sleep(1)
        if (
            state["model"] == target
            and state["units"][target] in ("activating", "active")
            and not state["conflict"]
        ):
            return {"ok": True, "ready": False, "loading": True}
        raise ValueError("板端模型未就绪，请检查模型日志")
    return {"ok": True, "ready": False}


def chat(key):
    raw = sys.stdin.buffer.read(MAX_REQUEST + 1)
    if len(raw) > MAX_REQUEST:
        raise ValueError("推理请求过大")
    data = json.loads(raw)
    if (
        data.get("model") != "local"
        or data.get("stream")
        or not 0 < data.get("max_tokens", 0) <= 2048
    ):
        raise ValueError("不支持的推理参数")
    for message in data["messages"]:
        parts = message["content"]
        if isinstance(parts, str):
            continue
        for part in parts:
            if part["type"] == "text":
                continue
            if part["type"] != "image_url" or not part["image_url"]["url"].startswith(
                ("data:image/jpeg;base64,", "data:image/png;base64,")
            ):
                raise ValueError("只允许内嵌图片")
    state = model_state()
    if (
        state["model"] != key
        or not state["ready"]
        or state["slot"].get("is_processing")
    ):
        raise ValueError("AGX 模型不匹配或繁忙")
    keys = (
        "model",
        "messages",
        "temperature",
        "max_tokens",
        "response_format",
        "stream",
    )
    return llama(
        "/v1/chat/completions",
        json.dumps({k: data[k] for k in keys if k in data}).encode(),
    )


def emit(data):
    print(json.dumps(data, ensure_ascii=False, allow_nan=False), flush=True)


def main(command):
    if command in ("watch", "status"):
        previous = None
        while True:
            data = snapshot(previous)
            emit(data)
            if command == "status":
                return
            previous = data["stats"]
            time.sleep(1)
    # The streaming scripts only handle the dedicated simulated H25 feed.
    if re.fullmatch(r"lio wb-sitl-[0-9]{19}", command):
        if processes():
            raise ValueError("板端任务或定位已被占用")
        os.environ["QUAD_LIO_HANDSHAKE"] = "1"
        os.execv(HERE / "lio/run-lio.sh", ["run-lio.sh", command.split()[1]])
    survey = re.fullmatch(
        r"(sitl|static) wb-\1-[0-9]{19}(?: (8b|30b) (agent|adaptive))?", command
    )
    with (ROOT / "workbench.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if command in ("model 8b", "model 30b", "model stop"):
            return emit(change_model(command.split()[1]))
        elif command in ("chat 8b", "chat 30b"):
            return emit(chat(command.split()[1]))
        elif command == "doctor":
            result = subprocess.run(
                [BENCH / "bench", "doctor"], capture_output=True, timeout=25
            )
            if result.returncode not in (0, 2):
                raise ValueError("台架检查运行失败")
            return emit(report("doctor"))
        elif survey:
            mode, expected, policy = survey.groups()
            state = model_state()
            busy = set(processes()) - (
                {"pointlio_mapping"} if mode == "sitl" else set()
            )
            if (
                busy
                or not state["ready"]
                or state["slot"].get("is_processing")
                or (expected and expected != state["model"])
            ):
                raise ValueError("板端模型与任务绑定不一致或资源占用")
            name = command.split()[1]
            os.environ["QUAD_H25_POLICY"] = policy or "agent"
            os.environ["QUAD_H25_MODEL"] = state["model"]
            if mode == "sitl":
                # Keep the same advisory lock across exec until the planner has exited.
                os.set_inheritable(lock.fileno(), True)
                os.execv(HERE / "run.sh", ["run.sh", "sitl", name])
            result = subprocess.run(
                [HERE / "run.sh", "static", name], capture_output=True, timeout=240
            )
            if result.returncode:
                raise ValueError(result.stderr.decode(errors="replace")[-380:])
        else:
            raise ValueError("不支持的板端操作")
        emit({"ok": True})


if __name__ == "__main__":
    os.umask(0o077)
    try:
        main(os.environ.get("SSH_ORIGINAL_COMMAND", ""))
    except BrokenPipeError:
        pass
    except Exception as exc:
        print(str(exc)[:400], file=sys.stderr)
        sys.exit(1)
