"""Local JXG desktop server and isolated Gazebo Classic sessions."""
import argparse
from flight import Flight, map_entry, load_task, task_previews, observe, PX4 as SITL
import mid360
from optics import RGB_BYTES
import hashlib
import json
import math
import os
import re
from http.client import HTTPConnection, HTTPException
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
WEB = HERE.parent / "web"
HOME = Path.home()
PX4 = Path(os.environ.get("PX4_DIR", HOME / "PX4-Autopilot")) / "Tools/sitl_gazebo"
AIC = HOME / "ros2/AIC_car_2025/robot_gazebo"
SYSTEM = Path("/usr/share/gazebo-11")


def unique(dirs):
    return list(dict.fromkeys(p.resolve() for p in dirs if p.is_dir()))


def catalog(roots, kind):
    files = {}
    for index, root in enumerate(roots):
        if kind == "world":
            paths = sorted(p for p in root.rglob("*") if p.suffix in (".world", ".sdf"))
        else:
            paths = []
            for folder in sorted(root.iterdir()):
                config = folder / "model.config"
                if config.is_file():
                    try:
                        filename = ET.parse(config).findtext("sdf", "").strip()
                        paths.append(folder / filename)
                    except (OSError, ET.ParseError):
                        continue
                elif folder.is_dir():
                    paths.extend(sorted(folder.glob("*.sdf")))
                elif folder.suffix == ".sdf":
                    paths.append(folder)
        for path in paths:
            if path.is_file() and path.resolve().is_relative_to(root):
                files[f"{index}/{path.relative_to(root)}"] = path.resolve()
    return files


def run(command, env, timeout=10, diagnostics=None):
    result = subprocess.run(command, env=env, capture_output=True, timeout=timeout)
    if result.returncode:
        raise ValueError(result.stderr.decode(errors="replace")[-450:] or "Gazebo 命令执行失败")
    if diagnostics is not None:
        diagnostics.extend(line for line in result.stderr.decode(errors="replace").splitlines()
                           if line.startswith("Error Code") or "Unable to find" in line)
    return result.stdout


def expand(path, kind, env):
    # Let libsdformat resolve nested includes, scoped frames and SDF versions.
    diagnostics = []
    raw = run(["gz", "sdf", "-p", str(path)], env, 25, diagnostics)
    try:
        root = ET.fromstring(raw)
    except ET.ParseError as error:
        raise ValueError(f"{path.name} 解析失败，{diagnostics[0] if diagnostics else error}") from error
    if kind == "model" and diagnostics:
        raise ValueError(diagnostics[0])
    obj = root.find(kind)
    if obj is None:
        raise ValueError(f"{path.name} 缺少 {kind}")
    for parent in root.iter():
        for plugin in parent.findall("plugin"):
            parent.remove(plugin)
    for uri in root.findall(".//uri"):
        value = (uri.text or "").strip()
        if value and "://" not in value and (path.parent / value).is_file():
            uri.text = (path.parent / value).resolve().as_uri()
    seen = set()
    for model in obj.findall("model"):
        name = model.get("name")
        if name in seen:
            diagnostics.append(f"模型重名，Gazebo 可能跳过重复项 {name}")
        seen.add(name)
    return root, obj, list(dict.fromkeys(diagnostics))


def stop(process):
    if process and process.poll() is None:
        process.terminate()
        try:
            process.wait(4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def endpoint():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return f"http://127.0.0.1:{sock.getsockname()[1]}"


def supports_iris(path):
    return path.resolve() in {HERE / f"worlds/nuedc_{year}.world" for year in (2024, 2025, 2026)} and Path("/artifacts/flight").is_dir()


class Session:
    def __init__(self, service, path=None, world=None, payload=None):
        self.service = service
        self.id = os.urandom(8).hex()
        self.temp = tempfile.TemporaryDirectory(prefix="jxg-gazebo-")
        self.directory = Path(self.temp.name)
        self.image = self.directory / "camera.jpg"
        self.env = service.env.copy()
        self.flight = None
        self.server = self.bridge = None
        self.scene = None
        self.warnings = []
        self.revision = 0
        self.assets = {}
        self.stats = {}
        self.poses = []
        self.cameras = []
        self.active = self.camera = ""
        self.fps, self.quality = 12, 80
        self.camera_seen = 0
        self.refresh = True
        self.ready = threading.Event()
        self.closed = threading.Event()
        self.wake = threading.Event()
        self.frame = threading.Condition()
        self.seq = 0
        self.asset_lock = threading.Lock()
        self.managed = path is not None
        self.label = path.name if path else world
        self.source = next((key for key, value in service.worlds.items() if value == path), None)
        self.task_map = map_entry(self.source) if self.managed else None
        self.log = (self.directory / "server.log").open("wb")
        try:
            if path:
                self.env.update(GAZEBO_MASTER_URI=endpoint(), GAZEBO_IP="127.0.0.1")
                root, obj, self.warnings = expand(path, "world", self.env)
                world = obj.get("name", "default")
                if supports_iris(path):
                    self.flight = Flight(self.directory)
                    self.flight.configure(obj, Path(service.bridge).with_name("px4_observer.so"), self.env, payload)
                file = self.directory / "scene.world"
                ET.ElementTree(root).write(file, encoding="utf-8")
                self.server = subprocess.Popen(["gzserver", "--verbose", str(file)],
                                               env=self.env, stdout=self.log, stderr=self.log)
                port = urlsplit(self.env["GAZEBO_MASTER_URI"]).port
                for _ in range(100):
                    if self.server.poll() is not None:
                        raise ValueError("世界启动失败，请检查模型依赖")
                    try:
                        with socket.create_connection(("127.0.0.1", port), timeout=0.1):
                            break
                    except OSError:
                        time.sleep(0.1)
                else:
                    raise ValueError("Gazebo 启动超时")
            if self.flight:
                self.flight.boot(self.env)
            self.world = world
            self.bridge = subprocess.Popen([service.bridge, world, str(self.image)], env=self.env,
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log)
            for target in (self.receive, self.poll):
                threading.Thread(target=target, daemon=True).start()
            if not self.ready.wait(25) or self.scene is None:
                raise ValueError("无法读取场景，请检查 Gazebo 进程、世界名和模型路径")
        except BaseException:
            self.close()
            raise

    def close(self):
        self.closed.set()
        self.wake.set()
        with self.frame:
            self.frame.notify_all()
        if self.flight and self.flight.running():
            stop(self.flight.proc)
        stop(self.bridge)
        if self.flight:
            self.flight.close()
        stop(self.server)
        self.log.close()
        self.temp.cleanup()

    def poll(self):
        while not self.closed.is_set():
            if time.monotonic() - self.camera_seen > 4:
                self.camera = ""
            request = dict(refresh=self.refresh, camera=self.camera, fps=self.fps, quality=self.quality)
            self.refresh = False
            try:
                self.bridge.stdin.write(json.dumps(request).encode() + b"\n")
                self.bridge.stdin.flush()
            except (BrokenPipeError, ValueError):
                return
            self.wake.wait(1)
            self.wake.clear()

    def resolve(self, uri):
        value = unquote(uri)
        roots = self.service.model_roots + self.service.world_roots + [SYSTEM]
        if value.startswith("model://"):
            value = value[8:]
        elif value.startswith("file://"):
            value = value[7:]
        for root in roots:
            candidate = (root / value).resolve()
            if candidate.is_relative_to(root) and candidate.is_file():
                return candidate
        return None

    def register_assets(self, obj):
        if isinstance(obj, list):
            for child in obj:
                self.register_assets(child)
        elif isinstance(obj, dict):
            for key in ("mesh", "heightmap"):
                geometry = obj.get(key)
                if not isinstance(geometry, dict):
                    continue
                path = self.resolve(geometry.get("filename", ""))
                if path:
                    part = geometry.get("submesh", "")
                    if key == "heightmap":
                        size = geometry["size"]
                        part = " ".join(map(str, [geometry.get("sampling") or 2,
                                                  size["x"], size["y"], size["z"]]))
                    token = hashlib.sha256(repr((key, str(path), part)).encode()).hexdigest()
                    self.assets[token] = (key, path, part)
                    geometry["asset"] = token
            for child in obj.values():
                self.register_assets(child)

    def asset(self, token):
        with self.asset_lock:
            kind, path, part = self.assets[token]
            target = self.directory / token
            if not target.exists():
                tmp = target.with_suffix(".tmp")
                run([self.service.bridge, "--" + kind, str(path), part, str(tmp)], self.env, 30)
                tmp.replace(target)
            return target.read_bytes(), "application/octet-stream"

    def receive(self):
        try:
            for raw in self.bridge.stdout:
                try:
                    msg = json.loads(raw)
                except (ValueError, UnicodeError):
                    continue
                if "scene" in msg:
                    scene = msg["scene"]
                    self.register_assets(scene)
                    scene["warnings"] = self.warnings
                    self.scene = scene
                    self.revision += 1
                    self.ready.set()
                elif "poses" in msg:
                    with self.frame:
                        self.poses = msg["poses"]
                        self.seq += 1
                        self.frame.notify_all()
                elif "stats" in msg:
                    self.stats = msg["stats"]
                elif "cameras" in msg:
                    self.cameras = msg["cameras"]
                elif "active" in msg:
                    self.active = msg["active"]
        finally:
            self.ready.set()
            self.closed.set()

    def status(self):
        if self.closed.is_set() or (self.server and self.server.poll() is not None):
            return {"id": self.id, "error": "Gazebo 已断开，请重新加载或连接"}
        return dict(id=self.id, world=self.world, label=self.label, source=self.source, managed=self.managed,
                    task_map=self.task_map, flight=self.flight.status() if self.flight else None,
                    revision=self.revision, stats=self.stats, cameras=self.cameras, active=self.active)

    def command(self, body):
        action = body["action"]
        if action == "refresh":
            self.refresh = True
        elif action == "camera":
            topic = body.get("topic", "")
            if topic and topic not in self.cameras:
                raise ValueError("相机话题已失效")
            self.camera_seen = time.monotonic()
            self.fps = max(1, min(30, int(body["fps"])))
            self.quality = max(25, min(95, int(body["quality"])))
            self.camera = topic
        elif not self.managed:
            raise ValueError("外部 Gazebo 仅支持观察")
        elif action in ("pause", "play", "step", "reset"):
            options = {"pause": ["-p", "1"], "play": ["-p", "0"], "step": ["-s"], "reset": ["-r"]}
            run(["gz", "world", "-w", self.world, *options[action]], self.env)
        elif action in ("spawn", "move", "delete"):
            name = body["name"].strip()
            existing = {m["name"] for m in self.scene.get("model", [])}
            if not name or len(name) > 128 or name.startswith("-") or "::" in name:
                raise ValueError("请填写有效的模型实例名")
            if (name in existing) == (action == "spawn"):
                raise ValueError("模型名称重复或模型已不存在")
            command = ["gz", "model", "-w", self.world, "-m", name]
            if action == "delete":
                command.append("-d")
            else:
                if action == "spawn":
                    root, model, _ = expand(self.service.models[body["model"]], "model", self.env)
                    for uri in model.findall(".//mesh/uri"):
                        if not self.resolve((uri.text or "").strip()):
                            raise ValueError(f"缺少网格资源或不在搜索路径内：{uri.text}")
                    model.set("name", name)
                    file = self.directory / "spawn.sdf"
                    ET.ElementTree(root).write(file, encoding="utf-8")
                    command.extend(["-f", str(file)])
                pose = body["pose"]
                if len(pose) != 6 or not all(math.isfinite(v) for v in pose):
                    raise ValueError("请检查位置和角度")
                for flag, value in zip(["-x", "-y", "-z", "-R", "-P", "-Y"], pose):
                    command.extend([flag, str(value)])
            run(command, self.env)
            self.refresh = True
            if action in ("spawn", "delete"):
                deadline = time.monotonic() + 9
                while time.monotonic() < deadline:
                    if self.closed.is_set():
                        break
                    exists = any(m["name"] == name for m in self.scene.get("model", []))
                    if exists == (action == "spawn"):
                        return
                    self.refresh = True
                    self.wake.set()
                    time.sleep(0.65)
                raise ValueError("Gazebo 尚未确认模型变更，请同步场景并检查模型资源")
        else:
            raise ValueError("未知操作")
        self.wake.set()


class Service:
    def __init__(self, args):
        self.bridge = args.bridge
        self.world_roots = unique([HERE / "worlds", *args.world_dir, PX4 / "worlds",
                                   AIC / "worlds", HOME / ".gazebo/worlds", SYSTEM / "worlds"])
        inherited = [Path(p) for p in os.getenv("GAZEBO_MODEL_PATH", "").split(":") if p]
        self.model_roots = unique([SITL / "models", HERE / "models", *args.model_dir, *inherited, PX4 / "models", AIC / "models",
                                   HOME / ".gazebo/models", SYSTEM / "models"])
        self.env = dict(os.environ, GAZEBO_MODEL_DATABASE_URI="",
                        GAZEBO_MODEL_PATH=os.pathsep.join(map(str, self.model_roots)))
        self.session = None
        self.lock = threading.Lock()
        self.scan()

    def scan(self):
        self.worlds = catalog(self.world_roots, "world")
        self.models = catalog(self.model_roots, "model")
        return dict(worlds=list(self.worlds), models=list(self.models), opticsVersion=2,
                    mid360=dict(worlds=[key for key, path in self.worlds.items() if supports_iris(path)],
                                default=mid360.DEFAULT),
                    worldDirs=list(map(str, self.world_roots)), modelDirs=list(map(str, self.model_roots)))

    def command(self, body):
        with self.lock:
            old = self.session
            if body.get("id") != (old.id if old else None):
                raise ValueError("仿真会话已经切换，请刷新")
            action = body["action"]
            if old and old.flight and old.flight.running():
                refresh = action == "refresh" and old.flight.optics.status()["source"] == "native"
                if action != "camera" and not refresh:
                    raise ValueError("模拟飞行中，请等待任务结束")
            if old and old.flight and action == "optics":
                old.flight.optics.configure(body["source"], body.get("light"))
                return old.status()
            previous = None
            if old and old.flight and action == "reset":
                previous = old.flight.optics.status()
                action = "load"
                body = dict(body, world=old.source, mid360=old.flight.payload)
            if (old and old.task_map and action in ("move", "delete")
                    and body.get("name") == "guard_frame"):
                raise ValueError("场地防护网不可移动或删除，可在视图中切换显示方式")
            if old and old.flight and action in ("move", "delete") and body.get("name") == "iris":
                raise ValueError("请通过重置世界恢复 PX4 飞机")
            if action == "load_task" and old and old.flight:
                return load_task(old.source, body["task"])
            if action == "mission" and old and old.flight:
                if old.stats.get("paused", True):
                    raise ValueError("请先运行仿真")
                item = load_task(old.source, body["task"])
                if item['digest'] != body.get('digest'):
                    raise ValueError('任务内容已变化，请重新加载')
                old.flight.start(item, old.env, body.get('target'), body.get('intent',''),
                                 body.get('reuse', False), body.get('preview', False))
            elif action == "load":
                path = self.worlds[body["world"]]
                payload = None
                if supports_iris(path):
                    payload = mid360.validate(body.get("mid360", mid360.DEFAULT))
                elif "mid360" in body:
                    raise ValueError("当前世界不支持 Iris 传感器挂载")
                self.session = Session(self, path=path, payload=payload)
                if previous and previous["source"] == "enhanced":
                    self.session.flight.optics.configure("enhanced", previous["light"])
            elif action == "attach":
                world = body["world"].strip()
                if not world or len(world) > 128:
                    raise ValueError("请输入外部世界名")
                self.session = Session(self, world=world)
            elif action == "stop":
                self.session = None
            elif old:
                old.command(body)
            else:
                raise ValueError("请先加载世界")
            if old and self.session is not old:
                old.close()
            return self.session.status() if self.session else {}


class Handler(SimpleHTTPRequestHandler):
    disable_nagle_algorithm = True

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB), **kwargs)

    def log_message(self, *args):
        pass

    def reply(self, data, mime="application/json", code=200, tag=None):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(code)
        if tag:
            self.send_header("ETag", tag)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def local(self):
        host = self.headers.get("Host")
        return host in (f"localhost:{args.port}", f"127.0.0.1:{args.port}")

    def do_HEAD(self):
        if not self.local():
            return self.send_error(403)
        return super().do_HEAD()

    def upload_frame(self, session):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            kind = self.headers.get_content_type()
            if kind == 'application/octet-stream' and length == RGB_BYTES:
                rgb, error = self.rfile.read(length), ''
            elif kind == 'text/plain' and 0 < length <= 512:
                rgb, error = b'', self.rfile.read(length).decode(errors='replace')
            else:
                return self.send_error(400)
            accepted = session.flight.optics.submit(
                self.headers.get("X-Quad-Renderer", ""), self.headers.get("X-Quad-Frame", ""),
                session.revision, rgb, error, self.headers.get("X-Quad-Exposure", ""))
            self.reply(dict(accepted=accepted))
        except (ValueError, TypeError, OSError):
            self.send_error(400)

    def do_POST(self):
        session = service.session
        if (session and session.flight and self.path == f"/api/gazebo/{session.id}/render"
                and self.local() and self.headers.get("Origin") == "http://" + self.headers["Host"]):
            return self.upload_frame(session)
        if (not self.local() or self.path != "/api/gazebo/control" or
                self.headers.get("Origin") != "http://" + self.headers["Host"] or
                self.headers.get_content_type() != "application/json"):
            return self.send_error(403)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 16384:
                raise ValueError("无效的请求大小")
            self.reply(service.command(json.loads(self.rfile.read(length))))
        except (KeyError, ValueError, TypeError, AttributeError, OSError, ET.ParseError,
                subprocess.SubprocessError) as error:
            self.reply({"error": str(error)}, code=400)

    def stream(self, session):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seq = -1
        next_pose = 0
        while not session.closed.is_set():
            with session.frame:
                session.frame.wait_for(lambda: seq != session.seq or session.closed.is_set(), 2)
                seq = session.seq
                poses = session.poses
            # A named event shares the existing pose stream. No extra polling or
            # writes to the simulator, even when the browser is recording.
            if session.flight and time.monotonic() >= next_pose:
                next_pose = time.monotonic() + .1
                pose = observe(session.directory)
                if pose:
                    self.wfile.write(b"event: aircraft\ndata: " + json.dumps(pose).encode() + b"\n\n")
            self.wfile.write(b"data: " + json.dumps(poses, separators=(",", ":")).encode() + b"\n\n")

    def airsim(self, path):
        if path == "/airsim/replay":
            with Path(args.airsim_replay).open("rb") as replay:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(os.fstat(replay.fileno()).st_size))
                self.end_headers()
                self.copyfile(replay, self.wfile)
            return
        route = path.removeprefix("/airsim")
        allowed = ("/", "/flight", "/frame", "/state", "/flight-data")
        if route not in allowed and not re.fullmatch(r"/shot/[0-9]{19}/[0-9]{1,5}", route):
            return self.send_error(404)
        upstream = HTTPConnection("127.0.0.1", args.airsim_view_port, timeout=3)
        try:
            upstream.request("GET", route)
            with upstream.getresponse() as response:
                content = response.read(24 * 1024 * 1024 + 1)
                if len(content) > 24 * 1024 * 1024:
                    return self.send_error(502, "AirSim response too large")
                mime = response.getheader("Content-Type", "application/octet-stream")
                return self.reply(content, mime, code=response.status)
        except (OSError, HTTPException):
            return self.reply({"error": "AirSim 观测服务尚未启动"}, code=503)
        finally:
            upstream.close()

    def do_GET(self):
        if not self.local():
            return self.send_error(403)
        path = urlsplit(self.path).path
        if args.airsim_replay and path == "/api/airsim/status":
            return self.reply({"enabled": True})
        if args.airsim_replay and path.startswith("/airsim/"):
            return self.airsim(path)
        if not path.startswith("/api/gazebo/"):
            if path.startswith(("/api/", "/ws")):
                return self.reply({"error": "设备服务未连接"}, code=404)
            return super().do_GET()
        route = path[len("/api/gazebo/"):]
        session = service.session
        try:
            if route.startswith("nuedc/"):
                name = route[len("nuedc/"):]
                if name not in {"habitat", "platform", "circuit", "rack_A", "rack_B", "rack_C", "rack_D",
                                "net_short", "net_long", "net_top", "face_A", "face_B", "face_C", "face_D"}:
                    return self.send_error(404)
                path = HERE / "models/nuedc/materials/textures" / (name + ".png")
                return self.reply(path.read_bytes(), "image/png")
            if route == "renderer":
                if (self.headers.get("X-Quad-Host") != "1" or "Origin" in self.headers
                        or "Sec-Fetch-Site" in self.headers):
                    return self.send_error(403)
                token = session.flight.optics.ticket() if session and session.flight and not session.closed.is_set() else ""
                return self.reply(dict(id=session.id, token=token) if token else {})
            if route == "plans":
                return self.reply(task_previews())
            if route == "catalog":
                return self.reply(service.scan())
            if route == "status":
                return self.reply(session.status() if session else {})
            if not session or not route.startswith(session.id + "/"):
                return self.reply({"error": "会话已关闭"}, code=404)
            route = route.split("/", 1)[1]
            if route == "render" and session.flight:
                pose = None if session.stats.get("paused", True) else observe(session.directory, timed=True)
                return self.reply(session.flight.optics.request(
                    self.headers.get("X-Quad-Renderer", ""), session.revision, pose, session.poses))
            if route == "enhanced.jpg" and session.flight:
                frame = session.flight.optics.preview()
                return self.reply(frame, "image/jpeg") if frame else self.reply(b"", code=204)
            if re.fullmatch(r"draw/draw_[0-9a-f]{16}_[ABCD]", route):
                path = session.directory / "draw/textures" / (route[5:] + ".png")
                return self.reply(path.read_bytes(), "image/png")
            if route == "scene":
                return self.reply(session.scene)
            if route == "mid360.pcd" and session.flight and session.flight.receiver:
                return self.reply(session.flight.receiver.pcd(), "application/octet-stream")
            if route == "poses":
                return self.stream(session)
            if route.startswith("asset/"):
                return self.reply(*session.asset(route[6:]))
            if route == "camera":
                session.camera_seen = time.monotonic()
                if session.active and session.camera == session.active and session.image.exists():
                    with session.image.open("rb") as image:
                        tag = f'"{os.fstat(image.fileno()).st_mtime_ns}"'
                        if self.headers.get("If-None-Match") != tag:
                            return self.reply(image.read(), "image/jpeg", tag=tag)
                return self.reply(b"", code=204)
            self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (KeyError, OSError, ValueError, subprocess.SubprocessError) as error:
            self.reply({"error": str(error)}, code=400)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=18771)
    parser.add_argument("--model-dir", type=Path, action="append", default=[])
    parser.add_argument("--world-dir", type=Path, action="append", default=[])
    parser.add_argument("--bridge", required=True)
    parser.add_argument("--airsim-replay", type=Path)
    parser.add_argument("--airsim-view-port", type=int, default=18772)
    args = parser.parse_args()
    service = Service(args)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"http://127.0.0.1:{args.port}/?gazebo", flush=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        with service.lock:
            if service.session:
                service.session.close()
        server.server_close()
