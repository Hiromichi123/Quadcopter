"""Hardware probes. No command topics, mode requests, actuator or FCU writes."""

import fcntl
import ipaddress
import json
import math
import os
import re
import subprocess
import termios
import time
import tty
from pathlib import Path

import yaml


def config_issues(cfg, paths):
    problems = []
    driver = json.loads(paths["livox_json"].read_text())
    mapping = yaml.safe_load(paths["mapping_yaml"].read_text())["/**"]["ros__parameters"]
    host = driver["MID360"]["host_net_info"]
    if any(host[k + "_ip"] != cfg["host_ip"] for k in ("cmd_data", "push_msg", "imu_data", "point_data")):
        problems.append("Livox host IP mismatch")
    units = driver["lidar_configs"]
    if len(units) != 1 or units[0]["ip"] != cfg["mid360_ip"]:
        problems.append("Livox device IP mismatch")
    if any(any(float(v) != 0 for v in d["extrinsic_parameter"].values()) for d in units):
        problems.append("driver extrinsic is not identity")
    if (
        mapping["preprocess"]["lidar_type"] != 1
        or not mapping["mapping"]["imu_en"]
        or mapping["mapping"]["acc_norm"] != 1
        or mapping["mapping"]["imu_time_inte"] != 0.005
        or mapping["odometry"]["publish_odometry_without_downsample"]
        or mapping["common"]["lid_topic"].lstrip("/") != "livox/lidar"
        or mapping["common"]["imu_topic"].lstrip("/") != "livox/imu"
    ):
        problems.append("Point-LIO input profile differs")
    return problems


def link_status(cfg):
    iface = cfg["interface"]
    host = ipaddress.IPv4Address(cfg["host_ip"])
    target = ipaddress.IPv4Address(cfg["mid360_ip"])
    if target == host or target.is_multicast or not target.is_private or target.is_loopback:
        raise ValueError("unexpected MID-360 address")
    result = {"device": iface, "host": str(host), "target": str(target), "seen": False}
    route = subprocess.run(["ip", "-j", "route", "get", str(target)], text=True, capture_output=True)
    if route.returncode:
        return result
    path = json.loads(route.stdout)[0]
    if path["dev"] != iface or path.get("prefsrc") != str(host) or "gateway" in path:
        return result
    response = subprocess.run(["ping", "-n", "-c1", "-W1", "-I", iface, str(target)], capture_output=True)
    entries = json.loads(
        subprocess.check_output(["ip", "-j", "neigh", "show", "to", str(target), "dev", iface])
    )
    result["neighbor"] = entries
    result["seen"] = response.returncode == 0 or any("REACHABLE" in e["state"] for e in entries)
    return result


def device(cfg, serial):
    key, folder, pattern = (
        ("fcu_by_id", "/dev/serial/by-id", r"/dev/tty(?:ACM|USB)[0-9]+")
        if serial
        else ("camera_by_id", "/dev/v4l/by-id", r"/dev/video[0-9]+")
    )
    name = cfg[key]
    if not name or Path(name).parent != Path(folder) or not Path(name).is_symlink():
        raise ValueError("set " + key + " to a verified device in " + folder)
    target = Path(name).resolve(strict=True)
    if not re.fullmatch(pattern, str(target)) or not target.is_char_device():
        raise ValueError("unexpected device path")
    if (
        not os.access(target, os.R_OK)
        or subprocess.run(["fuser", str(target)], capture_output=True).returncode != 1
    ):
        raise RuntimeError(f"{target} already open or no read permission")
    return target


def doctor(cfg, files):
    import cv2
    import mission_planner
    import numpy as np
    import quad_flight
    from ament_index_python.packages import get_package_prefix

    components = {k: str(v) for k, v in files.items()}
    models = Path.home() / "quad-edge/models"
    components["mavros"] = get_package_prefix("mavros") + "/lib/mavros/mavros_node"
    components["geoid"] = "/usr/share/GeographicLib/geoids/egm96-5.pgm"
    components["planner"] = mission_planner.__file__
    components["flight_system"] = quad_flight.__file__
    components["llama"] = str(models.parent / "cuda/bin/llama-server")
    for name in ("Qwen3VL-8B-Instruct-Q8_0.gguf", "mmproj-Qwen3VL-8B-Instruct-F16.gguf"):
        components[name] = str(models / name)
    issues = [k + " missing" for k, v in components.items() if not Path(v).is_file()]
    if not issues:
        issues.extend(config_issues(cfg, files))
    link = link_status(cfg)
    if not link["seen"]:
        issues.append("MID-360 neighbor not confirmed")
    if cfg["base_to_imu_m"] is None:
        issues.append("base to IMU lever arm unmeasured")
    for serial in (True, False):
        try:
            device(cfg, serial)
        except (ValueError, OSError, RuntimeError) as exc:
            issues.append(str(exc))
    found = {
        folder: sorted(str(d) for d in Path(folder).glob("*"))
        for folder in ("/dev/serial/by-id", "/dev/v4l/by-id")
    }
    return dict(
        components=components,
        opencv=cv2.__version__,
        numpy=np.__version__,
        link=link,
        candidates=found,
        issues=issues,
    )


def inspect_fd(fd, baud, decoder, system):
    rate = {57600: termios.B57600, 115200: termios.B115200, 460800: termios.B460800, 921600: termios.B921600}[
        baud
    ]
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd, termios.TCSANOW)
        attrs = termios.tcgetattr(fd)
        attrs[4:6] = [rate, rate]
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[2] &= ~termios.CRTSCTS
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        proc = subprocess.run([decoder, str(system)], stdin=fd, capture_output=True, text=True, timeout=9)
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, old)
    errors = {
        2: "system ID",
        3: "serial read",
        4: "armed or unexpected vehicle",
        5: "heartbeat gap",
        6: "heartbeat timeout",
    }
    return dict(
        lines=proc.stdout.splitlines(),
        issues=[] if not proc.returncode else [errors.get(proc.returncode, "decoder error")],
    )


def fcu(cfg, files):
    path = device(cfg, True)
    if type(cfg["system_id"]) is not int or not 1 <= cfg["system_id"] <= 255:
        raise ValueError("invalid system id")
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK | os.O_NOFOLLOW)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        return inspect_fd(fd, cfg["baud"], files["heartbeat"], cfg["system_id"])
    finally:
        os.close(fd)


def camera(cfg, out, collect):
    import cv2

    path = device(cfg, False)
    cam = cv2.VideoCapture(str(path), cv2.CAP_V4L2)
    try:
        if not cam.isOpened():
            raise RuntimeError("V4L2 open failed")
        w, h = cfg["camera_size"]
        hz = cfg["camera_hz"]
        if not all(type(x) is int and x > 0 for x in (w, h, hz)) or hz > 120:
            raise ValueError("invalid camera profile")
        cam.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cam.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        cam.set(cv2.CAP_PROP_FPS, hz)
        times = []
        means = []
        total = hz * (30 if collect else 3)
        for i in range(total + 10):
            ok, frame = cam.read()
            if not ok or frame is None or frame.shape != (h, w, 3):
                raise RuntimeError("bad frame or camera size mismatch")
            if i < 10:
                continue
            times.append(time.monotonic())
            means.append(float(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).mean()))
            if (collect and len(times) % hz == 0) or (not collect and len(times) in (1, total)):
                if not cv2.imwrite(str(out / f"camera-{i:05d}.png"), frame):
                    raise RuntimeError("image save failed")
        fps = (len(times) - 1) / (times[-1] - times[0])
        issues = []
        if not math.isfinite(fps) or fps < hz * 0.8 or max(b - a for a, b in zip(times, times[1:])) > 5 / hz:
            issues.append("camera slow or stalled")
        if min(means) < 3 or max(means) > 252:
            issues.append("camera under- or over-exposed")
        return dict(size=[w, h], fps=round(fps, 2), frames=len(times), issues=issues)
    finally:
        cam.release()
