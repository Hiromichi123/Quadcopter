"""Offline scene photos. No PX4, Point-LIO, model inference or flight control runs here."""

import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import cv2

repo = Path("/workspace/Quadcopter")
sys.path.insert(0, str(repo / "support/optional/jxg_web_server/simulation"))
from flight import PX4, prepare
from server import HERE, Service, endpoint, expand, stop

dest = Path("/artifacts/edge-h25/preview")
dest.mkdir(exist_ok=True)
service = Service(SimpleNamespace(bridge="", world_dir=[], model_dir=[]))
env = service.env.copy()
env.update(GAZEBO_MASTER_URI=endpoint(), GAZEBO_IP="127.0.0.1")
env["GAZEBO_MODEL_PATH"] = str(PX4 / "models") + ":" + env["GAZEBO_MODEL_PATH"]
root, world, _ = expand(HERE / "worlds/nuedc_2025.world", "world", env)
with tempfile.TemporaryDirectory() as d:
    tmp = Path(d)
    prepare(world, tmp, repo / "build/gazebo-web/px4_observer.so", 2)
    iris = world.find("model[@name='iris']")
    iris.find("pose").text = "4.5 0.5 0.053 0 0 0"
    for el in list(iris):
        if el.tag in ("plugin", "static", "include", "joint"):
            iris.remove(el)
    for el in iris.findall("link"):
        for sensor in el.findall("sensor"):
            el.remove(sensor)
    ET.SubElement(iris, "static").text = "true"
    shots = {
        "hall": ((-0.56, -2.18, 3.97), (2.5, 2, 0.72), 1.57),
        "mount": ((4.885, 0.064, 0.395), (4.5, 0.5, 0.108), 1.10),
    }
    for name, (xyz, target, fov) in shots.items():
        x, y, z = xyz
        dx, dy, dz = [b - a for a, b in zip(xyz, target)]
        rpy = (0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx))
        (tmp / name).mkdir()
        world.append(
            ET.fromstring(f"""<model name="{name}_photo"><static>true</static>
          <pose>{" ".join(map(str, (*xyz, *rpy)))}</pose><link name="rig">
          <sensor name="camera_{name}" type="camera"><always_on>true</always_on><update_rate>2</update_rate>
          <camera><horizontal_fov>{fov}</horizontal_fov>
          <image><width>1440</width><height>900</height><format>R8G8B8</format></image>
          <clip><near>0.02</near><far>30</far></clip>
          <save enabled="true"><path>{tmp / name}</path></save></camera>
          </sensor></link></model>""")
        )
    ET.ElementTree(root).write(tmp / "photo.world")
    with (dest / "render.log").open("w") as log:
        proc = subprocess.Popen(
            ["gzserver", "--verbose", str(tmp / "photo.world")],
            env=env,
            stdout=log,
            stderr=log,
        )
        try:
            for _ in range(200):
                if all(
                    len(
                        list((tmp / name).glob("*.jpg"))
                        + list((tmp / name).glob("*.png"))
                    )
                    >= 3
                    for name in shots
                ):
                    break
                if proc.poll() is not None:
                    raise RuntimeError("renderer exited")
                time.sleep(0.1)
            for name in shots:
                pics = sorted((tmp / name).glob("*"))
                if not pics:
                    raise RuntimeError("no camera frames")
                path = pics[-2]
                if cv2.imread(str(path)) is None:
                    raise RuntimeError("invalid render")
                shutil.copyfile(path, dest / (name + path.suffix))
                print(name, path.name)
        finally:
            stop(proc)
