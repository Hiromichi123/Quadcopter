"""Render the real 640x480 sensor on a fixed Iris, with no PX4 and no motion commands."""

import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import cv2 as cv

REPO = Path("/workspace/Quadcopter")
sys.path.insert(0, str(REPO / "support/optional/jxg_web_server/simulation"))
from flight import prepare
from server import HERE, Service, endpoint, expand, stop

dest = Path("/artifacts/edge-h25/calibration")
dest.mkdir(parents=True, exist_ok=True)
service = Service(SimpleNamespace(bridge="", world_dir=[], model_dir=[]))
env = service.env.copy()
env.update(GAZEBO_MASTER_URI=endpoint(), GAZEBO_IP="127.0.0.1")
root, world, _ = expand(HERE / "worlds/nuedc_2025.world", "world", env)
with tempfile.TemporaryDirectory() as d:
    tmp = Path(d)
    prepare(world, tmp, REPO / "build/gazebo-web/px4_observer.so", 2)
    iris = world.find("model[@name='iris']")
    for el in list(iris):
        if el.tag == "plugin" and el.get("name") != "quad_observer":
            iris.remove(el)
        if el.tag in ("static", "include", "joint"):
            iris.remove(el)
    ET.SubElement(iris, "static").text = "true"
    for el in list(iris.findall("link")):
        if el.get("name") != "base_link":
            iris.remove(el)
    for a, b in [(3, 5), (6, 4), (3, 7), (7, 3), (5, 1), (8, 6), (4, 2)]:
        iris.find("pose").text = f"{a * 0.5} {b * 0.5} 1.253 0 0 0"
        ET.ElementTree(root).write(tmp / "camera.world")
        ppm = tmp / "down.ppm"
        if ppm.exists():
            ppm.unlink()
        with (dest / "camera.log").open("ab") as log:
            proc = subprocess.Popen(
                ["gzserver", "--verbose", str(tmp / "camera.world")],
                env=env,
                stdout=log,
                stderr=log,
            )
            try:
                for _ in range(150):
                    if ppm.exists():
                        break
                    if proc.poll() != None:
                        raise RuntimeError("renderer exited")
                    time.sleep(0.1)
                time.sleep(0.6)
                im = cv.rotate(cv.imread(str(ppm)), cv.ROTATE_180)
                if not cv.imwrite(str(dest / f"A{a}B{b}.png"), im):
                    raise RuntimeError("no frame")
                print(a, b, im.mean(), flush=True)
            finally:
                stop(proc)
