"""Create an isolated Gazebo Classic session with the packaged PX4 only."""

import contextlib
import os
import shutil
import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [
    str(ROOT / "support/optional" / mod)
    for mod in ("jxg_web_server/simulation", "airsim")
] + ["/artifacts/px4", str(ROOT / "mission_planner")]
from server import HERE, Service, Session


@contextlib.contextmanager
def simulator(year, out, draw_seed=None, trace_deck=False):
    if year not in (2024, 2026):
        raise ValueError(year)
    args = SimpleNamespace(
        bridge=str(ROOT / "build/gazebo-web/bridge"), world_dir=[], model_dir=[]
    )
    service = Service(args)
    if trace_deck:
        if year != 2026 or trace_deck not in ("stock", "pad"):
            raise ValueError("deck traces require the 2026 circuit")
        service.env["QUAD_DIAG_DECK"] = trace_deck
    if draw_seed is not None:
        if year != 2024 or type(draw_seed) is not int or not 0 <= draw_seed < 2**32:
            raise ValueError("invalid isolated draw")
        service.env["QUAD_RACK_SEED"] = str(draw_seed)
    with contextlib.closing(Session(service, HERE / f"worlds/nuedc_{year}.world")) as s:
        try:
            for _ in range(150):
                if s.flight.status()["ready"]:
                    break
                time.sleep(0.2)
            else:
                raise RuntimeError(s.flight.status())
            os.environ["QUAD_SITL_INSTANCE"] = str(s.flight.instance)
            time.sleep(4.5)
            yield s.directory
        finally:
            if trace_deck:
                # Stop the isolated logger before copying its last block.
                s.flight.close()
                for file in sorted((s.directory / "log").glob("*/*.ulg")):
                    shutil.copy(file, out / (file.parent.name + "-" + file.name))
                trace = s.directory / "deck-contact.csv"
                if trace.is_file():
                    shutil.copy(trace, out)
            if draw_seed is not None and (s.directory / "draw").is_dir():
                shutil.copytree(s.directory / "draw", out / "draw")
            for file in ["server.log", "px4.log", "scene.world"]:
                if (s.directory / file).exists():
                    shutil.copy(s.directory / file, out)
