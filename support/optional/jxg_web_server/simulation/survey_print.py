"""Bind one host-generated 2025 texture to an isolated Gazebo world."""

from hashlib import sha256
import json
from pathlib import Path
import re
from xml.etree import ElementTree as ET

import cv2 as cv
import numpy as np


def bind(world, directory, run):
    if not re.fullmatch(r"[a-zA-Z0-9_-]{1,45}", run):
        raise ValueError("invalid survey run")
    source = Path("/artifacts/edge-h25") / (run + "-host") / "habitat.png"
    install(world, directory, source.read_bytes())


def install(world, directory, data):
    scripts = [
        s
        for s in world.findall(".//visual/material/script")
        if s.findtext("name") == "NUEDC/habitat"
    ]
    if world.get("name") != "nuedc_2025" or len(scripts) != 1:
        raise ValueError("expected a single 2025 habitat")
    if not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("expected habitat PNG")
    image = cv.imdecode(np.frombuffer(data, np.uint8), cv.IMREAD_UNCHANGED)
    if image is None or image.shape != (3200, 4000, 3) or image.dtype != np.uint8:
        raise ValueError("invalid habitat dimensions")
    digest = sha256(data).hexdigest()
    stem = "survey_" + digest[:16]
    root = (directory / "survey").resolve()
    (root / "textures").mkdir(parents=True)
    (root / "scripts").mkdir()
    (root / "textures" / (stem + ".png")).write_bytes(data)
    script = scripts[0]
    script.clear()
    for item in ("scripts", "textures"):
        ET.SubElement(script, "uri").text = (root / item).as_uri()
    name = "NUEDC/" + stem
    ET.SubElement(script, "name").text = name
    (root / "scripts/survey.material").write_text(f"""material {name}
{{
  technique
  {{
    pass
    {{
      lighting off
      texture_unit
      {{
        texture {stem}.png
        filtering anisotropic
        max_anisotropy 8
      }}
    }}
  }}
}}
""")
    (root / "fixture.json").write_text(
        json.dumps(dict(texture_sha256=digest, material=name))
    )
