"""Isolated 2024 SITL rack fixtures. Only the Gazebo launcher gets the permutation."""

from hashlib import sha256
import json
from pathlib import Path
import random
from xml.etree import ElementTree as ET

import cv2 as cv
import numpy as np

FACES = "ABCD"
TEXTURES = Path(__file__).parent / "models/nuedc/materials/textures"


def square(j):
    x = 500 * (1 + j % 3)
    y = 400 * (1 + j // 3)
    return np.s_[y - 95 : y + 95, x - 95 : x + 95]


def build(world, directory, seed):
    """Copy the printed QR cards pixel for pixel, preserving wall geometry and side labels."""
    if (
        type(seed) is not int
        or not 0 <= seed < 2**32
        or world.get("name") != "nuedc_2024"
    ):
        raise ValueError("expected a 2024 world and a 32-bit rack seed")
    scripts = [
        s
        for s in world.findall(".//visual/material/script")
        if s.findtext("name", "").startswith("NUEDC/rack_")
    ]
    if [s.findtext("name") for s in scripts] != ["NUEDC/rack_" + f for f in FACES]:
        raise ValueError("expected four original face materials")
    root = (directory / "draw").resolve()
    folder = root / "textures"
    folder.mkdir(parents=True)
    (root / "scripts").mkdir()
    pool = []
    for face in FACES:
        img = cv.imread(str(TEXTURES / f"rack_{face}.png"))
        if img is None or img.shape != (1200, 2000, 3):
            raise ValueError("invalid source rack texture")
        pool.extend(img[square(j)].copy() for j in range(6))
    random.Random(seed).shuffle(pool)
    tag = sha256(b"".join(tile.tobytes() for tile in pool)).hexdigest()[:16]
    materials = []
    for i, (face, script) in enumerate(zip(FACES, scripts)):
        img = np.full((1200, 2000, 3), 255, np.uint8)
        for j in range(6):
            img[square(j)] = pool[6 * i + j]
        texture = f"draw_{tag}_{face}.png"
        if not cv.imwrite(str(folder / texture), img):
            raise OSError(texture)
        name = f"NUEDC/draw_{tag}_{face}"
        script.clear()
        for part in ("scripts", "textures"):
            ET.SubElement(script, "uri").text = (root / part).as_uri()
        ET.SubElement(script, "name").text = name
        materials.append(f"""material {name}
{{
  technique
  {{
    pass
    {{
      lighting off
      texture_unit
      {{
        texture {texture}
        filtering anisotropic
        max_anisotropy 8
      }}
    }}
  }}
}}
""")
    (root / "scripts/draw.material").write_text("\n".join(materials))
    (root / "fixture.json").write_text(json.dumps(dict(seed=seed, tag=tag, version=1)))
