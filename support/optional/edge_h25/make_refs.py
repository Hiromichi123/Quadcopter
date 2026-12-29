"""Extract five reference pictures from the original H problem attachment. Run on the host."""

import argparse
import subprocess
from pathlib import Path

import cv2 as c

parser = argparse.ArgumentParser()
parser.add_argument(
    "attachment",
    type=Path,
    help="Directory containing original terrain and species sheets",
)
parser.add_argument("output", type=Path)
args = parser.parse_args()
src = args.attachment
out = args.output / "assets"
out.mkdir(exist_ok=True, parents=True)
static = args.output / "static"
static.mkdir(exist_ok=True)
tex = Path(__file__).resolve().parents[1] / "jxg_web_server/simulation"
bg = c.imread(str(next(src.rglob("地貌图.png"))))
c.imwrite(str(out / "base.png"), c.resize(bg, (2000, 1600), interpolation=c.INTER_AREA))
del bg
sheet = next(src.rglob("动物体态*.png"))
crops = {
    "peacock": (20, 28, 197, 174),
    "wolf": (401, 33, 552, 177),
    "monkey": (23, 324, 176, 467),
    "elephant": (26, 477, 183, 612),
    "tiger": (43, 636, 180, 814),
}
for key, (l, t, r, b) in crops.items():
    crop = f"{round((r - l) * 4963 / 580)}x{round((b - t) * 7019 / 820)}+{round(l * 4963 / 580)}+{round(t * 7019 / 820)}"
    subprocess.run(
        [
            "convert",
            str(sheet),
            "-crop",
            crop,
            "+repage",
            "-fuzz",
            "10%",
            "-transparent",
            "white",
            "-trim",
            "+repage",
            "-resize",
            "300x300",
            "-depth",
            "8",
            str(out / (key + ".png")),
        ],
        check=True,
    )
im = c.imread(str(tex / "models/nuedc/materials/textures/habitat.png"))
for row in range(1, 8):
    for col in range(1, 10):
        x, y = 400 * col, 3200 - 400 * row
        c.imwrite(
            str(static / f"A{col}B{row}.png"),
            c.resize(
                im[y - 360 : y + 360, x - 360 : x + 360],
                (240, 240),
                interpolation=c.INTER_AREA,
            ),
        )
