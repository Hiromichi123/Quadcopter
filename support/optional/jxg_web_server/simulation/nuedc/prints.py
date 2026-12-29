"""Build simulation print materials in millimetres from the extracted NUEDC attachments."""
from pathlib import Path
import argparse
import json
import random
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
TEX = ROOT.parent / "models/nuedc/materials/textures"
TEX.mkdir(parents=True, exist_ok=True)


def render(args, out):
    subprocess.run(["convert", *map(str, args), "-strip", "-depth", "8", "PNG24:" + str(out)], check=True)


def face_tabs():
    # Stroke labels avoid depending on a particular typeface at build time.
    for face, strokes in {
        "A": "polyline 197,108 230,22 263,108 line 208,80 252,80",
        "B": "polyline 204,108 204,24 240,24 256,34 256,52 241,64 204,64 "
             "polyline 241,64 258,76 258,96 244,108 204,108",
        "C": "polyline 258,37 245,24 217,24 202,40 202,92 217,108 245,108 258,95",
        "D": "polyline 204,108 204,24 236,24 257,44 257,88 236,108 204,108"
    }.items():
        render(["-size","460x132","xc:#184d65","-fill","none","-stroke","white",
                "-strokewidth","13","-draw",strokes], TEX/f"face_{face}.png")


def racks(folder):
    ids = list(range(1, 25))
    random.Random(2024).shuffle(ids)
    labels = {}
    for face in "ABCD":
        cmd = ["-size", "2000x1200", "xc:white"]
        for j in range(6):
            number = ids.pop()
            # Front view, left to right, high row first. Bottom edge at 600 mm.
            x, y = 500*(1+j%3), 400*(1+j//3)
            cmd += ["(", folder/f"{number}.png", "-sample", "190x190", ")",
                    "-geometry", f"+{x-95}+{y-95}", "-composite"]
            labels[face+str(j+1)] = number
        render(cmd, TEX/f"rack_{face}.png")
    return labels


# Crop windows refer to the 580x820 overview of the 4963x7019 attachment.
CROPS = {
    "peacock": (20, 28, 197, 174), "wolf": (401, 33, 552, 177),
    "monkey": (23, 324, 176, 467), "elephant": (26, 477, 183, 612),
    "tiger": (43, 636, 180, 814)
}
# Fixed draw. Coordinates are measured from the lower left, in mm.
ANIMALS = [
    ("elephant", 1500, 3500, -36), ("elephant", 2500, 3500, 48),
    ("wolf", 1440, 2555, -25), ("wolf", 1550, 2415, -32),
    ("tiger", 500, 1500, 21), ("tiger", 3500, 1500, -30),
    ("monkey", 3960, 2990, -12), ("peacock", 2500, 500, 6),
    ("peacock", 2850, 2090, 38), ("monkey", 3160, 2080, -14)
]


def habitat(folder, animals=ANIMALS, output=None):
    # Rasterise at 1 px/mm then reduce once, keeping the physical dimensions.
    cmd = [ "-stroke", "#808080",
           "-strokewidth", "0.5", "-fill", "none"]
    lines = ["stroke-dasharray 32,16"]
    for x in range(250, 4751, 500):
        lines.append(f"line {x},250 {x},3750")
    for y in range(250, 3751, 500):
        lines.append(f"line 250,{y} 4750,{y}")
    cmd += ["-draw", " ".join(lines), "-stroke", "black", "-strokewidth", "18",
            "-draw", "polyline 250,250 4750,250 4750,3750", "-stroke", "none",
            "-fill", "#b4b4b4", "-draw", "rectangle 1250,2250 2749,2749",
            "-fill", "red", "-draw", "circle 4500,3500 4750,3500"]
    sheet = next(folder.rglob("动物体态*.png"))
    with tempfile.TemporaryDirectory() as tmp:
        ground = Path(tmp)/"ground.png"
        resize = ["gm", "convert"] if shutil.which("gm") else ["convert"]
        subprocess.run([*resize,next(folder.rglob("地貌图.png")), "-resize","5000x4000!", "-depth", "8",ground], check=True)
        cmd.insert(0, ground)
        for name, (l,t,r,b) in CROPS.items():
            crop = f"{round((r-l)*4963/580)}x{round((b-t)*7019/820)}+{round(l*4963/580)}+{round(t*7019/820)}"
            subprocess.run(["convert", sheet, "-crop", crop, "+repage", "-fuzz", "10%",
                            "-transparent", "white", "-trim", "+repage", Path(tmp)/(name+".png")], check=True)
        for name, x, y, rotation in animals:
            side = 300 if name == "elephant" else 150
            cmd += ["(", Path(tmp)/(name+".png"), "-resize", f"{side}x{side}", "-background", "none",
                    "-rotate", rotation, "+repage", ")", "-gravity", "center",
                    "-geometry", f"{x-2500:+d}{2000-y:+d}", "-composite"]
        render(cmd + ["-resize", "4000x3200!"], output or TEX/"habitat.png")


def track():
    # Reconstruct the low-resolution 611 x 762 print at 1 px/mm using Fig. 1 dimensions.
    paper = ["-size","4000x5000","xc:white","-fill","none","-stroke","black","-strokewidth",20]
    render(paper + ["-draw", "rectangle 10,10 3990,4990 "
        "roundrectangle 1500,750 3000,3750 750,750 line 1300,3000 1700,3000 "
        "circle 1125,3875 1500,3875 circle 1125,3875 1375,3875",
        "-fill","black","-stroke","none","-font","DejaVu-Serif","-pointsize",128,
        "-draw","text 1070,3920 'H' text 1715,3045 'A' text 1570,1545 'B' "
        "text 2840,1545 'C' text 2830,3045 'D' circle 1500,3000 1532,3000 "
        "circle 1500,1500 1532,1500 circle 3000,1500 3032,1500 circle 3000,3000 3032,3000",
        "-resize","2400x3000!"], TEX/"circuit.png")
    render(["-size","600x600","xc:white","-fill","none","-stroke","black","-strokewidth",20,
            "-draw","circle 300,300 550,300 circle 300,300 450,300 line 50,300 550,300 line 300,50 300,550"],
           TEX/"platform.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("qr", type=Path)
    parser.add_argument("wildlife", type=Path)
    args = parser.parse_args()
    face_tabs()
    labels = racks(args.qr)
    track()
    habitat(args.wildlife)
    (ROOT/"draw.json").write_text(json.dumps(dict(qr=labels, blocked=["A3B3","A4B3","A5B3"],
        animals=[dict(species=k,x_mm=x,y_mm=y,clockwise_deg=a) for k,x,y,a in ANIMALS]), indent=2)+"\n")
