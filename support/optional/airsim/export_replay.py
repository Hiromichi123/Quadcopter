"""Create a self-contained flight replay with the exact PNGs sent to the model."""
import argparse
import base64
import hashlib
import json
from pathlib import Path


def read_log(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def image(data, kind):
    return f"data:image/{kind};base64," + base64.b64encode(data).decode("ascii")


def bundle(folder):
    rows = read_log(folder / "trace.jsonl")
    log = read_log(folder.parents[1] / "agent" / f"flight-{folder.name}.jsonl")
    events, evidence, route, shots = [], [], [], []
    for i, row in enumerate(rows):
        if row["run"] != folder.name or row["i"] != i:
            raise ValueError("Mismatched telemetry")
        shots.append(image((folder / f"{i}.jpg").read_bytes(), "jpeg"))
    for entry in log:
        kind, data = entry["event"], entry["data"]
        if kind == "request":
            value = data["role"]
        elif kind == "decision":
            value = data["decision"]
        elif kind == "receipt":
            value = data["result"].get("observation", {})
            if not value:
                continue
            row = rows[value["frame_index"]]
            if row["ros_stamp_ns"] != str(value["stamp_ns"]) or value["flight"] != folder.name:
                raise ValueError("Mismatched observation")
            png = (folder / (row["ros_stamp_ns"] + ".png")).read_bytes()
            if hashlib.sha256(png).hexdigest() != value["image_sha256"]:
                raise ValueError("Image digest mismatch")
            route.append(value["cell"])
            caption = f"模型输入 e{len(route)} · {value['cell']} · {row['t']:.1f} s"
            evidence.append(dict(caption=caption, src=image(png, "png")))
        elif kind == "finish":
            value = {"code": data["code"]}
        else:
            continue
        events.append([entry["ms"], kind, value])
    title = " → ".join([rows[0]["cell"], *route, rows[-1]["cell"]])
    return dict(title=title, rows=rows, events=events, shots=shots, evidence=evidence)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    template = Path(__file__).with_name("flight.html").read_text()
    payload = json.dumps([bundle(r) for r in args.runs], ensure_ascii=False).replace("<", r"\u003c")
    tag = '<script type="application/json" id="bundle">' + payload + '</script>'
    args.output.write_text(template.replace("<!-- OFFLINE -->", tag), encoding="utf-8")


if __name__ == "__main__":
    main()
