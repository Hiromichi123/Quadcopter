"""Bounded inference probes using six occupied Gazebo cells and an empty neighbour."""

import base64
import json
import time
from pathlib import Path
from urllib.request import Request, urlopen

import cv2 as cv
from mission_planner.contract import encode, obj, validate

from vision import rectify

root = Path.home() / "quad-edge"


def probe(k, repeat):
    a, b = int(k[1]), int(k[3])
    patch = rectify(
        cv.imread(str(root / "calibration" / (k + ".png"))),
        (a * 0.5, b * 0.5, 1.253, 0.0, 0.0, 0.0),
        a,
        b,
    )
    im = cv.resize(patch[54:186, 54:186], (448, 448), interpolation=cv.INTER_CUBIC)
    pic = base64.b64encode(cv.imencode(".png", im)[1]).decode()
    schema = obj({"count": {"type": "integer", "enum": [0, 1, 2, 3, 4]}})
    prompt = "单个地块的俯视图，按动物剪贴图的个体数计数。可能有象、虎、狼、猴、孔雀，也可能为空。排除树木、虚线和河流。只返回 count。"
    body = dict(
        model="local",
        temperature=0,
        max_tokens=48,
        stream=False,
        messages=[
            dict(
                role="user",
                content=[
                    dict(type="text", text=prompt),
                    dict(
                        type="image_url",
                        image_url={"url": "data:image/png;base64," + pic},
                    ),
                ],
            )
        ],
        response_format=dict(
            type="json_schema",
            json_schema=dict(name="count", strict=True, schema=schema),
        ),
    )
    t = time.time()
    req = Request(
        "http://127.0.0.1:18080/v1/chat/completions",
        data=encode(body).encode(),
        headers={"Content-Type": "application/json"},
    )
    with urlopen(req, timeout=120) as f:
        r = json.load(f)
    result = json.loads(r["choices"][0]["message"]["content"])
    validate(result, schema)
    print(
        encode(
            dict(
                cell=k,
                repeat=repeat,
                begin=t,
                end=time.time(),
                data=result,
                usage=r.get("usage"),
                timings=r.get("timings"),
            )
        ),
        flush=True,
    )


for k in ["A3B5", "A6B4", "A4B2", "A3B7", "A5B1", "A7B3", "A8B6"]:
    probe(k, 0)
