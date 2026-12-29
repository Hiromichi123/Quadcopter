"""The VLM chooses whether to request another view. It has no movement tool."""

import base64
import hashlib
import time
from urllib.request import Request, urlopen

import cv2 as cv
from mission_planner.contract import decode, encode, obj, validate
from mission_planner.models import Chat
from vision import SPECIES

URL = "http://127.0.0.1:18080/v1/chat/completions"
SCHEMA = obj(
    {
        "animals": {
            "type": "array",
            "minItems": 0,
            "maxItems": 4,
            "items": {"type": "string", "enum": [*SPECIES, "unknown"]},
        }
    }
)
PROMPT = (
    "观察无人机俯视图，黑色虚线围成格子，只记录画面正中央那一个格子内的动物剪贴图。"
    "以动物身体中心是否在格内为准，忽略周边格子里露出的部分。树木、植被、河流都不算动物。"
    "每只动物输出一个英文类别，属于同类也要重复列出。象 elephant，狼 wolf，猴 monkey，虎 tiger，"
    "孔雀 peacock。确定有动物但类别不明用 unknown，空格返回空数组。"
)


def center_crop(patch):
    if patch.shape[:2] != (240, 240):
        raise ValueError("expected rectified 240x240 frame")
    return patch[54:186, 54:186]


def identify(patch, timeout=60):
    rgb = cv.resize(patch, (448, 448), interpolation=cv.INTER_CUBIC)
    png = cv.imencode(".png", rgb)[1].tobytes()
    image_url = "data:image/png;base64," + base64.b64encode(png).decode()
    content = [
        {"type": "text", "text": PROMPT},
        {"type": "image_url", "image_url": {"url": image_url}},
    ]
    body = dict(
        model="local",
        temperature=0,
        max_tokens=64,
        stream=False,
        messages=[{"role": "user", "content": content}],
        response_format={
            "type": "json_schema",
            "json_schema": {"name": "survey", "strict": True, "schema": SCHEMA},
        },
    )
    req = Request(
        URL, data=encode(body).encode(), headers={"Content-Type": "application/json"}
    )
    start = time.monotonic()
    with urlopen(req, timeout=timeout) as f:
        reply = decode(f.read(256_000))
    seconds = time.monotonic() - start
    choice = reply["choices"][0]
    if choice["finish_reason"] != "stop":
        raise ValueError("incomplete response")
    result = decode(choice["message"]["content"])
    validate(result, SCHEMA)
    return dict(
        seconds=seconds,
        sha256=hashlib.sha256(png).hexdigest(),
        animals=result["animals"],
        usage=reply.get("usage"),
        timings=reply.get("timings"),
    )


def review(patch, found, timeout=20):
    crop = cv.resize(patch[40:200, 40:200], (448, 448), interpolation=cv.INTER_CUBIC)
    data = cv.imencode(".png", crop)[1].tobytes()
    sha = hashlib.sha256(data).hexdigest()
    chat = Chat(URL, "local", None, None, {sha: data})
    ctx = dict(
        mission="核对地块内的候选动物。若存在同类多只、遮挡、重叠或不确定的候选，请用 recheck 补拍一帧。多个不同种类且分布清楚时用 accept。不要输出飞行指令。",
        observations={"e1": {"data": dict(image_sha256=sha, proposals=found)}},
    )
    # Couple reasons to tools, and exclude claims contradicted by the candidate list.
    duplicate = len({item["name"] for item in found}) < len(found)

    def option(tool, reasons):
        return obj(
            {
                "tool": {"type": "string", "enum": [tool]},
                "reason": {"type": "string", "enum": reasons},
            }
        )

    if duplicate:
        choices = [option("recheck", ["same_species", "uncertain"])]
    else:
        choices = [option("accept", ["separated"]), option("recheck", ["uncertain"])]
    s = obj({"decision": {"anyOf": choices}})
    ctx["has_repeated_species"] = duplicate
    ctx["allowed_decisions"] = ["recheck"] if duplicate else ["accept", "recheck"]
    start = time.monotonic()
    try:
        choice = chat.decide("executor", ctx, s, timeout)
        validate({"decision": choice}, s)
    except Exception as e:
        choice = dict(tool="recheck", error=str(e))
    return dict(
        choice, duplicate=duplicate, ms=round((time.monotonic() - start) * 1000)
    )
