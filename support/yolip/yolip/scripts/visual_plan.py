"""Compile a constrained Chinese instruction to a reviewable task document."""

import argparse
import json
import math
import re

from .vlm import complete

COLORS = {"黄色": "yellow", "红色": "red", "绿色": "green", "蓝色": "blue"}
SHAPES = {"圆形": "circle", "圆": "circle", "矩形": "rectangle", "方形": "rectangle", "物体": ""}
SELECTORS = {"最右侧": "rightmost", "最右边": "rightmost", "最左侧": "leftmost",
             "最左边": "leftmost", "最大": "largest", "最居中": "nearest_center", "": "unique"}
OPS = ("find_and_hold", "inspect", "align", "land_on", "bypass", "if_seen")
PATTERNS = (
    ("find_and_hold", r"(?:找到|寻找)(.+?)(?:并|后)(?:在其上方)?悬停"),
    ("inspect", r"(?:统计|分析|查看)(.+?)(?:的)?(?:数量和分布|数量|分布)?"),
    ("align", r"(?:对准|跟踪|追踪)(.+)"),
    ("land_on", r"在(.+?)(?:的)?(?:上方|上面)(?:进行)?(?:降落|着陆)"),
    ("land_on", r"(?:分割出|识别出)(.+?)并以此为目标在上方(?:进行)?降落"),
    ("land_on", r"(?:降落到|着陆到)(.+)"),
    ("bypass", r"从(.+?)的?(右|左)(?:边|侧)绕行"),
    ("if_seen", r"(?:如果)?看到(.+?)(?:就|则)(降落|悬停)"),
)


def extract(text):
    text = re.sub(r"[\s，,。]", "", text).removeprefix("请")
    for op, pattern in PATTERNS:
        matched = re.fullmatch(pattern, text)
        if not matched:
            continue
        item = matched[1].removeprefix("画面里").removeprefix("画面中")
        selector = next(key for key in SELECTORS if item.startswith(key))
        item = item[len(selector):].removeprefix("的")
        color = next((key for key in COLORS if item.startswith(key)), "")
        item = item[len(color):].removeprefix("的")
        intent = {"operation": op, "select": SELECTORS[selector]}
        if color:
            intent["color"] = COLORS[color]
        if item in SHAPES:
            if SHAPES[item]:
                intent["shape"] = SHAPES[item]
        elif re.fullmatch("「[^「」]+」", item):
            intent["label"] = item[1:-1]
        else:
            raise ValueError("目标请用颜色和形状，或用「」标明语义标签")
        if op == "bypass":
            intent["side"] = "right" if matched[2] == "右" else "left"
        if op == "if_seen":
            intent["then"] = "land" if matched[2] == "降落" else "hold"
        return intent
    raise ValueError("指令未匹配，支持找到目标并悬停、统计、对准、从左或右绕行、看到后悬停或降落、在目标上方降落")


def extract_qwen(text, url, model):
    prompt = (
        '将下列中文任务提取为一个 JSON 对象。只输出 JSON。仅允许一个动作。'
        'operation 必填，取 inspect(统计分布)、find_and_hold(找到并悬停)、align、land_on、bypass、if_seen。'
        '目标字段至少一个，color 可选 yellow/red/green/blue，shape 可选 circle/rectangle，'
        'label 可选中文物体名称。select 可选 unique/rightmost/leftmost/largest/nearest_center。'
        '仅 bypass 必填 side 为 right 或 left，仅 if_seen 必填 then 为 hold 或 land。'
        '禁止输出速度和航点。无法表示、含否定或多个动作时返回 {}。用户指令 ' +
        json.dumps(text, ensure_ascii=False))
    return complete(url, model, prompt)


def compile_task(intent, clearance=None):
    op = intent.get("operation")
    if op not in OPS:
        raise ValueError("unknown or missing operation")
    allowed = {"operation", "select", "label", "color", "shape"}
    if op == "bypass":
        allowed.add("side")
    if op == "if_seen":
        allowed.add("then")
    if set(intent) - allowed:
        raise ValueError("unexpected intent fields")
    target = {key: intent[key] for key in ("label", "color", "shape", "select") if key in intent}
    if not set(target) & {"label", "color", "shape"}:
        raise ValueError("empty visual target")
    for key, choices in (("color", COLORS.values()), ("shape", ("circle", "rectangle")),
                         ("select", SELECTORS.values())):
        if key in target and target[key] not in choices:
            raise ValueError("invalid " + key)
    if "label" in target and (not isinstance(target["label"], str) or not target["label"].strip()):
        raise ValueError("invalid label")
    step = {"action": "vision", "operation": op, "target": target, "timeout_sec": 20}
    if op == "bypass":
        if intent.get("side") not in ("left", "right"):
            raise ValueError("bypass needs a side")
        if clearance is None or not math.isfinite(clearance) or clearance <= 0:
            raise ValueError("bypass needs an explicit --clearance in meters")
        step.update(side=intent["side"], clearance_m=clearance)
    if op == "if_seen":
        if intent.get("then") == "hold":
            command = dict(action="track_velocity", vx=0, vy=0, vz=0, yaw_rate=0, duration_sec=1)
        elif intent.get("then") == "land":
            command = dict(action="land", timeout_sec=30)
        else:
            raise ValueError("unknown branch action")
        step["then"] = [command]
    return {"version": 1, "task_id": "visual_instruction", "platform": "aircraft", "steps": [step]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("instruction")
    parser.add_argument("--clearance", type=float)
    parser.add_argument("--vlm-url", help="Full chat completions endpoint for optional intent extraction")
    parser.add_argument("--model", help="Model name exposed by the endpoint")
    args = parser.parse_args()
    try:
        if args.vlm_url or args.model:
            intent = extract_qwen(args.instruction, args.vlm_url, args.model)
        else:
            intent = extract(args.instruction)
        task = compile_task(intent, args.clearance)
    except (ValueError, OSError, KeyError, IndexError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps(task, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
