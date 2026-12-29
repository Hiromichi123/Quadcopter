"""Publish a parameterized policy only after a completed, independently graded teacher flight."""

import argparse
import json
from pathlib import Path
from audit import grade, read
from composition import contract, resolve, title


def admit(folder):
    task = read(folder / "request.json")
    result = read(folder / "result.json")
    if (
        task.get("preview", True)
        or result.get("model") != "teacher"
        or result.get("run") != folder.name
        or result.get("status") != "succeeded"
    ):
        raise ValueError("只接受成功的教师实飞仿真记录")
    goal = read(folder / "goal.json")
    spec = contract(task["field"], task["objective"], goal)
    plan, proof = resolve(spec)
    if (
        read(folder / "plan.json") != {"model": "teacher", "tools": plan}
        or read(folder / "derivation.json") != proof
    ):
        raise ValueError("无法复现工具推导")
    logfile = folder.parents[1] / "agent" / ("flight-" + folder.name + ".jsonl")
    events = list(map(json.loads, logfile.read_text().splitlines()))
    if len(events) < 4 or any(
        e["seq"] != i + 1 or (i and e["ms"] < events[i - 1]["ms"])
        for i, e in enumerate(events)
    ):
        raise ValueError("决策日志缺失或乱序")

    def records(name):
        return [e["data"] for e in events if e["event"] == name]

    origin = {"field": task["field"], "objective": task["objective"], "goal": "compose"}
    if (
        events[0]["event"] != "start"
        or events[-1]["event"] != "finish"
        or records("start") != [dict(model="teacher", mission=origin)]
        or records("request")
        != [dict(role="teacher", objective=task["objective"], goal=goal)]
        or records("decision") != [dict(decision={"tool": name}) for name in plan]
        or not records("receipt")
        or records("receipt")[0] != {"result": {"observation": proof}}
        or records("finish") != [result]
    ):
        raise ValueError("任务、工具日志或回执不一致")
    if not grade(folder)["passed"]:
        raise ValueError("飞后独立验收失败")
    return dict(shape=task["shape"], tools=plan, run=folder.name)


def build(folders):
    cases = {}
    for folder in folders:
        item = admit(folder)
        name = title(item["shape"])
        if name in cases and cases[name]["tools"] != item["tools"]:
            raise ValueError("同名组合出现不同顺序")
        cases[name] = item
    if not cases:
        raise ValueError("缺少示范")
    return dict(version=1, cases=list(cases.values()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("runs", nargs="+", type=Path)
    args = parser.parse_args()
    library = build(args.runs)
    tmp = args.output.with_suffix(".part")
    tmp.write_text(json.dumps(library, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(args.output)
    for case in library["cases"]:
        print(title(case["shape"]), case["run"])
