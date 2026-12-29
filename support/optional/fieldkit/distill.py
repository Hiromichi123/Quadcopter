"""Verify teacher demonstrations and export sanitized skill policies and SFT examples."""

import argparse
import json
from pathlib import Path

from audit import TASKS, grade, read
from policy import request, validate, skill_names


def distill(runs):
    memory = {"version": 1, "cases": []}
    records = []
    for folder in runs:
        meta = read(folder / "request.json")
        result = read(folder / "result.json")
        plan = read(folder / "plan.json")
        if (
            result.get("model") != "teacher"
            or plan["model"] != "teacher"
            or not grade(folder)["passed"]
        ):
            raise ValueError("Only independently verified teacher runs can be admitted")
        if result.get("run") != folder.name or meta["goal"] not in (
            "inventory",
            "lookup",
            "delivery",
            "ride",
        ):
            raise ValueError("Run or goal mismatch")
        spec = read(TASKS / (meta["goal"] + ".json"))
        if meta["objective"] != spec["objective"]:
            raise ValueError("Use the demonstration prompt, never the test prompt")
        actions = validate(spec, plan["tools"])
        path = folder.parents[1] / "agent" / ("flight-" + folder.name + ".jsonl")
        events = [json.loads(line) for line in path.read_text().splitlines()]
        performed = [
            e["data"]["decision"]["tool"] for e in events if e["event"] == "decision"
        ]
        if (
            performed != actions
            or events[-1]["event"] != "finish"
            or events[-1]["data"] != result
        ):
            raise ValueError("Unverified tool history")
        example = dict(
            name=spec["name"],
            intent=spec["objective"],
            resources=spec["resources"],
            success=spec["success"],
            tools=actions,
            run=folder.name,
        )
        # A repeated demonstration is valid evidence, not a second routing label.
        if any(prior["name"] == example["name"] for prior in memory["cases"]):
            prior = next(
                row for row in memory["cases"] if row["name"] == example["name"]
            )
            if prior["tools"] != actions:
                raise ValueError("Conflicting successful policies for one skill")
            continue
        memory["cases"].append(example)
        # Exclude IDs, timestamps, map truth, images, poses and the hidden evaluation phrasing.
        messages = request(spec, "optimized", {}, "")["messages"]
        messages.append(
            dict(
                role="assistant",
                content=json.dumps(dict(tools=actions), separators=(",", ":")),
            )
        )
        records.append(dict(messages=messages))
    skill_names(memory)
    return memory, records


def routing_examples(memory):
    for case in memory["cases"]:
        task = {"objective": case["intent"]}
        messages = request(task, "named", memory)["messages"]
        messages.append(
            {
                "role": "assistant",
                "content": json.dumps({"skill": case["name"]}, ensure_ascii=False),
            }
        )
        yield {"messages": messages}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("folders", nargs="+", type=Path)
    args = parser.parse_args()
    mem, training = distill(args.folders)
    args.output.mkdir(exist_ok=True, parents=True)
    (args.output / "experience.json").write_text(
        json.dumps(mem, indent=2, ensure_ascii=False) + "\n"
    )
    (args.output / "training.jsonl").write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in training)
    )

    (args.output / "router.jsonl").write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in routing_examples(mem))
    )
