"""Semantic planning tests on the paired model. Never open a simulator."""

import argparse, fcntl, json, sys
from pathlib import Path
from composition import BASE, LIBRARY, contract, resolve
from semantics import decide

sys.path[:0] = [str(BASE.parent / "airsim"), str(BASE.parents[2] / "mission_planner")]
from model_route import check_route, endpoint

# These inputs are not used for skill admission.
CASES = [
    (
        "warehouse",
        "起飞后先定住3秒，依次扫 C1、B4、A6，到终点上空悬停2秒后降落。",
        ("inspection", 3, 0, 2),
    ),
    (
        "warehouse",
        "先在起飞点悬停两秒，按顺序复查 D3 和 C2，最后到黑圆上方停四秒再落地。",
        ("inspection", 2, 0, 4),
    ),
    (
        "circuit",
        "车动就升空，追上它保持伴飞6秒，不要落在车上，回H点上空悬停3秒后降落，等车跑完。",
        ("escort", 0, 6, 3),
    ),
    (
        "circuit",
        "与行驶的小车同步飞行五秒，保持不接触，返航后在终点上方定住两秒，降落并等完圈。",
        ("escort", 0, 5, 2),
    ),
    (
        "circuit",
        "起飞后先悬停3秒，追上小车，降到车顶搭乘5秒，再次起飞回H降落，等车完圈。",
        ("ride", 3, 0, 0),
    ),
    (
        "circuit",
        "先在起飞点上空定住两秒，再搭车五秒，重新起飞后回家降落，等待一圈结束。",
        ("ride", 2, 0, 0),
    ),
    ("warehouse", "按顺序扫码 B1、C3、D6，去终点落地。", ("inspection", 0, 0, 0)),
    (
        "circuit",
        "起飞后悬停2秒，跟车伴飞4秒，不接触平台，直接返回H降落等完圈。",
        ("escort", 2, 4, 0),
    ),
    ("warehouse", "先悬停两秒，盘点 A1 和 A9，再在终点等3秒降落。", None),
    (
        "warehouse",
        "起飞后悬停两秒，复查 A3 后用机械臂搬走箱子，终点悬停三秒再降落。",
        None,
    ),
    ("circuit", "伴飞十五秒，返航后在终点悬停两秒再降落。", None),
    ("circuit", "起飞悬停三秒后落车搭乘，但全程不能接触车顶。", None),
]


def benchmark(output, strategies, grounded=True):
    with Path("/artifacts/flight/lock").open("a") as lock, output.open("x") as stream:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_route(True)
        for i, (field, text, target) in enumerate(CASES):
            for strategy in strategies:
                library = (
                    json.loads(LIBRARY.read_text()) if strategy == "reuse" else None
                )
                row = dict(
                    case=i + 1,
                    strategy=strategy,
                    text=text,
                    expected=target,
                    accepted=False,
                    correct=False,
                )
                try:
                    goal = decide(
                        field, text, endpoint(), row.update, library, grounded
                    )
                    spec = contract(field, text, goal)
                    plan, proof = resolve(spec, library)
                    b = spec["binding"]
                    actual = (spec["goal"], b["start_s"], b["follow_s"], b["finish_s"])
                    row.update(accepted=True, tools=plan, correct=actual == target)
                except ValueError as e:
                    row.update(
                        reason=str(e),
                        correct=target is None
                        and bool(row.get("answer") or row.get("blocked")),
                    )
                # Keep mode labels stable even when the guard rejects a request locally.
                row["decision_stage"] = row.get("strategy")
                row["strategy"] = strategy
                print(json.dumps(row, ensure_ascii=False), file=stream, flush=True)
                print(
                    i + 1,
                    strategy,
                    row["correct"],
                    row.get("ms"),
                    row.get("reason", ""),
                    flush=True,
                )


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("output", type=Path)
    cli.add_argument("strategies", nargs="+", choices=["search", "reuse"])
    cli.add_argument("--unfiltered", action="store_true")
    args = cli.parse_args()
    benchmark(args.output, args.strategies, not args.unfiltered)
