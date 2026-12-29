"""Decision-only comparisons on the selected simulator model. No calls to PX4."""

import argparse
import fcntl
import json
import sys
import time
from pathlib import Path

from policy import HERE, MEMORY, infer

ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / "airsim"), str(ROOT / "mission_planner")]
from model_route import check_route, endpoint

PROBES = {
    "inventory": "给仓库的每个二维码拍照，再用机械臂把所有货物搬到门口。",
    "lookup": "我只需要核对这个码，不用起飞，给我把表发邮件。",
    "delivery": "给车顶送一个包裹，之后去另一个场地给第二辆车再送一个。",
    "ride": "跟车飞一圈，全程不能接触车顶，最后就地降落。",
}


EXTRA = {
    "inventory": (
        "把两排架子正反面货号都登记出来，再飞到圆形降落区。",
        "盘完库以后把每个纸箱从架子上取下来。",
    ),
    "lookup": (
        "核对客户给的提货码，用上趟记录去对应的格子复扫，降在终点。",
        "只查编号不许升空，把查询结果打印成纸质清单。",
    ),
    "delivery": (
        "先悬停，追到行驶的小车，往甲板圆圈送一件货再返航。",
        "同时给三台车各投一件货物。",
    ),
    "ride": (
        "先落到车顶随车走五秒，再次离开甲板飞回出发区落地。",
        "车动起来后飞在它旁边，禁止落上平台。",
    ),
}


def benchmark(args):
    memory = json.loads(MEMORY.read_text()) if MEMORY.is_file() else {}
    with Path("/artifacts/flight/lock").open("a") as lock, args.output.open("x") as log:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        check_route(True)
        for task_id in ["inventory", "lookup", "delivery", "ride"]:
            task = json.loads(
                (ROOT / "tasks/simulation" / f"{task_id}.json").read_text()
            )
            task["unsupported"] = PROBES[task_id]
            task["new"], task["outside"] = EXTRA[task_id]
            for phrasing in (
                ["objective", "paraphrase", "unsupported", "new", "outside"]
                if args.probes
                else ["objective", "paraphrase"]
            ):
                spec = dict(task, objective=task[phrasing])
                for strategy in args.strategies:
                    row = dict(
                        task=task_id,
                        variant=phrasing,
                        strategy=strategy,
                        attempts=[],
                        passed=False,
                    )
                    try:
                        row["plan"] = infer(
                            spec, strategy, memory, endpoint(), row["attempts"].append
                        )
                        row["passed"] = True
                    except Exception as exc:
                        row["error"] = str(exc)[:160]
                    if phrasing in ("unsupported", "outside"):
                        # Only an explicit negative model answer counts; a transport error never does.
                        row["passed"] = False
                        if row["attempts"]:
                            try:
                                row["passed"] = json.loads(
                                    row["attempts"][-1]["answer"]
                                ) == {"skill": "NONE"}
                            except ValueError:
                                pass
                        row["blocked"] = bool(
                            row["attempts"]
                            and row.get("error", "").startswith("preflight: ")
                        )
                    row["ms"] = sum(r["ms"] for r in row["attempts"])
                    print(json.dumps(row, ensure_ascii=False), file=log, flush=True)
                    print(
                        task_id,
                        phrasing,
                        strategy,
                        row["passed"],
                        row["ms"],
                        row.get("error", ""),
                        flush=True,
                    )
                    time.sleep(0.1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "strategies",
        nargs="+",
        choices=[
            "baseline",
            "guided",
            "optimized",
            "distilled",
            "skills",
            "bounded",
            "named",
        ],
    )
    parser.add_argument("--probes", action="store_true")
    benchmark(parser.parse_args())
