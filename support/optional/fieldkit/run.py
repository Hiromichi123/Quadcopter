"""Simulation-only task execution. High-level plans are checked before PX4 is started."""

import argparse
import contextlib
import fcntl
import math
import os
import shutil
import sys
import time
import traceback
from pathlib import Path
from xml.etree import ElementTree as ET

from session import ROOT, simulator  # isort: split

# Session registers the simulation-only bridge, MAVLink and mission packages.
import cv2 as cv
import rack_tools as warehouse
from mission_planner.contract import encode, read
from mission_planner.history import Journal
from model_route import check_route
from vehicle import Iris, Pilot

TASKS = ROOT / "tasks/simulation"
ART = Path("/artifacts/flight")
KIT = Path("/artifacts/fieldkit")


def save(p, data):
    t = p.with_suffix(".part")
    t.write_text(encode(data))
    t.replace(p)


class Context:
    def __init__(self, out, task, field, journal, trace):
        self.task, self.field, self.out = task, field, out
        self.goods = {}
        self.known = {}
        self.request = None
        self.label = self.indicator = ""
        self.led_until = 0
        self.route = []
        self.trace = trace
        self.journal = journal
        self.t0 = None
        self.deck = None
        self.mute_until = 0
        self.extra = {}
        self.last = -1
        self.tool = ""
        self.v = None
        self.supervisor = None
        index = task.get("index", "inventory")
        if not index.isidentifier():
            raise ValueError("invalid index name")
        self.index = KIT / (index + ".json")

    def event(self, kind, **values):
        event = dict(kind=kind, **values)
        if self.v:
            event["sim"] = round(self.v.timestamp * 1e-9, 3)
        print(encode(event), flush=True)
        self.journal("receipt", result={"observation": event})

    def record(self, row):
        t = row["t"]
        row.update(
            slot=self.label, beam=self.indicator, led=t < self.led_until, tool=self.tool
        )
        if self.supervisor:
            row["runtime"] = self.supervisor.stats.copy()
        if self.tool == "follow":
            from circuit import tracking_pose

            self.deck = tracking_pose(self, t, row["phase"])
            row["deck_valid"] = bool(self.deck)
            if self.deck:
                row["deck"] = self.deck
        elif self.deck or row["phase"] in ("start_platform", "await_lap"):
            from circuit import broadcast

            self.deck = broadcast(self.v)
            row["deck"] = self.deck
        self.trace.write(encode(row) + "\n")
        if t - self.last >= 0.16:
            self.last = t
            self.display(row)

    def display(self, row):
        x, y, h = row["xyz"]
        save(
            ART / "current.json",
            dict(
                run=self.out.name,
                source="gazebo",
                phase=row["phase"],
                step=self.tool,
                cell=self.label,
                x=x,
                y=y,
                h=h,
                yaw=row["rpy"][2],
                roll=row["rpy"][0],
                pitch=row["rpy"][1],
                speed=math.hypot(*row["vel"][:2]),
                vz=row["vel"][2],
                field=self.field["year"],
                t=row["t"],
                inventory={**self.known, **self.goods},
                expected=len(self.task.get("binding", {}).get("slots", [])) or 24,
                verified=self.goods,
                request=self.request,
                led=row["led"],
                pointer=row["beam"],
                platform=self.deck,
                runtime=self.supervisor.stats if self.supervisor else {},
                route=[i["point"][:2] for i in self.route],
            ),
        )

    def execute(self, key):
        self.tool = key
        self.journal("decision", decision={"tool": key})
        if key == "read_ticket":
            if not self.index.exists():
                raise ValueError("请先完成遍历盘点并生成货位表")
            img = Path(self.task["request_card"])
            if img.name != str(img) or img.suffix != ".png":
                raise ValueError("invalid request image")
            card = (
                KIT / img
                if (KIT / img).is_file()
                else Path(__file__).with_name(img.name)
            )
            shutil.copyfile(card, self.out / "ticket.png")
            self.request = warehouse.decode(cv.imread(str(self.out / "ticket.png")))
            if not self.request:
                raise ValueError("request image not readable")
            self.event("ticket", item=self.request)
        elif key == "lookup":
            index = read(self.index)
            if len(index) != 24 or len(set(index.values())) != 24:
                raise ValueError("incomplete inventory")
            self.known = index
            self.label = index[str(self.request)]
            self.slot = self.label
            self.event("located", slot=self.label)
        elif key in ("plan_all", "plan_one", "plan_slots"):
            self.route = warehouse.route(
                self.field,
                self.label
                if key == "plan_one"
                else self.task.get("binding", {}).get("slots") or None,
            )
            save(self.out / "route.json", self.route)
            self.event(
                "route",
                waypoints=len(self.route),
                slots=[i["slot"] for i in self.route if i["slot"]],
            )
        elif key == "launch":
            if self.t0 is None:
                self.v.read()
                self.t0 = self.v.timestamp * 1e-9
            self.fly.deadline = self.t0 + self.task["deadline"]
            self.v.takeoff()
            self.fly.goto(
                [*self.field["home"], self.field["cruise"], self.field.get("yaw", 0)],
                "takeoff",
            )
            self.event("airborne", position=self.v.xyz)
        elif key == "scan":
            warehouse.traverse(self)
        elif key == "hold_finish" or (
            key == "hover" and "racks" in self.task["resources"]
        ):
            at_start = key == "hover"
            point = self.field["home" if at_start else "finish"]
            seconds = self.task["binding"]["start_s" if at_start else "finish_s"]
            self.fly.goto(
                [*point, self.field["cruise"], 0],
                key,
                0.065,
                seconds + 0.25,
                seconds + 8,
            )
            self.event("held", place="start" if at_start else "finish", seconds=seconds)
        elif key == "return":
            self.fly.goto(
                [*self.field["finish"], self.field["cruise"], 0], "return", 0.065, 0.3
            )
        elif key == "land":
            self.fly.land()
            self.event("landed", position=self.v.xyz)
        else:
            from circuit import perform

            perform(self, key)

    def finish(self):
        self.v.read()
        elapsed = self.v.timestamp * 1e-9 - self.t0
        miss = math.dist(self.v.xyz[:2], self.field["finish"])
        if (
            not self.v.landed
            or miss > self.field["return_radius"]
            or elapsed > self.task["deadline"]
        ):
            raise RuntimeError("landing or time")
        if (
            self.task["goal"] == "inspection"
            and list(self.goods.values()) != self.task["binding"]["slots"]
        ):
            raise ValueError("未逐一核对指定货位")
        if self.task["goal"] == "inventory":
            if len(self.goods) != 24:
                raise ValueError("missing goods")
        if self.task["goal"] == "lookup" and self.goods != {
            str(self.request): self.slot
        }:
            raise ValueError("unconfirmed request")
        return dict(
            duration_s=round(elapsed, 3),
            landing_m=round(miss, 4),
            goods=self.goods,
            **self.extra,
        )


def execute(ctx, plan, directory):
    with contextlib.closing(Iris(directory, start_xy=ctx.field["home"])) as v:
        ctx.v = v
        ctx.fly = Pilot(v, ctx.field, ctx.record)
        try:
            for key in plan:
                if key in ("launch", "start_platform"):
                    if ctx.t0 is None:
                        v.read()
                        ctx.display(
                            dict(
                                t=v.timestamp * 1e-9,
                                phase="ready",
                                xyz=v.xyz,
                                rpy=[0, 0, 0],
                                vel=v.vel,
                                beam="",
                                led=False,
                            )
                        )
                        time.sleep(4)
                ctx.execute(key)
            result = ctx.finish()
            ctx.display(
                dict(
                    t=v.timestamp * 1e-9,
                    phase="done",
                    xyz=v.xyz,
                    rpy=[v.roll, v.pitch, v.yaw],
                    vel=v.vel,
                    beam="",
                    led=False,
                )
            )
            return result
        finally:
            if v.armed:
                recovering = sys.exc_info()[0] is not None
                ctx.fly.deadline = math.inf
                ctx.label = ctx.indicator = ""
                try:
                    ctx.fly.land()
                except Exception as e:
                    ctx.event("cleanup", message=str(e))
                    if not recovering:
                        raise


def run(args):
    from policy import select

    if args.trace_deck and (args.task != "ride" or os.getenv("QUAD_GAZEBO_DIR")):
        raise ValueError("平台接触诊断仅适用于独立搭乘仿真")
    if args.scenario and (
        os.getenv("QUAD_GAZEBO_DIR") or args.preview or args.recipe or args.teach
    ):
        raise ValueError("故障注入只允许独立命令行仿真")
    composed = args.task in ("warehouse", "circuit")
    if composed:
        if args.teach or args.holdout or args.card or args.index or args.speed:
            raise ValueError("组合任务只接受语义目标，不接受外部动作或参数覆盖")
        if args.recipe:
            if args.intent or args.reuse or os.getenv("QUAD_GAZEBO_DIR"):
                raise ValueError("教师目标只在隔离场景演示")
            recipe = read(args.recipe)
            if set(recipe) != {"objective", "goal"}:
                raise ValueError("教师目标只允许 objective 和 goal")
            args.intent = recipe["objective"]
        if not args.intent or not args.intent.strip() or len(args.intent) > 240:
            raise ValueError("需要 1 至 240 字的目标")
        task = dict(field=args.task, objective=args.intent.strip(), goal="compose")
    else:
        if args.recipe or args.reuse or args.preview:
            raise ValueError("请先选择组合场地")
        task = read(TASKS / (args.task + ".json"))
    field = read(TASKS / (task["field"] + ".json"))
    seed = getattr(args, "draw_seed", None)
    if seed is not None and (
        args.task not in ("inventory", "lookup")
        or args.swap
        or os.getenv("QUAD_GAZEBO_DIR")
        or os.getenv("QUAD_TEST_DRAW")
        or not 0 <= seed < 2**32
    ):
        raise ValueError("随机码面只用于独立盘点或复查仿真，不能与 --swap 混用")
    if args.swap and not composed:
        if field["year"] != 2024 or os.getenv("QUAD_GAZEBO_DIR"):
            raise ValueError("isolated racks only")
        os.environ["QUAD_TEST_DRAW"] = "swap"
        task["index"] = "alternate"
    if args.speed:
        task["speed"] = args.speed
    if args.trace_deck:
        task["deck_trace"] = args.trace_deck
    if args.card:
        task["request_card"] = args.card
    if args.holdout:
        task["objective"] = task["paraphrase"]
    if args.intent and not composed:
        if (
            args.teach
            or args.holdout
            or args.policy not in ("skills", "bounded", "named")
            or not args.intent.strip()
            or len(args.intent) > 240
        ):
            raise ValueError("场地语义输入只允许使用已验收技能")
        task["objective"] = args.intent.strip()
    if args.index:
        task["index"] = args.index
    KIT.mkdir(exist_ok=True, parents=True)
    ART.mkdir(exist_ok=True, parents=True)
    (ART.parent / "agent").mkdir(exist_ok=True)
    run = os.getenv("QUAD_GAZEBO_RUN") or str(time.time_ns())
    out = ART / run
    out.mkdir()
    print("RUN", run, flush=True)
    save(out / "request.json", task)
    model = (
        "teacher"
        if (args.teach or args.recipe)
        else os.getenv("QUAD_SIM_MODEL", "local")
    )
    with (
        (ART / "lock").open("a") as lock,
        (out / "states.jsonl").open("w", buffering=1) as trace,
        (ART.parent / "agent" / ("flight-" + run + ".jsonl")).open("x") as log,
    ):
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        journal = Journal(log)
        ctx = Context(out, task, field, journal, trace)
        if seed is not None:
            ctx.index = ctx.index.with_name(f"{ctx.index.stem}_draw_{seed}.json")
        journal("start", mission=task, model=model)
        begin = time.monotonic()
        try:
            if model != "teacher":
                check_route(True)
            if composed:
                from composition import LIBRARY, contract, resolve

                library = read(LIBRARY) if args.reuse else None
                cached = os.getenv("QUAD_GAZEBO_PREVIEW")
                if cached:
                    if (
                        len(cached) != 19
                        or not cached.isdecimal()
                        or not os.getenv("QUAD_GAZEBO_DIR")
                        or args.preview
                        or args.recipe
                    ):
                        raise ValueError("无效的预览上下文")
                    previous = ART / cached
                    preview_result = read(previous / "result.json")
                    preview_request = read(previous / "request.json")
                    if (
                        preview_result.get("status") != "planned"
                        or preview_result.get("model") != model
                        or preview_request["field"] != args.task
                        or preview_request["objective"] != task["objective"]
                    ):
                        raise ValueError("预览已变化，无法执行")
                    goal = read(previous / "goal.json")
                    journal("request", role="preview", run=cached, goal=goal)
                elif args.recipe:
                    goal = recipe["goal"]
                    journal(
                        "request",
                        role="teacher",
                        objective=task["objective"],
                        goal=goal,
                    )
                else:
                    from semantics import extract

                    goal = extract(args.task, task["objective"], out, journal, library)
                save(out / "goal.json", goal)
                task = contract(args.task, task["objective"], goal)
                task["preview"] = args.preview
                if args.swap:
                    if field["year"] != 2024 or os.getenv("QUAD_GAZEBO_DIR"):
                        raise ValueError("isolated racks only")
                    os.environ["QUAD_TEST_DRAW"] = "swap"
                    task["index"] = "alternate"
                save(out / "request.json", task)
                plan, derivation = resolve(task, library)
                if cached:
                    if (
                        derivation != read(previous / "derivation.json")
                        or plan != read(previous / "plan.json")["tools"]
                    ):
                        raise ValueError("操作与预览不符，请重新规划")
                    derivation["preview_run"] = cached
                save(out / "derivation.json", derivation)
                journal("receipt", result={"observation": derivation})
                ctx = Context(out, task, field, journal, trace)
                print(
                    "PLAN",
                    encode(
                        dict(
                            source=derivation["method"],
                            tools=plan,
                            params=task["binding"],
                        )
                    ),
                    flush=True,
                )
            else:
                plan = select(task, args, out, journal)
            save(out / "plan.json", dict(model=model, tools=plan))
            if args.preview:
                report = dict(
                    status="planned",
                    code="PREVIEW",
                    model=model,
                    run=run,
                    results=dict(tools=plan),
                    elapsed_ms=round((time.monotonic() - begin) * 1000),
                )
                save(out / "result.json", report)
                journal("finish", **report)
                print(encode(report))
                return 0
            from supervisor import Supervisor

            if args.scenario:
                if args.scenario == "deck-loss":
                    valid = task["goal"] == "escort"
                else:
                    valid = task["goal"] == "inspection" and (
                        args.scenario != "mixed" or len(task["binding"]["slots"]) >= 4
                    )
                if not valid:
                    raise ValueError("故障场景与任务不匹配")
            ctx.supervisor = Supervisor(ctx, model, args.scenario)
            if os.getenv("QUAD_GAZEBO_DIR"):
                directory = Path(os.environ["QUAD_GAZEBO_DIR"])
                world = ET.parse(directory / "scene.world").find("world")
                if (
                    world is None
                    or world.get("name") != f"nuedc_{field['year']}"
                    or world.find("model[@name='iris']") is None
                ):
                    raise ValueError("任务需要对应的 PX4 SITL 仿真世界")
                shutil.copyfile(directory / "scene.world", out / "scene.world")
                result = execute(ctx, plan, directory)
            else:
                with simulator(field["year"], out, seed, args.trace_deck) as directory:
                    result = execute(ctx, plan, directory)
            # No scene truth or grade is available to the active pilot.
            from audit import grade

            report = dict(
                status="succeeded", code="COMPLETED", results=result, model=model
            )
            trace.flush()
            report["runtime"] = ctx.supervisor.stats
            verdict = grade(out, report)
            save(out / "audit.json", verdict)
            if not verdict["passed"]:
                failed = [
                    key for key, ok in verdict.get("checks", {}).items() if not ok
                ]
                report.update(status="failed", code="AUDIT_FAILED")
                result["message"] = "独立验收未通过 " + ", ".join(failed)
            elif task["goal"] == "inventory":
                save(ctx.index, ctx.goods)
        except Exception as exc:
            traceback.print_exc()
            report = dict(
                status="failed",
                code=type(exc).__name__,
                results=dict(message=str(exc)[:500], goods=ctx.goods),
            )
        if ctx.supervisor:
            report["runtime"] = ctx.supervisor.stats
            if report["status"] == "failed" and not (out / "audit.json").exists():
                from audit import grade

                try:
                    save(out / "audit.json", grade(out, report))
                except (KeyError, ValueError, OSError, TypeError) as audit_error:
                    report["audit_error"] = str(audit_error)[:180]
        report.update(
            elapsed_ms=round((time.monotonic() - begin) * 1000), run=run, model=model
        )
        save(out / "result.json", report)
        journal("finish", **report)
        print(encode(report))
        return int(report["status"] != "succeeded")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "task",
        choices=["inventory", "lookup", "delivery", "ride", "warehouse", "circuit"],
    )
    parser.add_argument("--teach", nargs="+")
    parser.add_argument(
        "--recipe", type=Path, help="教师给定的目标与参数，不能包含动作"
    )
    parser.add_argument("--reuse", action="store_true", help="只允许命中已验收的组合")
    parser.add_argument("--preview", action="store_true", help="生成计划，不启动模拟器")
    parser.add_argument("--speed", type=float)
    parser.add_argument(
        "--trace-deck",
        nargs="?",
        const="stock",
        choices=("stock", "pad"),
        help="记录平台接触与连续 ULog。stock 保持原场地，pad 只更改台面接触刚度和阻尼",
    )
    parser.add_argument(
        "--scenario", choices=["mixed", "blackout", "deck-loss", "misleading"]
    )
    parser.add_argument(
        "--draw-seed",
        type=int,
        help="独立 2024 仿真随机重排 24 张码，盘点与复查使用相同种子",
    )
    parser.add_argument("--swap", action="store_true")
    parser.add_argument("--holdout", action="store_true")
    parser.add_argument("--intent")
    parser.add_argument("--card")
    parser.add_argument("--index")
    parser.add_argument(
        "--policy",
        choices=[
            "baseline",
            "guided",
            "optimized",
            "distilled",
            "skills",
            "bounded",
            "named",
        ],
        default="named",
    )
    sys.exit(run(parser.parse_args()))
