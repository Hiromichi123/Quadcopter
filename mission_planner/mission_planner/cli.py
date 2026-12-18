"""Command line entry point for source-tree runs and ros2 run."""
import argparse
from datetime import datetime
from pathlib import Path
import json
import sys

from .contract import MISSION, load_mission, read
from .history import Journal, export, history, memory_for, replay, score
from .models import Chat, Script
from .planner import Planner
from .tools import Fixture, MissionBench, Runner


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("schema")
    check = sub.add_parser("validate")
    check.add_argument("mission", type=Path)
    check.add_argument("--cpp", action="store_true", help="also check all v1 plans via mission_runner")
    run = sub.add_parser("run")
    run.add_argument("mission", type=Path)
    backend = run.add_mutually_exclusive_group(required=True)
    backend.add_argument("--fixture", type=Path)
    backend.add_argument("--ros", action="store_true")
    backend.add_argument("--missionbench-port", type=int)
    run.add_argument("--allow-sequence", action="store_true")
    run.add_argument("--params", type=Path, help="trusted ROS parameter file for mission_runner")
    run.add_argument("--script", type=Path, help="offline decisions, only permitted with fixtures")
    run.add_argument("--endpoint", default="http://127.0.0.1:8080/v1/chat/completions")
    run.add_argument("--model", default="local")
    run.add_argument("--planner-endpoint")
    run.add_argument("--planner-model")
    run.add_argument("--memory", type=Path)
    run.add_argument("--trace", type=Path)
    for name in ("replay", "summary", "export"):
        cmd = sub.add_parser(name)
        cmd.add_argument("trace", type=Path)
        if name == "export":
            cmd.add_argument("directory", type=Path)
        else:
            cmd.add_argument("--truth", type=Path)
    return parser.parse_args()


def run(args, mission):
    images = {}
    if args.script and not args.fixture:
        raise ValueError("--script is restricted to fixture runs")
    if args.fixture:
        backend = Fixture(mission, args.fixture)
    elif args.ros:
        backend = Runner(mission, args.allow_sequence, args.params)
    else:
        backend = MissionBench(mission, args.missionbench_port, images)
    memory = memory_for(args.memory, mission)
    model = Script(args.script) if args.script else Chat(
        args.endpoint, args.model, args.planner_endpoint, args.planner_model, images)
    path = args.trace or Path.home()/".ros"/"planner_history"/datetime.now().strftime("%Y%m%d-%H%M%S-%f.jsonl")
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open("x", encoding="utf8") as stream:
        print(f"Trace: {path}", file=sys.stderr)
        return Planner(mission, backend, model, Journal(stream), memory).run()


def main():
    args = arguments()
    try:
        if args.command == "schema":
            print(json.dumps(MISSION, ensure_ascii=False, indent=2))
            return 0
        if args.command in ("run", "validate"):
            mission = load_mission(args.mission)
            if args.command == "validate":
                if args.cpp:
                    Runner(mission, validate_only=True)
                print(f"OK {mission.spec['id']} ({len(mission.skills)} skills, {len(mission.outputs)} outputs)")
                return 0
            result = run(args, mission)
        else:
            events = history(args.trace)
            if args.command == "export":
                export(events, args.directory)
                return 0
            result = replay(events) if args.command == "replay" else events[-1]["data"]
            if args.truth:
                result["score"] = score(result, read(args.truth))
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if result["status"] != "succeeded":
            return 1
        if "score" in result and result["score"]["correct"] != result["score"]["total"]:
            return 1
        return 0
    except Exception as exc:
        print(f"mission_planner: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2
