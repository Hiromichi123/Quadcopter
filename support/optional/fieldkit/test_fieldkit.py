"""Pure planning and recording tests: no simulator or model process is launched."""

import json
import math
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

import cv2
import policy
import pytest
from audit import longest_span, relaunch_observations
from distill import distill
from rack_tools import beam, decode, layout, route

DIR = Path(__file__).parent
TASKS = DIR.parents[2] / "tasks/simulation"
MEM = json.loads((DIR / "experience.json").read_text())


@pytest.mark.parametrize(
    "before, after, expected",
    [(0.14, 0.14, "moving"), (0, 0, "stopped"), (0.22, 0, "unknown")],
)
def test_relaunch_observations_do_not_guess_across_arming_gap(before, after, expected):
    def row(phase, elapsed, speed, armed):
        return {
            "phase": phase,
            "armed": armed,
            "deck": {
                "elapsed": elapsed,
                "vx": speed,
                "vy": 0,
                "d": 6 if speed else 7.7124,
            },
        }

    report = relaunch_observations(
        [
            row("wait_straight", 35, before, False),
            row("relaunch", 38, after, True),
            row("await_lap", 55, 0, False),
        ]
    )
    assert report["relaunch_context"] == expected
    assert report["first_relaunch_armed_observed_s"] == 38
    assert report["first_stop_observed_s"] == (
        35 if not before else 38 if not after else 55
    )


def spec(name):
    return json.loads((TASKS / (name + ".json")).read_text())


@pytest.mark.parametrize(
    "i,name", list(enumerate(("inventory", "lookup", "delivery", "ride")))
)
def test_contract(i, name):
    task = spec(name)
    case = MEM["cases"][i]
    assert policy.expand(task, MEM, "S" + str(i + 1)) == case["tools"]
    assert set(policy.selected_tools(task)) == set(case["tools"])
    for key in ("launch", "land", case["tools"][0]):
        broken = [v for v in case["tools"] if v != key]
        with pytest.raises(ValueError):
            policy.validate(task, broken)
    ctx = json.loads(policy.request(task, "skills", MEM)["messages"][1]["content"])
    assert set(ctx) == {"library", "objective"} and len(ctx["library"]) == 4
    assert not any(r["run"] in str(ctx) for r in MEM["cases"])
    assert policy.examples(task, MEM) == [
        {"intent": case["intent"], "tools": case["tools"]}
    ]


def test_refusals():
    for key in ("S1", "S2", "S4", "NONE"):
        with pytest.raises(ValueError):
            policy.expand(spec("delivery"), MEM, key)
    for plan in (
        [],
        ["launch", "launch"],
        ["start_platform", "launch", "setpoint"],
        ["plan_all", "launch", "scan", "land", "launch"],
    ):
        with pytest.raises(ValueError):
            policy.validate(spec("inventory"), plan)
    broken = deepcopy(MEM)
    broken["cases"][1]["tools"].remove("launch")
    with pytest.raises(ValueError):
        policy.skill_options(broken)


def test_cannot_learn_from_self(tmp_path):
    for file, obj in [("request", {}), ("result", {"model": "8b"}), ("plan", {})]:
        (tmp_path / (file + ".json")).write_text(json.dumps(obj))
    with pytest.raises(ValueError):
        distill([tmp_path])


def test_no_teaching_from_failed_flight(tmp_path):
    for file, obj in [
        ("request", spec("inventory")),
        (
            "result",
            {"model": "teacher", "status": "failed", "code": "NO_FRAME", "results": {}},
        ),
        ("plan", {"model": "teacher"}),
    ]:
        (tmp_path / (file + ".json")).write_text(json.dumps(obj))
    (tmp_path / "states.jsonl").touch()
    with pytest.raises(ValueError):
        distill([tmp_path])


def test_aisles():
    field = spec("warehouse")
    poses = layout(field)
    for only in [None, *poses]:
        plan = route(field, only)
        labels = [step["slot"] for step in plan if step["slot"]]
        assert sorted(labels) == ([only] if only else sorted(poses))
        assert plan[-1]["point"][:2] == field["finish"]
        p = field["home"]
        for step in plan:
            dest = step["point"]
            for x, y0, y1 in field["racks"]:
                if (dest[0] - x) * (p[0] - x) < 0:
                    assert p[1] == dest[1] and not y0 - 0.31 < p[1] < y1 + 0.31
            p = dest


def test_optics():
    assert decode(cv2.imread(str(DIR / "ticket.png"))) == 18
    assert decode(cv2.imread(str(DIR / "other.png"))) == 12
    field = spec("warehouse")
    for name, entry in layout(field).items():
        x, y, z, yaw = entry["scan"]
        pose = SimpleNamespace(xyz=(x, y, z), yaw=yaw, pitch=0.0, ground=0.0)
        assert beam(field, name, pose)
        pose.yaw += math.pi
        assert not beam(field, name, pose)
        pose.yaw = yaw
        pose.pitch = 0.2
        assert not beam(field, name, pose)


def test_freshness():
    rows = [{"t": n / 20, "ok": n != 50} for n in range(111)]
    assert longest_span(rows, lambda r: r["ok"]) < 5
    assert longest_span(rows[:35] + rows[36:37] + rows[40:], lambda r: True) < 5
    assert longest_span(rows, lambda r: True) >= 5


@pytest.mark.parametrize(
    ("task", "objective"),
    [
        ("ride", "想跟车飞，不能接触车顶"),
        ("delivery", "给两辆车各送一个包裹"),
        ("inventory", "扫完再用机械臂取下箱子"),
        ("lookup", "不要起飞，只查一下编号"),
    ],
)
def test_scope_limits(task, objective):
    spec_data = spec(task)
    tools = policy.examples(spec_data, MEM)[0]["tools"]
    with pytest.raises(ValueError):
        policy.scope_check(objective, tools)
    policy.scope_check(spec_data["paraphrase"], tools)


def test_named_options_are_stable_under_permutation():
    alternate = deepcopy(MEM)
    alternate["cases"].reverse()
    for case in MEM["cases"]:
        key = policy.skill_names(alternate)[case["name"]]
        assert policy.expand(case, alternate, key) == case["tools"]
    other = deepcopy(MEM)
    other["cases"][1]["name"] = other["cases"][0]["name"]
    with pytest.raises(ValueError):
        policy.skill_names(other)


def test_export_does_not_leak_answers():
    from distill import routing_examples

    samples = list(routing_examples(MEM))
    for sample, case in zip(samples, MEM["cases"], strict=True):
        body = json.loads(sample["messages"][1]["content"])
        assert set(body) == {"library", "objective"} and len(body["library"]) == 4
        assert body["objective"] == case["intent"]
        assert json.loads(sample["messages"][-1]["content"]) == {"skill": case["name"]}
        for row in MEM["cases"]:
            assert row["run"] not in str(sample)
        for name in ("inventory", "lookup", "delivery", "ride"):
            assert spec(name)["paraphrase"] not in str(sample)
