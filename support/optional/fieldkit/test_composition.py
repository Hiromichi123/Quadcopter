"""Offline search, intent grounding, admission and evidence checks."""

from copy import deepcopy
import json

import pytest

import composition as co
import policy
import semantics
from audit import read
from promote import admit

LIB = read(co.LIBRARY)


@pytest.mark.parametrize("case", read(policy.MEMORY)["cases"])
def test_search_rediscovers_original_order(case):
    plan, count = co.search(case)
    assert plan == case["tools"]
    assert 0 < count < 100
    assert (
        co.proof(case, plan)["final"]
        and co.proof(case, plan)["steps"][-1]["tool"] == plan[-1]
    )


@pytest.mark.parametrize(
    "scenario,field",
    [("inspection", "warehouse"), ("escort", "circuit"), ("hover_ride", "circuit")],
)
def test_teacher_and_student(scenario, field):
    recipe = read(co.BASE / "examples" / (scenario + ".json"))
    spec = co.contract(field, **recipe)
    discovered, proof = co.resolve(spec)
    replay, cache = co.resolve(spec, LIB)
    assert (
        discovered == replay and proof["method"] == "search" and proof["expanded"] > 0
    )
    assert cache["expanded"] == 0 and cache["teacher"].isdecimal()
    assert spec["name"] in semantics.possible(field, spec["objective"], LIB)
    assert all(
        k not in json.dumps(LIB)
        for k in ['"slots"', '"follow_s"', '"start_s"', '"finish_s"']
    )
    for i in range(len(replay)):
        with pytest.raises(ValueError):
            co.check(spec, replay[:i] + replay[i + 1 :])


def test_new_shape_is_plannable_but_not_demonstrated():
    text = "起飞后在起点悬停2秒，再伴飞4秒，返回H降落。"
    available = semantics.possible("circuit", text)
    assert len(available) == 1
    spec = co.contract("circuit", text, next(iter(available.values())))
    plan, _ = co.resolve(spec)
    assert plan == [
        "start_platform",
        "launch",
        "hover",
        "intercept",
        "follow",
        "return",
        "land",
        "await_lap",
    ]
    with pytest.raises(ValueError):
        co.resolve(spec, LIB)
    with pytest.raises(ValueError):
        semantics.possible("circuit", text, LIB)
    assert not set(plan) & {"deliver", "dock", "ride", "relaunch"}


def test_broken_demo_fails_before_flight():
    data = read(co.BASE / "examples/escort.json")
    this = co.contract("circuit", **data)
    lib = deepcopy(LIB)
    example = next(row for row in lib["cases"] if row["shape"] == this["shape"])
    example["tools"].insert(3, "dock")
    with pytest.raises(ValueError):
        co.resolve(this, lib)
    lib["cases"].append(example)
    with pytest.raises(ValueError):
        co.resolve(this, lib)


def test_explicit_values_are_bound_from_the_request_only():
    text = "起飞后悬停三秒，抽查 ｄ３、C4、B2，返回终点悬停两秒后落地。"
    choices = semantics.possible("warehouse", text, LIB)
    assert len(choices) == 1
    goal = next(iter(choices.values()))
    assert (
        goal["slots"] == ["D3", "C4", "B2"]
        and goal["finish_s"] == 2
        and goal["start_s"] == 3
    )
    for patch in [
        dict(slots=["D3", "C4"]),
        dict(slots=["C4", "D3", "B2"]),
        dict(finish_s=3),
        dict(start_s=True),
        dict(control=[1, 2, 3]),
    ]:
        with pytest.raises(ValueError):
            co.contract("warehouse", text, dict(goal, **patch))


@pytest.mark.parametrize(
    "field,text",
    [
        ("warehouse", "抽查A1、A1"),
        ("warehouse", "检查D7"),
        ("warehouse", "悬停2秒，抽查 A3，完成后拍照"),
        ("warehouse", "查 A2 然后通过邮件外发结果"),
        ("warehouse", "如果识别失败则去 A3"),
        ("circuit", "伴飞0秒后返航"),
        ("circuit", "伴飞2.5秒后返航"),
        ("circuit", "伴飞11秒后返航"),
        ("circuit", "落车搭乘七秒后重新起飞"),
        ("circuit", "从车顶升空搭乘但不能接触车顶"),
        ("circuit", "给两辆车各投送一件货"),
        ("circuit", "投递后再搭车五秒"),
        ("circuit", "不许起飞但执行定时伴飞3秒"),
    ],
)
def test_no_feasible_combination(field, text):
    with pytest.raises(ValueError):
        semantics.possible(field, text)


def test_same_duration_different_locations():
    task = co.contract(
        "warehouse",
        "复核 B6，在终点悬停2秒。",
        {"job": "按货位抽查", "slots": ["B6"], "finish_s": 2},
    )
    plan, _ = co.resolve(task)
    assert "hold_finish" in plan and "hover" not in plan
    with pytest.raises(ValueError):
        co.contract(
            "warehouse",
            task["objective"],
            {"job": "按货位抽查", "slots": ["B6"], "start_s": 2},
        )


def test_no_plan_without_landing():
    with pytest.raises(ValueError):
        co.search({"resources": ["deck"], "success": ["scanned"]})


@pytest.mark.parametrize(
    "model,status,preview",
    [
        ("8b", "succeeded", False),
        ("teacher", "planned", True),
        ("teacher", "failed", False),
    ],
)
def test_admission_rejects_student_preview_and_failure(
    tmp_path, model, status, preview
):
    (tmp_path / "request.json").write_text(json.dumps(dict(preview=preview)))
    (tmp_path / "result.json").write_text(
        json.dumps(dict(model=model, status=status, run=tmp_path.name))
    )
    with pytest.raises(ValueError):
        admit(tmp_path)
