from dataclasses import replace

import pytest

import mb_approach as policy
from mb_trace import check_action
from missionbench import Brief
from relative import command

B = Brief("Go close to the object and describe the condition.", 20, 15, -45, 90)
SMALL = {"label": "crate", "kind": "detail", "bbox_2d": [480, 480, 520, 520]}
BIG = SMALL | {"bbox_2d": [470, 470, 530, 530]}
OTHER = {"label": "background", "kind": "object", "bbox_2d": [80, 80, 920, 920]}
GOOD = {"verdict": "complete", "answer": "Open."}


def test_needs_evidence_over_two_views():
    history = []
    for obs, result in [(SMALL, "align"), (BIG, "candidate"), (BIG, "inspect")]:
        confirm = GOOD if result == "inspect" else None
        a = policy.control(B, obs, history, confirm)
        assert a["approach"]["status"] == result
        assert bool(a["answer"]) == (result == "inspect")
        command(B, a["action"], history)
        check_action(B, a, history, b"test", "approach-v1")
        history.append(a)
    assert history[-1]["action"] == "finish"
    with pytest.raises(ValueError):
        policy.control(B, SMALL, [], GOOD)
    with pytest.raises(ValueError):
        check_action(
            B, history[-1] | {"answer": "guessed"}, history[:2], b"test", "approach-v1"
        )
    assert (
        policy.control(B, BIG, history[:2], GOOD | {"answer": " "})["action"]
        != "finish"
    )
    assert not policy.compatible(OTHER, history[:1])
    assert not policy.compatible(OTHER | {"label": "crate"}, history[:1])


def test_relocalization_limit_and_return(monkeypatch):
    checks = []

    def fake_locate(brief, _sample):
        checks.append(brief.instruction)
        return OTHER if len(checks) < 2 else SMALL

    monkeypatch.setattr(policy, "locate", fake_locate)
    first = policy.control(B, SMALL, [], None)
    recovered = policy.decide(B, None, b"image", [first])
    assert len(checks) == 2 and "crate" in checks[-1]
    assert recovered["initial"] == OTHER and recovered["observation"] == SMALL
    assert recovered["action"] and not recovered["answer"]
    monkeypatch.setattr(policy, "locate", lambda *_: OTHER)
    lost = policy.decide(B, None, b"image", [first])
    assert not lost["action"] and not lost["answer"]
    with pytest.raises(ValueError):
        policy.control(B, SMALL, [first], None, SMALL)


def test_explicit_approach_only():
    assert policy.requested(B)
    assert not policy.requested(replace(B, instruction="Report the condition."))
    assert not policy.requested(replace(B, instruction="Inspect the approaching car."))


@pytest.mark.parametrize("step", [1, 5, 10, 15, 108])
def test_distant_motion_bounded(step):
    b = replace(B, step_m=step)
    a = policy.control(b, SMALL, [], None)
    assert command(b, a["action"], [])[1] <= min(step, 8)
