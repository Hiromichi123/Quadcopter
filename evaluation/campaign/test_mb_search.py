from dataclasses import replace

import pytest

from mb_search import cold_start, sweep
from missionbench import Brief
from relative import command, goal

B = Brief("Inspect the object", 20, 15, -45, 90)
MISS = {
    "action": None,
    "observation": {"kind": "missing", "bbox_2d": [0, 0, 0, 0]},
    "answer": "",
    "verification": None,
}


@pytest.mark.parametrize("limit", [5, 10, 15, 25, 108])
def test_no_translation_and_return_after_missing(limit):
    brief = replace(B, step_m=limit)
    origin = (1, 2, -5, 178)
    pose = origin
    history = []
    for _ in range(3):
        action = cold_start(brief, MISS, history)
        op, n = command(brief, action, history)
        assert op.startswith("turn_")
        pose = goal(pose, op, n)
        assert pose[:3] == origin[:3]
        history.append(MISS | {"action": action})
    assert pose == pytest.approx(origin)
    assert cold_start(brief, MISS, history) is None


def test_recognition_returns_control_to_original_policy():
    seen = MISS | {"observation": {"kind": "object", "bbox_2d": [40, 50, 70, 80]}}
    first = cold_start(B, MISS, [])
    assert cold_start(B, seen, [MISS | {"action": first}]) is None
    assert cold_start(B, MISS, [seen | {"action": first}]) is None
    assert cold_start(B, MISS, [MISS | {"action": "move_up 1"}]) is None
    assert cold_start(B, MISS | {"answer": "guess"}, []) is None
    assert (
        cold_start(
            B, MISS | {"observation": {"kind": "missing", "bbox_2d": [0, 0, 1, 1]}}, []
        )
        is None
    )
    assert not sweep(replace(B, max_actions=4))
    assert not sweep(replace(B, step_m=1))
