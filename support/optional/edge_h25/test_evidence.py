from copy import deepcopy
import pytest
from evidence import associate, CellVote, Ledger


def animal(x=1.0, name="wolf"):
    return dict(x=x, y=1.0, name=name, hit=[x, 1.0], local_hit=[x + 0.02, 1.0])


def vote(*shots, cell="A2B2"):
    v = CellVote(cell, 0.06)
    for i, objs in enumerate(shots):
        v.add(i, objs)
    return v


def test_must_confirm_on_new_frame():
    animal1 = animal()
    v = vote([animal1])
    with pytest.raises(ValueError):
        v.add(0, [animal1])
    with pytest.raises(ValueError):
        Ledger().commit(v)
    v.add(2, [])
    assert v.needs_frame()
    v.add(3, [animal(1.01)])
    assert not v.needs_frame()
    (target,) = Ledger().commit(v)
    assert target["evidence_frames"] == [0, 3]
    assert target["x"] == 1.005 and target["local_hit"] == [1.03, 1.0]


def test_two_lookalikes_cross_order():
    v = vote([animal(0.96), animal(1.04)], [animal(1.05), animal(0.95)])
    book = Ledger()
    a, b = book.commit(v)
    assert a["target_id"] != b["target_id"]
    assert a["x"] < b["x"]
    book.finish(a["target_id"], "settled")
    with pytest.raises(ValueError):
        book.finish(a["target_id"], "expired")
    with pytest.raises(ValueError):
        book.commit(v)
    with pytest.raises(ValueError):
        book.summary()
    book.finish(b["target_id"], "expired")
    assert book.summary()["outcomes"] == dict(settled=1, expired=1)


def test_assignment_cardinality_then_distance():
    assert associate(
        [animal(0.97), animal(1.03)], [animal(1.0), animal(0.93)], 0.06
    ) == ((0, 1), (1, 0))
    assert associate(
        [animal(0.98), animal(1.02)], [animal(1.01), animal(0.99)], 0.06
    ) == ((0, 1), (1, 0))


def test_disagreement_reject_one_off():
    v = vote([animal(), animal(1.12)], [animal(1.02)])
    assert v.needs_frame()
    v.add(2, [animal(0.99)])
    b = Ledger()
    assert len(b.commit(v)) == 1 and b.rejected["singleton"] == 1


def test_voting_never_accepts_two_hits_in_one_frame():
    v = vote([animal(), animal(1.01)], [], [])
    assert Ledger().commit(v) == []
    with pytest.raises(ValueError):
        v.add(4, [])


def test_semantic_conflict_requires_third_frame():
    v = vote([animal()], [animal(name="tiger")], [animal(name="tiger")])
    assert [o["name"] for o in Ledger().commit(v)] == ["tiger"]


def test_adjacent_overlap_and_blocked_roi():
    book = Ledger()
    one = animal(1.23)
    assert len(book.commit(vote([one], [one]))) == 1
    other = [animal(1.27), animal(1.48)]
    accepted = book.commit(vote(other, deepcopy(other), cell="A3B2"))
    assert len(accepted) == 1 and accepted[0]["x"] == 1.48
    assert book.rejected["overlap"] == 1
    assert Ledger().commit(vote([animal(1.26)], [animal(1.26)])) == []
    with pytest.raises(ValueError):
        vote([animal(float("nan"))])


def test_empty_cell_one_capture():
    assert Ledger().commit(vote([])) == []


def test_compensation_bounded_and_dwell_restarts_after_gap():
    from scheduling import Aim
    from types import SimpleNamespace
    import math

    cfg = SimpleNamespace(aim_timeout_s=3.5, aim_radius_m=0.009, aim_hold_s=0.12)
    trim = Aim(cfg)
    shifts = []
    for i in range(86):
        outcome, value = trim.step(i * 0.04, [0.021, 0.013], 0.012)
        if value:
            shifts.append(value)
    assert len(shifts) == 3 and max(math.hypot(*v) for v in shifts) <= 0.0320001
    aim = Aim(cfg)
    assert aim.step(0, [0.003, 0.002], 0.01)[0] == "waiting"
    assert aim.step(0.16, [0.003, 0.002], 0.01)[0] == "waiting"
    assert aim.step(0.24, [0.003, 0.002], 0.01)[0] == "waiting"
    assert aim.step(0.30, [0.003, 0.002], 0.01)[0] == "settled"
    with pytest.raises(ValueError):
        aim.step(0.21, [0.003, 0.002], 0.01)


def test_offline_credit_requires_matching_identity_receipt_and_contiguous_contact():
    from evaluate import credited

    obj = {"target_id": "T01", "evidence_frames": [2, 5]}
    rows = [
        dict(phase="scan", capture=k, image_stamp=k, label="A1B1", seq=k + 1)
        for k in (2, 5)
    ]
    rows += [
        dict(
            phase="aim",
            target_id="T01",
            label="A1B1",
            seq=8 + i,
            armed=True,
            vel=[0.001, 0, 0],
            t=0.04 * i,
        )
        for i in range(4)
    ]
    rows[-1]["indication"] = "settled"
    assert credited(rows, obj, "A1B1", {2, 3, 4, 5})["accepted"]
    assert not credited(rows, obj, "A1B1", {0, 1, 3, 5})["accepted"]
    assert not credited(rows, dict(obj, evidence_frames=[2, 2]), "A1B1", {2, 3, 4, 5})[
        "accepted"
    ]
    rows[-1]["indication"] = "expired"
    status = credited(rows, obj, "A1B1", {2, 3, 4, 5})
    assert status["sustained"] and not status["accepted"]
    rows[3]["target_id"] = "T02"
    assert not credited(rows, obj, "A1B1", {2, 3, 4, 5})["sustained"]


def test_suspicious_empty_budget_and_second_must_be_confirmed():
    from evidence import EmptyReview

    policy = EmptyReview(1)
    assert not policy.request("A1B1", [], 1.99)
    assert not policy.request("A1B2", [animal()], 2.8)
    assert policy.request("A2B2", [], 2.0)
    assert not policy.request("A3B1", [], 3.0)
    assert policy.selected == ["A2B2"] and policy.exhausted == ["A3B1"]
    with pytest.raises(ValueError):
        policy.request("A2B2", [], 4.0)
    with pytest.raises(ValueError):
        policy.request("A2B1", [], float("nan"))
    with pytest.raises(ValueError):
        EmptyReview(13)
    assert Ledger().commit(vote([], [])) == []
    assert Ledger().commit(vote([], [animal()], [])) == []
    v = vote([], [animal()])
    assert v.needs_frame()
    v.add(2, [animal()])
    (entry,) = Ledger().commit(v)
    assert entry["evidence_frames"] == [1, 2]
