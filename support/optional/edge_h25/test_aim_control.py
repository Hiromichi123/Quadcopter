"""Tests for opt-in terminal approach. No device or flight dependencies."""

import json
import math
from pathlib import Path
import pytest

from aim_control import Approach
from scheduling import Aim, Settings


def test_limited_damping_does_not_modify_the_aim_reference():
    a = Approach()
    goal = [0.5, 0.5]
    prev = (0.0, 0.0)
    for i in range(50):
        u = a.steer(0.04 * i, goal, (0.49, 0.5), (0.2, 0.0), (0.1, 0.0), (0.5, 0.5))
        assert math.dist(prev, u) <= 0.00960001
        assert math.hypot(*u) <= 0.03200001
        assert math.hypot(*a.bias) <= 0.05500001
        prev = u
    assert u[0] < 0 and goal == [0.5, 0.5]


def test_cell_boundary_and_recovery_restart():
    a = Approach()
    for i in range(24):
        shift = a.steer(
            0.04 * i, (0.744, 0.256), (0.60, 0.4), (0.0, 0.0), (0.0, 0.0), (0.5, 0.5)
        )
        assert 0.255 < 0.744 + shift[0] < 0.745 and 0.255 < 0.256 + shift[1] < 0.745
    assert a.update(2.0, [0.0, 0.0], [0.0, 0.0], [0.1, 0.2]) == (0.0, 0.0)
    assert a.bias == (0.0, 0.0) and not a.history
    with pytest.raises(ValueError, match="cell"):
        a.steer(3.0, (0.76, 0.5), (0.5, 0.5), (0.0, 0.0), (0.0, 0.0), (0.5, 0.5))


def test_repeated_samples_and_non_finite_inputs():
    a = Approach()
    a.update(1.0, [0.1, 0], [0, 0], [0, 0])
    u = a.update(1.04, [0.1, 0], [0, 0], [0, 0])
    assert a.update(1.04, [0, 0.1], [0, 0], [0, 0]) == u
    assert len(a.history) == 1
    for t in [0.9, float("nan"), float("inf")]:
        with pytest.raises(ValueError):
            a.update(t, [0, 0], [0, 0], [0, 0])
    with pytest.raises(ValueError):
        a.update(1.08, [0, 0], [0, 0], [0, float("inf")])


def test_bias_observer_corrects_drift_without_truth():
    a = Approach()
    # A positive command with no resulting movement indicates a negative offset.
    for i in range(38):
        u = a.update(1 + i * 0.04, [0, 0], [0, 0], [0.03, 0.0])
    assert u[0] == pytest.approx(0.015, abs=0.001)
    assert a.bias[0] == pytest.approx(-0.03, abs=0.002)
    assert len(a.history) < 26
    a.reset()
    assert not a.history and a.offset == (0.0, 0.0)


def test_original_criteria_still_apply_with_continuous_control():
    cfg = Settings(
        **json.loads(Path(__file__).with_name("scheduling.json").read_text())
    )
    a = Aim(cfg)
    for i in range(1, 55):
        assert a.step(0.04 * i, [0.011, 0], 0.001, allow_trim=False) == (
            "waiting",
            None,
        )
    assert a.step(2.3, [0.0, 0], 0.08, allow_trim=False)[0] == "waiting"
    for t in [2.34, 2.38, 2.42]:
        assert a.step(t, [0.0, 0.007], 0.04, allow_trim=False)[0] == "waiting"
    assert a.step(2.47, [0.005, 0.0], 0.02, allow_trim=False)[0] == "settled"
    assert a.step(3.5, [0.0, 0.0], 0.01, allow_trim=False)[0] == "expired"


def test_replay_checks_applied_output_goal_and_receipt():
    from audit_approach import check_target

    cfg = json.loads(Path(__file__).with_name("scheduling.json").read_text())
    obj = dict(target_id="T1", cell="A1B1", local_hit=[0.5, 0.5])
    rows = []
    zero = [0.0, 0.0]
    for i in range(5):
        ctrl = dict(
            profile="damped",
            bias=zero,
            offset=zero,
            previous=zero,
            output=zero,
            advanced=i == 4,
        )
        rows.append(
            dict(
                seq=i,
                target_id="T1",
                label="A1B1",
                phase="aim",
                target=[0.5, 0.5, 1.2, 0],
                armed=True,
                mode=6,
                aim_control=ctrl,
                lio=dict(
                    t=0.04 * i,
                    source="point_lio",
                    xyz=[0.5, 0.5, 1.2],
                    vel=[0.0, 0.0, 0.0],
                ),
            )
        )
    rows[-1]["indication"] = "settled"
    assert check_target(rows, obj, "damped", cfg)["checked_commands"] == 4
    for wrong in [
        dict(target=[0.49, 0.5, 1.2, 0]),
        dict(seq=22),
        dict(armed=False),
        dict(aim_control=dict(rows[1]["aim_control"], offset=[0.002, 0])),
        dict(aim_control=dict(rows[1]["aim_control"], output=[0.1, 0])),
        dict(aim_control=dict(rows[1]["aim_control"], previous=[0, 0.3])),
        dict(phase="scan"),
        dict(trim=[0.02, 0]),
    ]:
        with pytest.raises(ValueError):
            check_target(
                [rows[0], dict(rows[1], **wrong), *rows[2:]], obj, "damped", cfg
            )
    rows[3]["pose_gap"] = 0.11
    with pytest.raises(ValueError, match="dwell"):
        check_target(rows, obj, "damped", cfg)


def test_response_only_uses_point_lio_and_known_reference():
    from aim_response import local_series, simulate

    seq = [
        dict(
            target=[0.5, 0.5],
            label="A1B1",
            lio=dict(t=0.04 * i, source="point_lio", xyz=[0.5, 0.5], vel=[0.0, 0.0]),
        )
        for i in range(40)
    ]
    assert simulate(local_series(seq)) == (0.0, True)
    seq[2]["pose_gap"] = 0.5
    with pytest.raises(ValueError, match="reset"):
        local_series(seq)
    del seq[2]["pose_gap"]
    seq[3]["lio"]["source"] = "true_pose"
    with pytest.raises(ValueError):
        local_series(seq)


def test_cutout_clearance_accounts_for_boundary_scale_and_empty():
    import numpy as np
    from vision import template_interior

    alpha = np.zeros((9, 15), np.uint8)
    alpha[:5, 10:] = 255
    assert template_interior(alpha, 0.15) == pytest.approx((0.05, -0.02))
    with pytest.raises(ValueError, match="empty"):
        template_interior(alpha * 0, 0.15)


@pytest.mark.parametrize(
    ("angle", "expected"),
    [(0, (0.53, 0.48)), (90, (0.48, 0.47)), (180, (0.47, 0.52)), (270, (0.52, 0.53))],
)
def test_interior_preserves_detection_and_registration(angle, expected):
    from vision import refine_hit

    original = dict(name="tiger", angle=angle, x=0.5, y=0.5, score=0.51)
    obj = dict(original, hit=[0.5, 0.5], local_hit=[0.51, 0.48])
    refine_hit(obj, (0.03, 0.02), (0.01, -0.02), (0.5, 0.5))
    assert obj["aim_source"] == "template_interior"
    assert obj["hit"] == pytest.approx(expected)
    assert obj["local_hit"] == pytest.approx((expected[0] + 0.01, expected[1] - 0.02))
    assert all(obj[k] == v for k, v in original.items())


@pytest.mark.parametrize(("x", "shift"), [(0.72, -0.02), (0.71, 0.01)])
def test_interior_outside_on_either_frame_retains_original(x, shift):
    from vision import refine_hit

    obj = dict(angle=0, x=x, y=0.5, hit=[0.7, 0.5], local_hit=[0.7 + shift, 0.5])
    refine_hit(obj, (0.03, 0.02), (shift, 0.0), (0.5, 0.5))
    assert obj["aim_source"] == "fallback"
    assert obj["hit"] == [0.7, 0.5] and obj["local_hit"] == [0.7 + shift, 0.5]


def test_exposure_needs_lio_and_rejects_changed_steering():
    from audit_exposure import pose, compare

    nav = dict(source="point_lio", xyz=[1, 2, 3], rpy=[0.01, 0.02, 1.5], z=1.08)
    assert pose(nav) == [1, 2, 1.08, 1.5, 0.01, 0.02]
    with pytest.raises(ValueError, match="local"):
        pose(dict(nav, source="ground"))
    a = dict(name="tiger", score=0.5, angle=90, local_hit=[0.49, 0.505])
    assert compare([a], [dict(a, score=0.501)]) == pytest.approx(0.001)
    for tampered in [
        dict(a, local_hit=[0.49, 0.5049]),
        dict(a, name="wolf"),
        dict(a, score=0.61),
        dict(a, angle=100),
    ]:
        with pytest.raises(ValueError):
            compare([a], [tampered])


def test_sitl_ulog_intervals_are_by_identity_not_cell():
    from station_ulog import aim_groups

    def window(tag, first):
        return [
            dict(
                seq=first + i,
                label="A6B6",
                phase="aim",
                target_id=tag,
                armed=True,
                mode=6,
                setpoint_ns=(i + first) * 40000000,
            )
            for i in range(5)
        ]

    a, b = window("X", 1), window("Y", 6)
    a[-1]["indication"] = "expired"
    b[-1]["indication"] = "settled"
    groups = aim_groups(a + b)
    assert list(groups) == ["X", "Y"] and len(groups["X"]) == len(groups["Y"]) == 5
    for broken in (
        a[:-1],
        a[0:2] + a[3:],
        a + [dict(b[0], target_id="X")],
        a[:-1] + [dict(a[-1], armed=False)],
        a[:-1] + [dict(a[-1], label="A6B7")],
    ):
        with pytest.raises(ValueError):
            aim_groups(broken)


def test_position_resolution_cannot_be_restored_by_good_global_data():
    from station_ulog import aligned_truth, local_motion, global_motion

    points = [dict(t=1 + 0.04 * i, xyz=[0, 0.004 * i, 1.2]) for i in range(7)]
    local = dict(
        timestamp=[1000000 + 40000 * i for i in range(7)],
        x=[5286007.0] * 7,
        y=[722347.0] * 7,
    )
    assert local_motion(points, local)["within_limit"]
    assert local_motion(points, local)["max_float32_step_mm"] == 500
    with pytest.raises(ValueError, match="displacement"):
        aligned_truth(points, local)
    base = 47
    alt = dict(
        timestamp=[1020000, 1120000, 1220000],
        lat=[base + math.degrees(0.01 * i / 6371000) for i in range(3)],
        lon=[8] * 3,
    )
    assert global_motion(points, alt)["max_relative_error_mm"] == 0
    with pytest.raises(ValueError, match="missing"):
        global_motion(points, dict(alt, timestamp=[1020000, 1220000]))


def test_aim_decides_on_exact_nanosecond_boundaries():
    cfg = Settings(
        **json.loads(Path(__file__).with_name("scheduling.json").read_text())
    )

    def result(stamps):
        a = Aim(cfg)
        out = []
        for t in stamps:
            out.append(a.step(t, [0.006, 0], 0.035, allow_trim=False)[0])
        return out[-1]

    # Recorded A1B5 exposure, terminal goal originally missed by a binary rounding error.
    assert (
        result([t - 178.775 for t in (181.675, 181.715, 181.755, 181.795)]) == "settled"
    )
    assert result([0, 0.04, 0.08, 0.119999999]) == "waiting"
    assert result([0, 0.04, 0.08, 0.120]) == "settled"
    assert result([0.7, 0.8, 0.82]) == "settled"
    assert result([0.7, 0.800000001, 0.82]) == "waiting"
    assert result([3.38, 3.42, 3.46, 3.50]) == "expired"


def test_gap_boundary_matches_controller_and_receipt():
    controller = Approach()
    for t in (0.7, 0.8):
        controller.update(t, [0.01, 0.01], [0.04, 0], [0, 0])
    assert controller.history
    controller.update(0.900000001, [0.01, 0.01], [0.04, 0], [0, 0])
    assert not controller.history


def test_clock_replay_reports_change_without_rewriting_receipt(tmp_path):
    from audit_dwell import replay

    cfg = Settings(
        **json.loads(Path(__file__).with_name("scheduling.json").read_text())
    )
    rows = [dict(seq=1, lio=dict(t=178.775))]
    for i, t in enumerate([181.675, 181.715, 181.755, 181.795, 181.835]):
        rows.append(
            dict(
                seq=i + 2,
                phase="aim",
                target_id="T009",
                label="A1B5",
                target=[1, 2],
                lio=dict(t=t, source="point_lio", xyz=[1.003, 2], vel=[0.032, 0]),
            )
        )
    rows[-1]["indication"] = "settled"
    path = tmp_path / "ground.jsonl"
    text = "".join(json.dumps(r) + "\n" for r in rows)
    path.write_text(text)
    receipt = replay(tmp_path, cfg)["receipts"][0]
    assert (
        receipt["earlier_ms"] == 40
        and receipt["replayed_seq"] == 5
        and path.read_text() == text
    )
    rows[2]["lio"]["source"] = "gazebo"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    with pytest.raises(ValueError, match="mixed"):
        replay(tmp_path, cfg)
