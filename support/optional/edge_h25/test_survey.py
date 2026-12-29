"""Independent print, identity and first-exposure fault checks. No simulator or SSH."""

from collections import Counter
from hashlib import sha256
import math
from xml.etree import ElementTree as ET

import cv2 as cv
import numpy as np
import pytest

from draw_survey import BLOCKED, layout
from evaluate import bind_targets, check_print, grid, identity_errors
from survey_fault import FirstMiss


def test_print_layout_geometry():
    for seed in [0, 2**32 - 1, *range(1, 257)]:
        animals = layout(seed)
        assert layout(seed) == animals
        assert Counter(a[0] for a in animals) == dict.fromkeys(
            ["wolf", "monkey", "peacock", "tiger", "elephant"], 2
        )
        cells = Counter(grid(x / 1000, y / 1000) for _, x, y, _ in animals)
        assert sorted(cells.values()) == [1] * 6 + [2] * 2
        assert not (set(cells) & {*BLOCKED, "A9B1"})
        assert abs(animals[0][1] - animals[1][1]) == 224
        for j, (species, x, y, theta) in enumerate(animals):
            r = (150 if species == "elephant" else 75) * math.sqrt(2)
            assert -180 <= theta < 180
            assert (
                max(abs(x - round(x / 500) * 500), abs(y - round(y / 500) * 500)) + r
                < 250
            )
            for other, ox, oy, _ in animals[j + 1 :]:
                assert math.dist((x, y), (ox, oy)) > r + (
                    150 if other == "elephant" else 75
                ) * math.sqrt(2)


@pytest.mark.parametrize("seed", [-1, 2**32, None, True, "123", 1.5])
def test_bad_seed(seed):
    with pytest.raises(ValueError):
        layout(seed)


def test_only_unmatched_extra_is_cross_cell_duplicate():
    animals = [dict(species="tiger", x_mm=x, y_mm=500) for x in [660, 840]]

    def tiger(x, tag):
        return dict(name="tiger", x=x, y=0.5, target_id=tag)

    cells = {"A1B1": [tiger(0.66, "a")], "A2B1": [tiger(0.84, "b"), tiger(0.665, "c")]}
    matched = bind_targets(cells, animals)
    errors = identity_errors(cells, animals, matched)
    assert errors["matched"] == 2 and errors["cross_cell_duplicates"] == 1
    assert errors["extras"][0]["target_id"] == "c"
    cells["A1B1"] = []
    errors = identity_errors(cells, animals, bind_targets(cells, animals))
    assert len(errors["missed"]) == 1 and not errors["cross_cell_duplicates"]


def test_first_miss_suppresses_one_per_cardinality_without_rewriting_raw():
    fault = FirstMiss()
    raw = [{"name": "tiger"}]
    assert not fault.drop([], 0) and not fault.drop(raw, 1)
    assert fault.drop(raw, 0) and not fault.drop(raw, 0)
    assert fault.drop(raw * 2, 0) and not fault.drop(raw * 3, 0)
    assert raw == [{"name": "tiger"}]


def test_material_and_truth_stay_paired(tmp_path):
    from survey_print import install

    world = ET.fromstring(
        '<world name="nuedc_2025"><visual><material><script><name>NUEDC/habitat</name></script></material></visual></world>'
    )
    data = cv.imencode(".png", np.zeros((3200, 4000, 3), dtype=np.uint8))[1].tobytes()
    install(world, tmp_path, data)
    root = ET.Element("sdf")
    root.append(world)
    ET.ElementTree(root).write(tmp_path / "scene.world")
    gt = dict(
        version=1,
        seed=5,
        blocked=list(BLOCKED),
        texture_sha256=sha256(data).hexdigest(),
        animals=[
            dict(species=k, x_mm=x, y_mm=y, clockwise_deg=r) for k, x, y, r in layout(5)
        ],
    )
    check_print(tmp_path, gt)
    with pytest.raises(ValueError):
        check_print(tmp_path, dict(gt, seed=4))
    with pytest.raises(ValueError):
        check_print(tmp_path, dict(gt, texture_sha256="wrong"))
    with pytest.raises(ValueError):
        check_print(tmp_path, {})
    next((tmp_path / "survey/textures").glob("*.png")).write_bytes(b"broken")
    with pytest.raises(ValueError):
        check_print(tmp_path, gt)


def test_fixture_rejects_wrong_scene_and_invalid_png(tmp_path):
    from survey_print import install

    with pytest.raises(ValueError):
        install(ET.Element("world", name="nuedc_2026"), tmp_path, b"")
    scene = ET.fromstring(
        '<world name="nuedc_2025"><visual><material><script><name>NUEDC/habitat</name></script></material></visual></world>'
    )
    with pytest.raises(ValueError):
        install(scene, tmp_path, b"not a texture")


def test_missed_cells_must_be_the_first_of_both_kinds():
    from audit_survey import validate_injection

    one = {"withheld": [{"name": "tiger"}]}
    two = {"withheld": [{"name": "wolf"}] * 2}
    observations = {k: [{"names": []}] for k in ("a", "b", "c")}
    validate_injection(observations, {"a": one, "c": two}, True)
    with pytest.raises(ValueError):
        validate_injection(observations, {"a": one}, True)
    with pytest.raises(ValueError):
        validate_injection(observations, {"a": one, "c": two}, False)
    observations["a"][0]["names"] = ["tiger"]
    with pytest.raises(ValueError):
        validate_injection(observations, {"b": one, "c": two}, True)


def test_two_targets_cannot_share_one_detection():
    from audit_survey import validate_receipts

    shots = [{"seq": seq, "names": ["wolf", "wolf"]} for seq in [12, 14]]
    targets = [
        dict(cell="a", target_id=k, name="wolf", evidence_frames=[12, 14])
        for k in ["u", "v"]
    ]

    def check():
        validate_receipts(
            {"a": shots},
            {"a": targets},
            {"targets": 2, "status": {"u": "settled", "v": "expired"}},
        )

    check()
    shots[0]["names"].pop()
    with pytest.raises(ValueError):
        check()
    shots[0]["names"].append("wolf")
    targets[1]["evidence_frames"] = [12, 12]
    with pytest.raises(ValueError):
        check()
    targets[1]["evidence_frames"] = [12, 14]
    targets[1]["target_id"] = "u"
    with pytest.raises(ValueError):
        check()


def test_compare_trials_and_injection_identity():
    from audit_survey import compare

    def report(mode, cell):
        return dict(
            run=mode,
            experiment=dict(mode=mode, trial="q", texture_sha256="a", drop_first=True),
            reviews=[dict(cell=cell, withheld=["tiger"])],
            score=dict(
                camera_requests=60,
                sim_sec=230,
                wall_sec=231,
                tp=0,
                indication_verified=None,
                proxy94=40,
            ),
        )

    a, b = report("first", "a"), report("review", "b")
    d = compare([a, b])
    assert not d["same_injection"] and d["delta"]["indication_verified"] is None
    b["reviews"][0]["cell"] = "a"
    assert compare([a, b])["same_injection"]
    for k, value in [
        ("mode", "first"),
        ("texture_sha256", "b"),
        ("trial", "p"),
        ("drop_first", False),
    ]:
        with pytest.raises(ValueError):
            compare([a, dict(b, experiment={**b["experiment"], k: value})])
    with pytest.raises(ValueError):
        compare([a, dict(b, run="first")])


def test_local_background_handles_shift_without_hiding_solid_foreground():
    from shadow_gate import ratios

    bg = np.zeros((108, 108, 3), np.float32)
    bg[:, 54:] = 255
    img = np.roll(bg, 1, axis=1)
    base, outside = ratios(img, bg)
    assert base > 2 and outside == 0
    img[38:46, 38:46] = 255
    assert min(ratios(img, bg)) > 2


def test_review_budget_is_shared_with_false_alarms():
    from shadow_gate import replay

    rows = {str(k): dict(raw=[], base=2.1, outside=0.6) for k in range(6)}
    rows["x"] = dict(raw=["wolf"], base=2.2, outside=1.0)
    rows["y"] = dict(raw=["wolf", "wolf"], base=2.1, outside=1.7)
    assert replay(rows)["mask_tests"][1]["triggered"] == 0
    assert replay(rows, True)["extra"] == []
    assert replay(rows, True)["mask_tests"][2]["triggered"] == 1


def test_latest_lio_is_complete_nonblocking_and_private(tmp_path):
    from contextlib import closing
    from time import monotonic, sleep
    from lio_channel import Latest, Publisher

    path = tmp_path / "test.nav"
    with closing(Publisher(path)) as pub:
        pub.send(b"LIO before")
        assert pub.dropped == 1
        with closing(Latest(path)) as reader:
            assert path.stat().st_mode & 0o777 == 0o600
            with pytest.raises(FileNotFoundError):
                reader.read_text()
            with pytest.raises(ValueError):
                pub.send(b"LIO " + b"X" * 1024)
            for frame in [b"LIO a", b"LIO b"]:
                pub.send(frame)
            until = monotonic() + 1
            while reader.received < 2 and monotonic() < until:
                sleep(0.001)
            assert reader.read_text() == "LIO b" and pub.sent == 2
        assert not path.exists() and not reader.reader.is_alive()
        pub.send(b"LIO after")
        assert pub.dropped == 2


def test_aim_diagnosis_never_moves_reference_or_bridges_gaps():
    from aim_audit import diagnose

    def sample(t, d=0.004, speed=0.025):
        return dict(
            label="A2B2",
            phase="aim",
            target_id="x",
            target=[1.0, 1.0, 1.2, 0.0],
            lio=dict(
                source="point_lio", xyz=[1.0 + d, 1.0, 1.2], vel=[speed, 0, 0], t=t
            ),
        )

    cfg = dict(aim_radius_m=0.009, aim_hold_s=0.12)
    rows = [sample(i * 0.04) for i in range(5)]
    rows[0]["trim"] = [0.01, 0.015]
    rows[-1]["indication"] = "settled"
    assert diagnose(rows, cfg)["best_hold_ms"] == 160
    rows[2]["pose_gap"] = 0.5
    rows[-1]["indication"] = "expired"
    assert diagnose(rows, cfg)["best_hold_ms"] == 80
    assert diagnose(rows, cfg)["reason"] == "speed_or_hold"
    assert (
        diagnose(
            [sample(0, 0.011), dict(sample(0.04, 0.02), indication="expired")], cfg
        )["reason"]
        == "outside_radius"
    )
    rows[2]["target"][0] += 0.001
    with pytest.raises(ValueError):
        diagnose(rows, cfg)


def test_lio_timing_matches_across_socket_and_records_drops(tmp_path):
    from lio_channel import Latest, Publisher
    from time import monotonic, sleep
    from contextlib import closing
    from csv import DictReader

    tx, rx = tmp_path / "tx.csv", tmp_path / "rx.csv"
    path = tmp_path / "trace.nav"
    with closing(Publisher(path, tx)) as pub:
        pub.send(b"LIO 19.00 18.9 xyz")
        with closing(Latest(path, rx)) as reader:
            pub.send(b"LIO 19.02 18.9 xyz")
            end = monotonic() + 1
            while reader.received < 1 and monotonic() < end:
                sleep(0.002)
            assert reader.read_text() == "LIO 19.02 18.9 xyz"
        assert not tx.exists()
    sent = list(DictReader(tx.read_text().splitlines()))
    recv = list(DictReader(rx.read_text().splitlines()))
    assert [r["status"] for r in sent] == ["dropped", "sent"]
    assert len(recv) == 1 and sent[1]["sim_t"] == recv[0]["sim_t"] == "19.02"
    assert int(recv[0]["monotonic_ns"]) >= int(sent[1]["monotonic_ns"])
