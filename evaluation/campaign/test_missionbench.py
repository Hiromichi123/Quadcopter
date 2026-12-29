import json
from zipfile import ZipFile
import pytest
import yaml

from missionbench import Brief, catalog
from relative import command, goal, payload


def test_blind_messages(tmp_path):
    archive = tmp_path / "input.zip"
    with ZipFile(archive, "w") as z:
        z.writestr(
            "dataset/test_unittest_missions.yaml", "visible: answer_name/config.yaml"
        )
        z.writestr(
            "dataset/answer_name/config.yaml",
            yaml.safe_dump(
                {
                    "instruction": "Read the sign.",
                    "ground_truth": {"secret": "never_send"},
                    "metadata": {
                        "target_object": "hidden",
                        "environment": "NHEnv",
                        "task_category": "inspection",
                    },
                    "tolerances": {"MAX_ACTIONS": 20, "MAX_STEP_SIZE": 6},
                    "drone_start_pose": {"x": 8731, "y": 1, "z": 2, "yaw": 3},
                    "camera": {"pitch": -45, "fov": 90},
                }
            ),
        )
    (episode,) = catalog(archive)
    serialized = json.dumps(payload(episode.brief, b"image", []))
    assert not any(
        x in serialized
        for x in ("never_send", "answer_name", "8731", "hidden", "NHEnv")
    )
    assert "Read the sign" in serialized


def test_only_one_permitted_action():
    brief = Brief("inspect", 3, 6, -45, 90)
    for bad in [
        "move_forward 7",
        "land",
        "fly_to(1,2,3)",
        "turn_left 19",
        "move_up 1;turn_left 1",
    ]:
        with pytest.raises(ValueError):
            command(brief, bad, [])
    with pytest.raises(ValueError):
        command(brief, "finish", [{}] * 3)
    assert command(brief, "move_forward 6", []) == ("move_forward", 6)


def test_ned_axes():
    origin = (1, 2, -3, 90)
    assert goal(origin, "move_forward", 2) == pytest.approx((1, 4, -3, 90))
    assert goal(origin, "strafe_right", 2) == pytest.approx((-1, 2, -3, 90))
    assert goal(origin, "move_down", 1) == pytest.approx((1, 2, -2, 90))


def test_parallax_geometry_and_degenerate_rays():
    import numpy as np
    from parallax import bearing, triangulate

    def project(point):
        x, y, z = point
        depth = (x + z) / np.sqrt(2)
        return (0.5 + y / (2 * depth), 0.5 + (z - x) / np.sqrt(2) / depth * 8 / 9)

    for axis in [np.array([1, 0, 0]), np.array([0, 0, 2]), np.array([0, -1, 0])]:
        obj = np.array([9, 1, 8])
        a, b = [bearing(project(p), -45, 90, 16 / 9) for p in (obj, obj - axis)]
        assert triangulate(a, b, axis) * b == pytest.approx(obj - axis)
        assert triangulate(a, a, axis) is None
        assert triangulate(a, b, -axis) is None
        assert triangulate(a, b, [0, 0, 0]) is None


def test_textureless_image_is_not_evidence():
    import numpy as np
    from parallax import estimate

    im = np.zeros((180, 320), dtype=np.uint8)
    assert estimate(im, im, (0.5, 0.5), [1, 0, 0], -45, 90) is None


def test_grounding_top_edge_is_not_centred():
    from grounding import steer, region

    brief = Brief("inspect", 20, 6, -45, 90)
    roof = dict(kind="detail", bbox_2d=[460, 4, 518, 37])
    assert steer(brief, region(roof), [], True).startswith("move_forward ")
    assert steer(brief, (0.24, 0.50, 0.1, 0.1), []).startswith("strafe_left ")
    assert steer(brief, (0.51, 0.75, 0.2, 0.1), []).startswith("move_down ")
    with pytest.raises(ValueError):
        region(dict(kind="detail", bbox_2d=[460, -1, 1001, 80]))


def test_recovery_ends_after_one_reversal():
    from grounding import steer

    brief = Brief("inspect", 20, 6, -45, 90)
    history = [dict(action="move_forward 3", observation={"kind": "object"})]
    assert steer(brief, None, history) == "move_backward 3"
    history.append(dict(action="move_backward 3", observation={"kind": "missing"}))
    assert steer(brief, None, history) is None


def test_repeated_action_not_in_dynamic_schema():
    brief = Brief("inspect", 20, 6, -45, 90)
    history = [dict(action="move_forward 3")] * 2
    data = payload(brief, b"pixels", history)
    assert (
        "move_forward 3"
        not in data["response_format"]["json_schema"]["schema"]["properties"]["action"][
            "enum"
        ]
    )


def test_reading_requires_another_view_and_centred_agreement():
    from grounding import confirm_read

    brief = Brief("read sign", 20, 6, -45, 90)

    def proposal(text, top=450):
        return dict(
            action="finish",
            answer=text,
            observation=dict(
                label="sign", kind="detail", bbox_2d=[480, top, 520, top + 80]
            ),
        )

    first = confirm_read(brief, proposal("AB 3", 650), [], b"view1")
    assert first["action"] == "move_down 0.6" and first["answer"] == ""
    assert (
        confirm_read(brief, proposal("AB 3"), [first], b"view1")["action"] != "finish"
    )
    assert (
        confirm_read(brief, proposal("ab 3"), [first], b"view2")["action"] == "finish"
    )
    second = confirm_read(brief, proposal("AB 8"), [first], b"view2")
    assert second["action"] != "finish"
    assert (
        confirm_read(brief, proposal("AB 9"), [first, second], b"view3")["action"]
        is None
    )
    assert (
        confirm_read(brief, proposal("AB 8"), [first, second], b"view3")["action"]
        == "finish"
    )
    lost = dict(action="move_backward 1", observation=dict(kind="missing"))
    assert (
        confirm_read(brief, proposal("AB 3"), [first, lost], b"view2")["action"]
        != "finish"
    )


def test_audit_keeps_missing_labels_distinct_from_success():
    from mb_audit import compare, coordinates

    assert compare("  OCR ", "ocr")
    assert not compare("ABC", "A BC")
    assert not compare("", "known")
    assert compare("", "") is None
    with pytest.raises(ValueError):
        coordinates((0, 1, 2, float("inf")))


def test_failed_trials_and_mislabeled_trials(tmp_path):
    from review_mb import collect
    from missionbench import Episode

    episodes = {
        "safe": Episode(
            "safe",
            "NHEnv",
            "inspection",
            (0, 0, 0, 0),
            Brief("inspect", 4, 5, -45, 90),
            "x",
        )
    }
    (tmp_path / "trial.json").write_text(json.dumps(dict(episode="safe")))
    with pytest.raises(ValueError):
        collect(tmp_path, episodes)
    (tmp_path / "result.json").write_text(
        json.dumps(dict(episode="other", reason="reported"))
    )
    with pytest.raises(ValueError):
        collect(tmp_path, episodes)
    (tmp_path / "result.json").write_text(
        json.dumps(dict(episode="safe", reason="error", detail="init failed"))
    )
    result = collect(tmp_path, episodes)
    assert result["frames"] == [] and result["reason"] == "error"
    assert result["official_score"] is None


def workbench(profile="local", model="", busy=False, address="device"):
    return dict(
        profile=profile,
        busy=busy,
        target=model,
        online=bool(model),
        slot={},
        edge=dict(
            job={},
            connected=profile == "edge",
            model=model,
            wanted=profile == "edge",
            units={"8b": "active" if model == "8b" else "inactive", "30b": "inactive"},
            stats={"available": 22000},
            address=address,
        ),
    )


def test_batch_borrows_existing_and_never_manages_bench(monkeypatch):
    import batch

    state = workbench("edge", "8b")
    monkeypatch.setattr(batch, "request", lambda: state)
    with batch.model(True):
        pass
    for state in (workbench("bench"), workbench("edge", "30b"), workbench(busy=True)):
        with pytest.raises(RuntimeError), batch.model(True):
            pytest.fail("must be rejected")


@pytest.mark.parametrize("mode", ["normal", "interrupted", "low_memory"])
def test_batch_preserves_local_monitor(monkeypatch, mode):
    import batch

    state = workbench()
    state["edge"].update(connected=True, wanted=True)
    if mode == "low_memory":
        state["edge"]["stats"]["available"] = 9000
    sent = []

    def post(path="status", body=None):
        nonlocal state
        if body:
            action, value = body["action"], body["value"]
            sent.append((action, value))
            if action == "profile":
                state = dict(state, profile=value)
            elif action == "model":
                state = workbench("edge", "8b" if value == "8b" else "")
                state["edge"]["job"] = dict(
                    id="job-" + value, action=action, model=value
                )
            else:
                pytest.fail("should not change the existing connection")
        return state

    monkeypatch.setattr(batch, "request", post)
    if mode == "low_memory":
        with pytest.raises(RuntimeError, match="memory"), batch.model(True):
            pytest.fail("insufficient memory")
        assert all(action != "model" for action, _ in sent)
    elif mode == "interrupted":
        with pytest.raises(InterruptedError), batch.model(True):
            raise InterruptedError()
    else:
        with batch.model(True):
            assert batch.ready(state)
    if mode != "low_memory":
        assert [v for action, v in sent if action == "model"] == ["8b", "stop"]
    assert state["profile"] == "local"
    assert state["edge"]["connected"] and state["edge"]["wanted"]


@pytest.mark.parametrize("connected, model", [(False, ""), (True, "8b"), (True, "30b")])
def test_batch_does_not_disturb_reconnecting_or_occupied_monitor(
    monkeypatch, connected, model
):
    import batch

    state = workbench("local", model)
    state["edge"].update(connected=connected, wanted=True)
    monkeypatch.setattr(batch, "request", lambda: state)
    with pytest.raises(RuntimeError, match="monitor"), batch.model(True):
        pytest.fail("should not change the route")


@pytest.mark.parametrize("switch", [True, False])
def test_batch_only_restores_own_session(monkeypatch, switch):
    import batch

    state = workbench()
    sent = []

    def post(path="status", body=None):
        nonlocal state
        if body:
            action, value = body["action"], body["value"]
            sent.append((action, value))
            if action == "profile":
                state = workbench(value)
            if action == "model":
                state = workbench("edge", "8b" if value == "8b" else "")
                state["edge"]["job"] = {
                    "id": "job-" + value,
                    "action": "model",
                    "model": value,
                }
        return state

    monkeypatch.setattr(batch, "request", post)
    with pytest.raises(InterruptedError), batch.model(True):
        assert state["target"] == "8b"
        if switch:
            state = workbench("edge", "8b", address="other")
        raise InterruptedError()
    assert sent[:2] == [("profile", "edge"), ("model", "8b")]
    if switch:
        assert len(sent) == 2
    else:
        assert sent[2:] == [("model", "stop"), ("profile", "local")]


def test_optical_tracking_only_for_well_supported_interiors():
    import numpy as np
    from flow_replay import flow

    blank = np.zeros((240, 400), np.uint8)
    interior = [250, 250, 750, 750]
    assert flow(blank, blank, interior) is None
    random = np.random.default_rng(15).integers(0, 256, (240, 400), dtype=np.uint8)
    shifted = np.roll(random, (3, 4), axis=(0, 1))
    assert flow(random, shifted, [200, 0, 450, 480]) is None
    assert flow(random, shifted, interior) == pytest.approx([260, 263, 760, 763], abs=2)
    with pytest.raises(ValueError):
        flow(blank, blank[1:], interior)


def test_component_probe_handles_absence_and_no_prior_answers(monkeypatch):
    import part_probe

    brief = Brief("inspect the rear housing", 20, 10, -45, 90)

    def fake(text, image, properties):
        assert brief.instruction in text
        assert image == b"current frame"
        assert set(properties) == {"label", "bbox_2d"}
        return dict(label="housing", bbox_2d=[0, 0, 0, 0])

    monkeypatch.setattr(part_probe, "structured", fake)
    assert part_probe.localize(brief, b"current frame")["kind"] == "missing"


def test_uncertain_second_view_cannot_resume_large_approach():
    from grounding import confirm_read

    b = Brief("transcribe sign", 20, 23, -45, 90)
    prior = dict(
        action="move_forward 1",
        observation=dict(kind="object"),
        reading=dict(frame="unique", text="a"),
    )

    def rejected(height):
        return dict(
            action="move_forward 5.75",
            answer="",
            observation=dict(kind="object", bbox_2d=[488, 120, 600, 120 + height]),
        )

    stopped = confirm_read(b, rejected(480), [prior], b"next")
    assert stopped["action"] is None and stopped["agreement"] == "unresolved"
    small = confirm_read(b, rejected(120), [prior], b"next")
    assert small["action"] == "move_forward 1"
    assert confirm_read(b, rejected(120), [prior, small], b"last")["action"] is None


def test_aborted_cold_load_is_stopped_only_by_its_owner(monkeypatch):
    import batch

    state = workbench("edge", "8b")
    state["online"] = False
    state["edge"]["job"] = dict(id="owned", action="model", model="8b")
    sent = []

    def post(path="status", body=None):
        nonlocal state
        if body:
            action, value = body["action"], body["value"]
            sent.append((action, value))
            if action == "model":
                state = workbench("edge")
                state["edge"]["job"] = dict(
                    id="stop-owned", action="model", model="stop"
                )
            else:
                state = workbench(value)
        return state

    monkeypatch.setattr(batch, "request", post)
    assert not batch.release("device", "some-previous-load")
    assert not batch.release("different-device", "owned")
    assert not sent
    assert batch.release("device", "owned")
    assert sent == [("model", "stop"), ("profile", "local")]


def test_busy_device_never_interrupted_by_cleanup(monkeypatch):
    import batch

    state = workbench("edge", "8b", busy=True)
    state["edge"]["job"] = dict(id="owned", action="model", model="8b")
    monkeypatch.setattr(batch, "request", lambda: state)

    def unavailable(*_args):
        raise TimeoutError("busy")

    monkeypatch.setattr(batch, "wait", unavailable)
    assert not batch.release("device", "owned")


def test_first_attempt_isolated_from_units_prior_trials_and_other_categories(
    tmp_path, monkeypatch
):
    import mb_split
    from missionbench import Episode
    from dataclasses import replace

    base = Episode(
        "inspection",
        "NHEnv",
        "Visual_Inspection",
        (0, 0, -10, 0),
        Brief("Inspect the surface", 20, 10, -45, 90),
        "unused",
    )
    shared = replace(base, code="unit")
    patrol = replace(base, code="patrol", category="patrol")
    other = replace(base, code="other", brief=replace(base.brief, fov_degrees=120))
    monkeypatch.setattr(
        mb_split,
        "catalog",
        lambda path, split="unit": (
            [shared] if split == "unit" else [base, shared, patrol, other]
        ),
    )
    for codes in ([], ["unit"], ["patrol"], ["other"], ["inspection", "inspection"]):
        with pytest.raises(ValueError):
            mb_split.select(tmp_path, codes)
    assert mb_split.select(tmp_path, ["inspection"]) == [base]
    old = tmp_path / "runs" / "trial"
    old.mkdir(parents=True)
    (old / "trial.json").write_text(json.dumps({"episode": "inspection"}))
    with pytest.raises(ValueError, match="already"):
        mb_split.select(tmp_path, ["inspection"])


def test_read_protocol_comes_from_task_words_only():
    from mb_split import needs_read

    for prompt, answer in (
        ("Read the license plate", True),
        ("examine the turbine rear", False),
        ("Report the printed letters", True),
        ("Find a red brick wall", False),
    ):
        assert needs_read(Brief(prompt, 20, 10, -45, 90)) == answer


def test_trace_relative_goal_and_collision_priority():
    from mb_trace import verify_motion

    start = [0, 0, -3, 90]
    move = dict(
        goal=[0, 2, -3, 90],
        actual=[0, 2.1, -3, 90],
        translation_m=2.1,
        residual_m=0.1,
        collision=False,
    )
    assert verify_motion(start, "move_forward", 2, move) is None
    assert (
        verify_motion(start, "move_forward", 2, dict(move, collision=True))
        == "collision"
    )
    assert (
        verify_motion(start, "move_forward", 2, dict(move, actual=[0, 2.1, -3, 107]))
        == "movement_error"
    )
    with pytest.raises(ValueError):
        verify_motion(start, "strafe_left", 2, move)
    with pytest.raises(ValueError):
        verify_motion(start, "move_forward", 2, dict(move, residual_m=0.5))


def test_postflight_trace_reconstructs_visual_action_without_inference():
    from mb_trace import check_action

    brief = Brief("Inspect this surface", 20, 10, -45, 90)
    step = dict(
        action="move_forward 5",
        observation=dict(kind="object", bbox_2d=[475, 70, 530, 190]),
        answer="",
        verification=None,
    )
    check_action(brief, step, [], b"pixels", "visual-servo-v2")
    with pytest.raises(ValueError, match="perception"):
        check_action(
            brief, dict(step, action="move_down 1"), [], b"pixels", "visual-servo-v2"
        )
    with pytest.raises(ValueError, match="crop"):
        check_action(
            brief,
            dict(step, verification=dict(verdict="complete", answer="yes")),
            [],
            b"pixels",
            "visual-servo-v2",
        )


def test_guard_checks_headroom_before_model_start(monkeypatch):
    import mb_resource as g

    monkeypatch.setenv("MB_RESERVE_MIB", "8704")
    monkeypatch.setattr(g, "rendering", lambda: False)
    monkeypatch.setattr(g, "available", lambda: 12400)
    monkeypatch.setattr(g, "pressure", lambda: 0)
    with pytest.raises(RuntimeError, match="defer"):
        g.preflight("CityEnv")
    assert g.preflight("ForestEnv") == 12400
    monkeypatch.setattr(g, "pressure", lambda: 8)
    with pytest.raises(RuntimeError, match="pressure"):
        g.preflight("ForestEnv")


def test_lost_headroom_terminates_only_own_process(tmp_path, monkeypatch):
    import mb_resource as g

    class Renderer:
        killed = False

        def poll(self):
            return -9 if self.killed else None

        def kill(self):
            self.killed = True

    proc = Renderer()
    monkeypatch.setattr(g, "available", lambda: 1000)
    monkeypatch.setattr(g, "pressure", lambda: 0)
    guard = g.Watch(proc, tmp_path, tmp_path / "STOP")
    with pytest.raises(RuntimeError, match="low host memory"):
        with guard:
            guard.thread.join(2)
    assert (
        proc.killed and json.loads(guard.path.read_text())["abort"] == "low host memory"
    )
    other = Renderer()
    assert not other.killed
    guard.stop.touch()
    assert guard.reason(19000, 0) == "stop file"


def test_normal_guard_closes_without_terminating_process(tmp_path, monkeypatch):
    import mb_resource as g

    class Renderer:
        def poll(self):
            return None

        def kill(self):
            raise AssertionError("unexpected kill")

    monkeypatch.setattr(g, "rendering", lambda: False)
    monkeypatch.setattr(g, "available", lambda: 24000)
    monkeypatch.setattr(g, "pressure", lambda: 0)
    guard = g.Watch(Renderer(), tmp_path, tmp_path / "STOP")
    with guard:
        assert guard.reason(30000, 0) is None
    assert guard.trigger is None and not guard.thread.is_alive()


def test_foreground_preempts_scene_even_with_free_ram(tmp_path, monkeypatch):
    import mb_resource as g

    folder = tmp_path / "112"
    folder.mkdir()
    (folder / "comm").write_text("blender\n")
    assert g.rendering(tmp_path)
    (folder / "comm").write_text("another\n")
    assert not g.rendering(tmp_path)
    monkeypatch.setattr(g, "rendering", lambda: True)
    monkeypatch.setattr(g, "available", lambda: 16000)
    monkeypatch.setattr(g, "pressure", lambda: 0)
    monkeypatch.setenv("MB_RESERVE_MIB", "128")
    assert g.reserve() >= 8704
    with pytest.raises(RuntimeError, match="Blender"):
        g.preflight("NHEnv")

    class Child:
        killed = False

        def poll(self):
            return None

        def kill(self):
            self.killed = True

    proc = Child()
    with pytest.raises(RuntimeError, match="competing renderer"):
        with g.Watch(proc, tmp_path, tmp_path / "STOP") as w:
            w.thread.join(2)
    assert proc.killed


def test_guard_report_checks_missing_log_pressure_gaps_and_abort(tmp_path):
    from mb_trace import guard_report

    path = tmp_path / "resources.jsonl"

    def log(*changes):
        samples = [
            dict(
                time=10 + i,
                reserve_mib=9216,
                available_mib=10100,
                pressure=0,
                abort=None,
            )
            | edit
            for i, edit in enumerate(changes)
        ]
        path.write_text("".join(json.dumps(sample) + "\n" for sample in samples))
        return guard_report(tmp_path)

    assert not guard_report(tmp_path)["observed_ok"]
    good = log({}, {"available_mib": 9300})
    assert good["observed_ok"] and good["min_margin_mib"] == 84
    for bad in (
        dict(available_mib=9200),
        dict(pressure=3),
        dict(time=18),
        dict(abort="competing renderer"),
    ):
        assert not log({}, bad)["observed_ok"]
    for bad in (dict(time=3), dict(reserve_mib=8704), dict(pressure=float("nan"))):
        with pytest.raises(ValueError):
            log({}, bad)
    with pytest.raises(ValueError):
        log(dict(abort="stop file"), {})


def test_pre_observation_retry_is_separate_and_single_use(tmp_path, monkeypatch):
    import mb_split
    from missionbench import Episode

    run = "1798000000000000001"
    episode = Episode(
        "abc",
        "CityEnv",
        "Visual_Inspection",
        (0, 0, 0, 0),
        Brief("Inspect", 20, 15, -45, 90),
        "unused",
    )
    monkeypatch.setattr(mb_split, "candidates", lambda _: {"abc": episode})
    path = tmp_path / "runs" / run
    path.mkdir(parents=True)
    trial = {"episode": "abc", "split": "held_out", "selection": "inspection-v1"}
    (path / "trial.json").write_text(json.dumps(trial))
    (path / "result.json").write_text(json.dumps({"episode": "abc", "reason": "error"}))
    guard = path / "resources.jsonl"
    guard.write_text(json.dumps({"abort": "application pressure"}))
    assert mb_split.retry_init(tmp_path, run) == episode
    with pytest.raises(ValueError):
        mb_split.select(tmp_path, ["abc"])
    with pytest.raises(ValueError):
        mb_split.retry_init(tmp_path, "../" + run)
    for name in ("eye-00.jpg", "state-00.json", "choice-00.json", "move-00.json"):
        (path / name).touch()
        with pytest.raises(ValueError):
            mb_split.retry_init(tmp_path, run)
        (path / name).unlink()
    guard.write_text(json.dumps({"abort": "stop file"}))
    with pytest.raises(ValueError):
        mb_split.retry_init(tmp_path, run)
    guard.write_text(json.dumps({"abort": "application pressure"}))
    again = path.parent / "1798000000000000002"
    again.mkdir()
    (again / "trial.json").write_text(
        json.dumps(trial | {"split": "retry", "retry_of": run})
    )
    with pytest.raises(ValueError):
        mb_split.retry_init(tmp_path, run)


def test_guarded_abort_does_not_fabricate_motion(tmp_path):
    from missionbench import Episode
    from mb_trace import interrupted_prefix

    ep = Episode(
        "abc",
        "CityEnv",
        "Visual_Inspection",
        (0, 0, -5, 0),
        Brief("Inspect", 20, 10, -45, 90),
        "unused",
    )
    step = {
        "action": "move_forward 5",
        "observation": {
            "kind": "object",
            "label": "vehicle",
            "bbox_2d": [475, 70, 530, 190],
        },
        "answer": "",
        "verification": None,
    }
    (tmp_path / "eye-00.jpg").write_bytes(b"pixels")
    (tmp_path / "state-00.json").write_text(json.dumps({"actual": ep.spawn, "step": 0}))
    (tmp_path / "choice-00.json").write_text(json.dumps({"actor": step, "wall_sec": 6}))
    report = interrupted_prefix(tmp_path, ep, "visual-servo-v2")
    assert report["unacknowledged"] == "move_forward 5"
    assert report["completed_moves"] == 0 and report["collision"] is None
    assert "reported" not in report and "end_m" not in report
    (tmp_path / "choice-01.json").write_text("{}")
    with pytest.raises(ValueError):
        interrupted_prefix(tmp_path, ep, "visual-servo-v2")
