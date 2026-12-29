"""Local, deterministic checks for H25 routing, without loading weights or any flight backend."""

from dataclasses import replace
from pathlib import Path
from unittest import TestCase
from unittest.mock import Mock, patch

import cv2 as cv
import numpy as np
from mission_planner.context import Halt
from mission_planner.contract import load_mission
from mission_planner.planner import Planner
from routes import plan
from scheduling import Aim, Schedule, confirm, evidence_total
from vision import PPM, N, register_local


def animal(name="wolf", x=0.5, y=0.5, score=0.7):
    return dict(name=name, x=x, y=y, score=score)


class ScheduleTest(TestCase):
    def setUp(self):
        self.model = Mock(names={"executor": "test"})
        self.log = []
        cfg = dict(blocked=["A3B3", "A4B3", "A5B3"], start="A9B1")
        self.plans = {k: plan(cfg, k) for k in ["rows", "cols"]}
        self.s = Schedule(
            "adaptive", self.model, self.plans, lambda **e: self.log.append(e)
        )
        self.data = dict(
            coverage=60, count=1, by_cell={"A1B1": ["wolf"]}, by_species={"wolf": 1}
        )
        self.ctx = dict(
            remaining_outputs=["total"],
            skills={},
            observations={"e1": {"source": "rows", "data": self.data}},
        )
        self.found = [animal(), animal("monkey")]
        self.patch = Mock()

    def test_routing_with_current_schema(self):
        initial = dict(
            self.ctx,
            observations={},
            skills={k: dict(type="observe") for k in self.plans},
        )
        with self.assertRaises(ValueError):
            self.s.decide("executor", initial, {"not": {}}, 3)
        self.assertEqual(
            self.s.decide("executor", initial, {}, 3),
            dict(tool="observe", skill="rows"),
        )
        self.assertEqual(
            self.s.decide("executor", self.ctx, {}, 3),
            dict(tool="submit", output="total", value=1, refs=["e1"]),
        )
        self.model.decide.assert_not_called()
        self.assertEqual(self.s.metrics["rules"], 2)

    def test_no_fabricated_totals(self):
        for change in [
            dict(coverage=59),
            dict(count=True),
            dict(by_species={"wolf": True}),
            dict(count=2),
            dict(by_cell={"A4B3": ["wolf"]}),
            dict(by_species={"wolf": 2}),
            dict(by_cell={"A1B1": ["unknown"]}),
        ]:
            self.assertIsNone(
                evidence_total(
                    dict(self.data, **change), set(self.plans["rows"]["grid"])
                )
            )
        self.data["count"] = 2
        with self.assertRaises(Halt):
            self.s.decide("executor", self.ctx, {}, 3)

    def test_escalation(self):
        self.s.decide("executor", dict(self.ctx, hints=["inspect"]), {}, 3)
        self.s.unresolved.append("A1B1")
        self.s.decide("executor", self.ctx, {}, 3)
        self.assertEqual(self.model.decide.call_count, 2)
        self.assertEqual(self.s.metrics["planner_calls"], 2)

    def test_risk(self):
        for items, reason in [
            ([], "pass"),
            ([animal()], "pass"),
            ([animal(score=0.49)], "weak"),
            ([animal(x=0.72)], "border"),
            (self.found, "multiple"),
            ([animal(), animal()], "duplicate"),
        ]:
            self.assertEqual(self.s.classify("A1B1", items), reason)
        r = self.s.check("A1B1", [animal(), animal()], None, "duplicate", 5)
        self.s.finish_check("A1B1", r)
        self.assertEqual(self.s.metrics["reviews"], 0)
        self.assertEqual(self.s.metrics["repeats"], 1)

    @patch("review.center_crop")
    @patch("review.identify")
    def test_review(self, identify, crop):
        identify.side_effect = [
            dict(animals=["monkey", "wolf"]),
            dict(animals=["wolf", "wolf"]),
            TimeoutError(),
        ]
        for result in ("accept", "recheck", "recheck", "recheck"):
            reply = self.s.check("A1B1", self.found, self.patch, "multiple", 4)
            self.assertEqual(reply["tool"], result)
            self.s.finish_check("A1B1", reply)
        self.assertEqual(identify.call_count, 3)
        self.assertEqual(identify.call_args.kwargs["timeout"], 4)
        self.assertEqual(self.s.metrics["errors"], 1)
        self.assertEqual(self.s.metrics["skipped"], 1)

    def test_no_time_left(self):
        self.s.metrics["review_ms"] = self.s.metrics["limit_ms"] - 100
        reply = self.s.check("A1B1", self.found, None, "multiple", 30)
        self.s.finish_check("A1B1", reply, static=True)
        self.assertEqual(reply["reason"], "budget")
        self.assertEqual(self.s.unresolved, ["A1B1"])
        self.assertEqual(self.s.metrics["reviews"], 0)
        with self.assertRaises(ValueError):
            replace(self.s.cfg, review_calls=-1)

    def test_unique_correspondence(self):
        refs = [animal(), animal(x=0.58)]
        self.assertEqual(len(confirm(refs, [animal(x=0.51), animal(x=0.49)], 0.06)), 1)
        self.assertEqual(len(confirm(refs, [animal(x=0.53), animal(x=0.5)], 0.06)), 2)
        self.assertFalse(confirm(refs, [animal("tiger")], 0.06))

    def test_legacy(self):
        s = Schedule("agent", self.model, self.plans, Mock())
        s.decide("executor", self.ctx, {}, 3)
        self.model.decide.assert_called_once()
        self.assertEqual(s.classify("A1B1", self.found), "legacy")
        self.assertEqual(s.classify("A1B1", self.found, static=True), "pass")
        s.metrics["reviews"] = 2
        self.assertEqual(s.classify("A1B1", self.found), "pass")

    def test_full_planner_contract(self):
        mission = load_mission(Path(__file__).with_name("mission.json"))
        backend = Mock()
        backend.name = "mock-survey"
        backend.call.return_value = dict(phase="succeeded", observation=self.data)
        result = Planner(mission, backend, self.s, Mock()).run()
        self.assertEqual(result["code"], "COMPLETED")
        self.assertEqual(result["results"]["total"], {"value": 1, "refs": ["e1"]})
        backend.call.assert_called_once()
        self.assertEqual(backend.call.call_args.args[0], "rows")
        self.model.decide.assert_not_called()

    def test_registration_maps_back_to_local_frame(self):
        bg = (
            np.random.default_rng(4)
            .integers(0, 255, (N, N, 3), dtype=np.uint8)
            .astype("float32")
        )
        for dx, dy in [(-2, 3), (2, -1), (0, 0)]:
            image = cv.warpAffine(bg, np.float32([[1, 0, dx], [0, 1, dy]]), (N, N))
            out, local = register_local(image, bg)
            self.assertEqual(local, (dx / PPM, -dy / PPM))
            np.testing.assert_array_equal(out[6:-6, 6:-6], bg[6:-6, 6:-6])
        self.assertEqual(register_local(bg, bg * 0)[1], (0.0, 0.0))

    def test_aim_requires_continuous_dwell(self):
        aim = Aim(self.s.cfg)
        for elapsed, speed in [(0, 0.01), (0.1, 0.1), (0.13, 0.01), (0.2, 0.01)]:
            self.assertEqual(aim.step(elapsed, [0, 0], speed)[0], "waiting")
        self.assertEqual(aim.step(0.27, [0, 0], 0.01)[0], "settled")

    def test_aim_time_and_correction_are_bounded(self):
        aim = Aim(self.s.cfg)
        delta = [0.024, -0.032]
        self.assertEqual(aim.step(1.0, delta, 0.001)[0], "waiting")
        self.assertEqual(aim.step(1.8, delta, 0.1)[0], "waiting")
        outcome, offset = aim.step(1.9, delta, 0.005)
        self.assertEqual(outcome, "adjusted")
        np.testing.assert_allclose(offset, [0.012, -0.016])
        self.assertEqual(aim.step(2.0, delta, 0.005)[0], "waiting")
        self.assertEqual(aim.step(3.51, delta, 0.005)[0], "expired")

    def test_tie_and_invalid_policy(self):
        self.plans["cols"]["length"] = self.plans["rows"]["length"]
        initial = dict(
            self.ctx,
            observations={},
            skills={k: dict(type="observe") for k in self.plans},
        )
        self.assertIsNone(self.s.decision(initial))
        with self.assertRaises(ValueError):
            Schedule("unknown", self.model, self.plans, Mock())


class PeerTest(TestCase):
    def setUp(self):
        import workbench_agent

        self.peer = workbench_agent

    def test_loading_and_busy(self):
        active = dict(
            model="30b",
            ready=False,
            conflict=False,
            slot={},
            units={"30b": "active", "8b": "inactive"},
        )
        with (
            patch.object(self.peer, "model_state", return_value=active),
            patch.object(self.peer, "processes", return_value=[]),
            patch.object(self.peer.subprocess, "run") as run,
        ):
            self.assertEqual(
                self.peer.change_model("30b"), {"ok": True, "ready": False}
            )
            with self.assertRaises(ValueError):
                self.peer.change_model("8b")
            active["slot"]["is_processing"] = True
            with self.assertRaises(ValueError):
                self.peer.change_model("stop")
            run.assert_not_called()

    def test_unfinished_start_after_wait(self):
        inactive = dict(model=None, ready=False, conflict=False, slot={})
        loading = dict(inactive, model="30b", units={"30b": "active", "8b": "inactive"})
        with (
            patch.object(self.peer, "model_state", side_effect=[inactive, loading]),
            patch.object(self.peer, "weights", return_value=True),
            patch.object(self.peer, "processes", return_value=[]),
            patch.object(self.peer.subprocess, "run") as run,
            patch.object(self.peer.time, "monotonic", side_effect=[1, 2, 200]),
            patch.object(self.peer.time, "sleep"),
        ):
            self.assertEqual(
                self.peer.change_model("30b"),
                {"ok": True, "ready": False, "loading": True},
            )
            self.assertEqual(run.call_count, 1)

    def test_model_pin_and_policy_closed(self):
        import tempfile

        with (
            tempfile.TemporaryDirectory() as folder,
            patch.object(self.peer, "ROOT", Path(folder)),
            patch.object(
                self.peer,
                "model_state",
                return_value=dict(model="30b", ready=True, slot={}),
            ),
            patch.object(self.peer, "processes", return_value=[]),
            patch.object(self.peer.os, "execv") as launch,
        ):
            for args in ["8b adaptive", "30b invalid", "30b agent extra"]:
                with self.assertRaises(ValueError):
                    self.peer.main("sitl wb-sitl-" + "1" * 19 + " " + args)
            launch.assert_not_called()
