"""Offline regression cases. No ROS, models, network calls or device operations."""
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from mission_planner.contract import decode, encode, load_mission, read
from mission_planner.history import Journal, history, replay, score
from mission_planner.models import Script
from mission_planner.planner import Planner
from mission_planner.tools import Fixture


TASKS = Path(__file__).resolve().parents[2]/"tasks"
SAMPLES = TASKS/"semantic"


class AdaptiveTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.plan = load_mission(SAMPLES/"survey.json")
        self.frames = Fixture(self.plan, SAMPLES/"survey.frames.json")
        self.script = read(SAMPLES/"survey.script.json")

    def run_script(self):
        path = self.tmp/"script.json"
        path.write_text(encode(self.script), encoding="utf8")
        self.log = io.StringIO()
        return Planner(self.plan, self.frames, Script(path), Journal(self.log)).run()

    def test_partition_and_replay(self):
        result = self.run_script()
        self.assertEqual(result["status"], "succeeded")
        self.assertEqual(len(result["tree"]), 4)
        self.assertEqual(score(result, read(SAMPLES/"survey.truth.json"))["correct"], 2)
        path = self.tmp/"run.jsonl"
        path.write_text(self.log.getvalue(), encoding="utf8")
        self.assertEqual(replay(history(path))["results"], result["results"])

    def test_partition_cannot_drop_an_output(self):
        self.script[2]["decision"]["children"].pop()
        self.assertEqual(self.run_script()["code"], "INVALID_PARTITION")

    def test_duplicate_ref(self):
        self.script[-1]["decision"]["refs"] = ["e1", "e1"]
        result = self.run_script()
        self.assertEqual(result["code"], "INVALID_EVIDENCE")
        self.assertEqual(list(result["results"]), ["A"])
        self.assertEqual(result["missing"], ["B"])

    def test_stale_observation(self):
        self.frames.data["detail"][0]["stamp_ns"] = 100
        self.assertEqual(self.run_script()["code"], "STALE_OBSERVATION")

    def test_decision_budget_shared(self):
        self.plan.limits["decisions"] = 4
        result = self.run_script()
        self.assertEqual(result["code"], "DECISION_BUDGET")
        self.assertEqual(result["decisions"], 4)

    def test_no_invented_tool_or_pose(self):
        self.script[0]["decision"]["x"] = 10
        self.assertEqual(self.run_script()["code"], "INVALID_DECISION")

    def test_repeated_detection_needs_agreement(self):
        self.plan = load_mission(TASKS/"semantic_inspect.json")
        self.frames = Fixture(self.plan, SAMPLES/"inspect.frames.json")
        self.script = read(SAMPLES/"inspect.script.json")
        self.assertEqual(self.run_script()["results"]["count"]["value"], 2)
        self.script[-1]["decision"]["refs"] = ["e1", "e2"]
        self.assertEqual(self.run_script()["status"], "incomplete")

    def test_failed_sequence_no_retry(self):
        self.plan = load_mission(TASKS/"semantic_sequence.json")
        self.frames = Fixture(self.plan, SAMPLES/"sequence.frames.json")
        self.frames.data["inspection_once"][0].update(phase="failed", code="RESULT_TIMEOUT", completed=0)
        self.script = read(SAMPLES/"sequence.script.json")*2
        result = self.run_script()
        self.assertEqual((result["code"], result["calls"]), ("RESULT_TIMEOUT", 1))
        self.assertFalse(result["results"])

    def test_duplicate_decision_key(self):
        with self.assertRaises(ValueError):
            decode('{"tool":"stop","tool":"observe"}')


if __name__ == "__main__":
    unittest.main()
