"""Exercise simulated flight planning without a simulator or ROS."""
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from mission_planner.contract import encode, load_mission, read
from mission_planner.history import Journal, history, replay
from mission_planner.models import Script
from mission_planner.planner import Planner
from mission_planner.tools import Fixture


TASKS = Path(__file__).resolve().parents[2] / "tasks" / "airsim_agent"


class FlightTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.mission = load_mission(TASKS / "mission.json")
        self.actions = [
            {"tool": "observe", "skill": "survey"},
            {"tool": "observe", "skill": "east"},
            {"tool": "submit", "output": "markers", "value": 1, "refs": ["e1", "e2"]},
            {"tool": "execute_once", "skill": "home"},
        ]
        self.frames = {"survey": [{"count": 1}], "east": [{"count": 1}], "south": [{"count": 1}],
                       "home": [{"code": "MISSION_COMPLETED", "phase": "succeeded",
                                 "completed": 2, "total": 2}]}

    def simulate(self):
        actions, frames = self.root / "actions.json", self.root / "frames.json"
        actions.write_text(encode([{"role": "executor", "decision": d} for d in self.actions]))
        frames.write_text(encode(self.frames))
        stream = io.StringIO()
        result = Planner(self.mission, Fixture(self.mission, frames), Script(actions), Journal(stream)).run()
        log = self.root / "flight.jsonl"
        log.write_text(stream.getvalue())
        self.assertEqual(replay(history(log))["results"], result["results"])
        return result

    def test_both_routes(self):
        for name, direction in (("mission", "east"), ("north", "south")):
            self.mission = load_mission(TASKS / (name + ".json"))
            self.actions[1]["skill"] = direction
            result = self.simulate()
            self.assertEqual(result["status"], "succeeded")
            self.assertEqual(result["calls"], 3)

    def test_no_skipping_takeoff(self):
        self.actions.pop(0)
        self.assertEqual(self.simulate()["calls"], 0)

    def test_discard_alternative(self):
        self.actions.insert(2, {"tool": "observe", "skill": "south"})
        self.assertEqual(self.simulate()["code"], "INVALID_DECISION")

    def test_no_early_return_receipt(self):
        self.actions.pop(2)
        self.assertEqual(self.simulate()["code"], "INVALID_DECISION")

    def test_disagreement(self):
        self.frames["east"][0]["count"] = 2
        self.assertFalse(self.simulate()["results"])

    def test_invalid_stage(self):
        spec = read(TASKS / "mission.json")
        spec["skills"]["east"]["stage"] = 1
        for plan in TASKS.glob("*.json"):
            (self.root / plan.name).write_bytes(plan.read_bytes())
        path = self.root / "invalid.json"
        path.write_text(encode(spec))
        with self.assertRaisesRegex(ValueError, "simulation views"):
            load_mission(path)
