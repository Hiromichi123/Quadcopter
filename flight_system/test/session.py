"""Offline kinematics for the native adapter. No RPC, ROS graph, or model."""
import json
import math
from pathlib import Path
import unittest

try:
    from _flight import FlightSystem  # CTest build tree
except ImportError:
    from quad_flight import FlightSystem


TASKS = Path(__file__).resolve().parents[2] / "tasks"


class FlightTest(unittest.TestCase):
    def setUp(self):
        self.system = FlightSystem(.85, .55, .30, .38, 1.3, .65)
        self.pose = [4.5, .5, 0., 0.]
        self.v = [0., 0., 0.]
        self.now = 0

    def advance(self):
        self.now += 100_000_000
        done, stable, v = self.system.tick(self.pose, self.v, self.now, self.now)
        self.pose = [x + u * .1 for x, u in zip(self.pose, v)]
        self.v = v[:3]
        return done

    def execute(self, path):
        for step in json.loads(path.read_text())["steps"]:
            kind = step["action"]
            if kind == "vision":
                self.assertEqual(step["operation"], "inspect")
                for _ in range(12):
                    self.assertFalse(self.advance())
                continue
            if kind == "land":
                self.assertLess(math.dist(self.pose[:2], [4.5, .5]), .075)
                self.system.land()
                self.system.confirmed_landed()
                continue
            if kind == "takeoff":
                target = [*self.pose[:2], step["target_altitude"], self.pose[3]]
                self.system.takeoff(target, step["timeout_sec"], self.now)
            else:
                self.assertEqual(kind, "go_to_target")
                target = [step[k] for k in ("x", "y", "z", "yaw")]
                self.system.move(target, step["timeout_sec"], step["stable_time_sec"], self.now)
            for _ in range(250):
                if self.advance():
                    break
            else:
                self.fail("did not converge")
            self.assertLess(math.dist(self.pose, target), .075)
            self.system.maintain(target, 120., self.now)

    def test_static(self):
        self.execute(TASKS / "airsim_2025.json")

    def route(self, mission, direction):
        folder = TASKS / "airsim_agent"
        skills = json.loads((folder / mission).read_text())["skills"]
        for key in ("survey", direction):
            self.execute(folder / skills[key]["sim_view"])
        self.execute(folder / skills["home"]["sequence"])

    def test_east(self):
        self.route("mission.json", "east")

    def test_south(self):
        self.route("north.json", "south")

    def test_lifecycle(self):
        with self.assertRaises(RuntimeError):
            self.system.track([1,0,0,0], 1, 0)
        self.system.takeoff(self.pose, 5, 0)
        with self.assertRaises(RuntimeError):
            self.system.takeoff(self.pose, 5, 0)
        with self.assertRaises(RuntimeError):
            self.system.tick(self.pose, self.v, 0, 600_000_000)
        self.system.abort()
        self.system.confirmed_landed()
        self.system.takeoff(self.pose, 5, 0)
        while not self.advance():
            pass
        self.system.hold(self.pose, .2, self.now)
        while not self.advance():
            pass
        self.system.track([.2,0,0,0], .3, self.now)
        # Track starts immediately. The 300 ms boundary must finish even for float32 goals.
        done, _, v = self.system.tick(self.pose, self.v, self.now, self.now)
        self.assertFalse(done)
        self.assertAlmostEqual(v[0], .2)
        self.assertFalse(self.advance())
        self.assertFalse(self.advance())
        self.assertTrue(self.advance())
        self.assertAlmostEqual(self.pose[0], 4.54)
        self.assertEqual(self.v, [0,0,0])


if __name__ == "__main__":
    unittest.main()
