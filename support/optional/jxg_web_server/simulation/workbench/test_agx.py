"""Offline workbench tests, without SSH, Docker, or physical devices."""

import fcntl
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

if __package__:
    from . import agx, runtime
else:
    import agx
    import runtime


class WorkbenchTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / "flight").mkdir()
        art = patch.object(runtime, "ART", self.root)
        art.start()
        self.addCleanup(art.stop)
        with patch("threading.Thread.start"):
            self.app = runtime.Runtime()
        self.peer = self.app.edge
        self.peer.wanted = True
        self.peer.seen = time.monotonic()
        self.peer.data = dict(model="30b", ready=True, slot={}, processes=[], stats={})
        self.app.profile = "edge"
        self.app.rpc = Mock(return_value={"choices": [{"message": {"content": "ok"}}]})

    def command(self, action, value=None):
        return self.app.edge_control(
            dict(action=action, value=value, profile=self.app.profile, target="30b")
        )

    def test_prefer_resident_without_reloading(self):
        self.assertEqual(
            self.peer.status()["recommendation"], dict(model="30b", reason="resident")
        )
        with patch.object(self.peer, "run") as run:
            self.assertEqual(
                self.app.edge_control(
                    dict(
                        action="model",
                        value="auto",
                        target="30b",
                        profile="edge",
                        expected="30b",
                    )
                )["reused"],
                "30b",
            )
            run.assert_not_called()

    def test_loading_blocks_replacement(self):
        self.peer.data.update(ready=False)
        self.assertEqual(self.peer.status()["recommendation"]["reason"], "loading")
        with self.assertRaises(ValueError):
            self.command("model", "8b")
        with self.assertRaises(ValueError):
            self.command("sitl")

    def test_idle_selection(self):
        peer = dict(connected=True, available_models=["8b", "30b"])
        for available, model in [
            (22528, "30b"),
            (22527, "8b"),
            (13312, "8b"),
            (13311, None),
        ]:
            peer["stats"] = dict(available=available)
            self.assertEqual(agx.recommendation(peer).get("model"), model)
        peer["stats"]["available"] = 30000
        peer.update(available_models=["8b"])
        self.assertEqual(agx.recommendation(peer)["model"], "8b")
        for change in (
            dict(processes=["edge.py"]),
            dict(job=dict(running=True)),
            dict(slot=dict(is_processing=True)),
            dict(conflict=True),
        ):
            self.assertEqual(agx.recommendation(dict(peer, **change))["reason"], "busy")

    def test_reject_new_suggestion(self):
        self.peer.data.update(
            model=None,
            ready=False,
            available_models=["8b", "30b"],
            stats=dict(available=24000),
        )
        body = dict(
            action="model", value="auto", profile="edge", target="edge", expected="8b"
        )
        with patch.object(self.peer, "run") as run:
            with self.assertRaises(ValueError):
                self.app.edge_control(body)
            run.assert_not_called()
            self.app.edge_control(dict(body, expected="30b"))
            args = run.call_args.args
            args[2].close()
            self.assertEqual(args[:2], ("model", "30b"))

    def test_bind_policy_at_dispatch(self):
        body = dict(action="sitl", target="30b", profile="edge")
        with patch.object(self.peer, "run") as run:
            with self.assertRaises(ValueError):
                self.app.edge_control(dict(body, policy="custom"))
            for policy in (None, "adaptive"):
                self.app.edge_control(dict(body, policy=policy) if policy else body)
                args = run.call_args.args
                args[2].close()
                self.assertEqual((args[1], args[3]), ("30b", policy or "agent"))

    def test_lost_remote_never_falls_back(self):
        self.peer.seen -= 6
        self.assertNotIn("stats", self.peer.status())
        self.assertFalse(self.app.route()["online"])
        with self.assertRaises(ValueError):
            self.app.infer("test", "x", "gazebo", "30b")
        self.app.rpc.assert_not_called()
        self.assertFalse(self.app.busy)

    def test_read_only_bench(self):
        self.command("profile", "bench")
        for action in ("model", "sitl", "static"):
            with self.assertRaises(ValueError):
                self.command(action, "8b")
        with self.assertRaises(ValueError):
            self.app.control(dict(profile="bench", action="launch", scene="flight"))
        with self.assertRaises(ValueError):
            self.app.infer("x", "jpeg", "gazebo", "30b")

    def test_no_unregistered_control(self):
        for action, value in (
            ("shell", "date"),
            ("model", "other"),
            ("profile", "real"),
            ("doctor", None),
        ):
            with self.assertRaises(ValueError):
                self.command(action, value)
        with self.assertRaises(ValueError):
            self.app.edge_control(dict(profile="local", action="disconnect"))

    def test_job_lock_and_pinned_relay(self):
        with self.assertRaises(ValueError):
            self.app.agent_chat("30b", {})
        with (self.root / "flight/lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            with self.assertRaises(ValueError):
                self.command("profile", "local")
            with self.assertRaises(ValueError):
                self.command("model", "8b")
            with self.assertRaises(ValueError):
                self.app.agent_chat("8b", {})
            self.app.agent_chat("30b", {})
            self.app.rpc.assert_called_once_with("chat 30b", 105, {})
        self.assertFalse(self.app.busy)

    def test_frame_routed_and_failure_releases_lock(self):
        self.app.rpc.side_effect = TimeoutError
        with self.assertRaises(TimeoutError):
            self.app.infer("test", "jpeg", "airsim", "30b")
        self.app.rpc.side_effect = None
        response = self.app.infer("test", "jpeg", "airsim", "30b")
        self.assertEqual(response["target"], "30b")
        self.assertEqual(self.app.rpc.call_args.args[0], "chat 30b")
        self.command("profile", "local")
        self.assertEqual(self.app.route()["target"], "local")
        self.assertFalse(self.app.route()["online"])
        self.assertFalse(self.app.analysis)

    def test_partial_and_expired_ground_samples(self):
        path = self.root / "ground.jsonl"
        path.write_text(json.dumps(dict(wall=time.time(), xyz=[1, 2, 3])) + '\n{"x":')
        self.assertEqual(agx.ground(self.root)["frame"]["xyz"], [1, 2, 3])
        path.write_text(json.dumps(dict(wall=time.time() - 4)))
        self.assertIsNone(agx.ground(self.root)["frame"])

    def test_timing_uses_delivery_tick_only_after_completion(self):
        name = "wb-sitl-" + "2" * 19
        folder = self.root / "edge-h25" / name
        folder.mkdir(parents=True)
        self.peer.data["run"] = dict(id=name)
        samples = [
            dict(phase="takeoff", ms=70),
            dict(phase="scan", ms=2, camera=True, image_sent=False),
            dict(phase="scan", ms=11, image_sent=True),
            dict(phase="scan", ms=50, camera=True),
            dict(phase="auto_land"),
        ]
        path = folder / "ground.jsonl"
        path.write_text("".join(json.dumps(v) + "\n" for v in samples))
        self.assertNotIn("timing", self.peer.status())
        self.peer.data["run"]["result"] = dict(status="succeeded")
        self.assertEqual(
            self.peer.status()["timing"],
            dict(cycles=3, p99_ms=49.22, over_40_ms=1, frames=2, image_p50_ms=30.5),
        )
        path.write_text("invalid")
        self.assertNotIn("timing", self.peer.status())

    def test_only_known_run_can_supply_grid(self):
        self.peer.data["run"] = dict(id="../flight")
        self.assertNotIn("grid", self.peer.status())
        name = "wb-sitl-" + "1" * 19
        folder = self.root / "edge-h25" / name
        folder.mkdir(parents=True)
        (folder / "grid.png").touch()
        self.peer.data["run"]["id"] = name
        self.assertTrue(self.peer.status()["grid"])
        self.assertNotIn("ground", self.peer.status())


if __name__ == "__main__":
    unittest.main()
