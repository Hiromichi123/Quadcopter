"""Offline tests for the schema boundary, replay and bounded memory."""
import io
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from jsonschema import ValidationError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from mission_agent import decide, experience, replay, validator


class AgentTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)
        self.ctx = {"goal": {"color": "yellow"}, "reason": "TARGET_AMBIGUOUS"}
        self.schema = {"oneOf": [{
            "type": "object", "required": ["tool", "target_id"], "additionalProperties": False,
            "properties": {"target_id": {"enum": [1, 2]}, "tool": {"enum": ["select_target"]}}
        }]}
        self.choice = {"tool": "select_target", "target_id": 2}
        self.request = SimpleNamespace(context_json=json.dumps(self.ctx),
                                       schema_json=json.dumps(self.schema), timeout_ms=500)

    @patch("mission_agent.urlopen")
    def test_constrained_request_and_untrusted_output(self, post):
        def ask(text):
            response = {"choices": [{"message": {"content": text}, "finish_reason": "stop"}]}
            post.return_value = io.BytesIO(json.dumps(response).encode())
            return decide("http://localhost/test", "fixture", self.folder, self.request)
        self.assertEqual(json.loads(ask(json.dumps(self.choice))), self.choice)
        payload = json.loads(post.call_args.args[0].data)
        self.assertEqual(payload["response_format"]["json_schema"]["schema"], self.schema)
        self.assertTrue(payload["response_format"]["json_schema"]["strict"])
        with self.assertRaises(ValidationError):
            ask('{"tool":"select_target","target_id":9}')
        with self.assertRaises(ValueError):
            ask('{"tool":"select_target","target_id":9,"target_id":1}')
        with self.assertRaises(ValueError):
            validator({"$ref": "file:///example"})

    def test_replay_and_memory(self):
        events = []
        for i, code in enumerate(["MISSION_STARTED", "TARGET_AMBIGUOUS", "TARGET_SELECTED",
                                  "STEP_COMPLETED", "MISSION_COMPLETED"]):
            events.append(dict(code=code, version=1, sequence=i+1, elapsed_ms=i, run_id="run",
                               phase="succeeded" if i == 4 else "executing", needs_decision=i == 1,
                               completed=int(i >= 3), total=1, details={}))
        events[1]["details"] = dict(context=self.ctx, schema=self.schema, request_id="run/2")
        events[2]["details"] = dict(decision=self.choice, request_id="run/2")

        def save(name):
            path = self.folder / (name + ".jsonl")
            path.write_text("".join(json.dumps(e) + "\n" for e in events))
            return path
        for i in range(5):
            self.assertEqual(replay(save(str(i))), events)
        self.assertEqual(experience(self.folder, self.ctx),
                         [{"result": "succeeded", "tool": "select_target"}] * 3)
        self.assertFalse(experience(self.folder, dict(self.ctx, goal={"color": "blue"})))
        self.choice["target_id"] = 5
        with self.assertRaises(ValidationError):
            replay(save("bad"))
        events[2]["details"]["request_id"] = "other"
        with self.assertRaises(ValueError):
            replay(save("stale"))
        events[1]["sequence"] = 0
        with self.assertRaises(ValueError):
            replay(save("gap"))


if __name__ == "__main__":
    unittest.main()
