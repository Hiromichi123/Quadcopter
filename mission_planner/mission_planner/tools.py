"""Skill catalog and adapters. Only trusted mission inputs contain executable parameters."""
import base64
import hashlib
from pathlib import Path
import subprocess
import tempfile
from urllib.request import Request, urlopen

from .context import Halt
from .contract import decode, encode, read


def catalog(state, node):
    tools = {}
    if sum(state.usage.values()) >= state.mission.limits["calls"]:
        return tools
    # A successful inspection advances exactly one stage. Alternatives expire together.
    simulated = any("sim_view" in s for s in state.mission.skills.values())
    for name, skill in state.mission.skills.items():
        if simulated:
            if "sim_view" in skill and skill["stage"] != 1 + len(state.evidence):
                continue
            if "sequence" in skill and any(state.mission.outputs[k]["type"] != "receipt"
                                           for k in state.pending(node)):
                continue
        left = skill.get("limit", 1) - state.usage.get(name, 0)
        if left <= 0 or name in state.exhausted:
            continue
        if "sequence" in skill:
            if not any(state.mission.outputs[k]["type"] == "receipt" for k in state.pending(node)):
                continue
            kind = "execute_once"
        else:
            kind = "observe"
        tools[name] = {"type": kind, "description": skill["description"], "remaining": left}
    return tools


class Fixture:
    """Recorded observations, consumed only on explicit tool calls. No ROS imports."""
    name = "fixture"

    def __init__(self, mission, path):
        self.data = read(path)
        if not isinstance(self.data, dict) or set(self.data) != set(mission.skills):
            raise ValueError("fixture must have one response list for each skill")
        for key, samples in self.data.items():
            if not isinstance(samples, list) or not all(isinstance(s, dict) and s for s in samples):
                raise ValueError(f"{key}: expected a list of observation objects")
            if "sequence" in mission.skills[key] and any("phase" not in s for s in samples):
                raise ValueError("simulated sequence needs phase")

    def call(self, skill, index, node, remaining):
        samples = self.data[skill]
        if index >= len(samples):
            return {"phase": "unavailable", "code": "NO_MORE_SAMPLES"}
        sample = samples[index]
        if "phase" in sample:
            return sample
        return {"phase": "succeeded", "observation": sample}


class Runner:
    """Run a frozen v1 plan with the existing C++ runner, never a model-supplied command."""
    name = "ros"

    def __init__(self, mission, allow_sequence=False, params=None, validate_only=False, *, sim_dir=None):
        from ament_index_python.packages import get_package_prefix

        self.validate_only = validate_only
        self.sim_dir = sim_dir
        simulated = any("sim_view" in s for s in mission.skills.values())
        if not validate_only and simulated != (sim_dir is not None):
            raise ValueError("simulation skills require the dedicated AirSim adapter")
        if mission.skills.keys() != mission.plans.keys():
            raise ValueError("ROS backend only accepts inspect and sequence skills")
        if not validate_only and not allow_sequence and any("sequence" in s for s in mission.skills.values()):
            raise ValueError("device sequences require --allow-sequence")
        self.binary = Path(get_package_prefix("mission_runner")) / "lib/mission_runner/mission_runner"
        self.params = params
        self.mission = mission
        with tempfile.TemporaryDirectory() as folder:
            for plan in mission.plans.values():
                path = Path(folder) / "plan.json"
                path.write_text(encode(plan), encoding="utf-8")
                subprocess.run([self.binary, "--validate", path], check=True, timeout=15,
                               stdout=subprocess.DEVNULL)

    def call(self, skill, index, node, remaining):
        if self.validate_only:
            raise Halt("VALIDATE_ONLY", "validation cannot dispatch commands")
        plan = self.mission.plans[skill]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "plan.json"
            result = Path(folder) / "result.json"
            path.write_text(encode(plan), encoding="utf-8")
            args = [self.binary, "--report", result, path, "--ros-args"]
            if self.sim_dir is not None:
                args += ["-r", "__ns:=/quad_sim", "-p", f"history_dir:={self.sim_dir}"]
            if self.params:
                args += ["--params-file", self.params]
            args += ["-p", f"planner.node_id:={node}", "-p", f"planner.timeout_ms:={max(1,int(remaining*1000))}"]
            # The runner owns cancellation and emergency hold. Never kill/retry a moving
            # device because the outer planner has run out of inference time.
            proc = subprocess.run(args, stdout=subprocess.DEVNULL, check=False)
            if not result.is_file():
                raise Halt("UNKNOWN_EXECUTION", "runner exited without a receipt")
            receipt = read(result)
        if (receipt.get("version") != 1 or receipt.get("parent_node") != node or
                receipt.get("task_id") != plan["task_id"] or receipt.get("total") != len(plan["steps"])):
            raise Halt("INVALID_RECEIPT", "wrong task or node")
        if receipt.get("phase") == "succeeded":
            if (proc.returncode or receipt["completed"] != receipt["total"] or
                    receipt["code"] != "MISSION_COMPLETED"):
                raise Halt("INVALID_RECEIPT", "inconsistent mission result")
        return receipt


class MissionBench:
    """Client for an already initialized local MissionBench episode. Never calls /reset."""
    name = "missionbench"

    def __init__(self, mission, port, images):
        if not all("pose" in s for s in mission.skills.values()):
            raise ValueError("MissionBench requires preset pose skills")
        self.skills = mission.skills
        self.images = images
        self.url = f"http://127.0.0.1:{port}/step"
        self.index = 0

    def call(self, skill, index, node, remaining):
        self.index += 1
        body = {**self.skills[skill]["pose"], "current_idx": self.index, "send_image": True}
        req = Request(self.url, data=encode(body).encode(), headers={"Content-Type": "application/json"})
        with urlopen(req, timeout=min(remaining, 95)) as response:
            result = decode(response.read(16_000_000))
        if result.get("collided") is not False:
            raise Halt("SIM_COLLISION_OR_ERROR", "simulator collision or missing state")
        png = base64.b64decode(result.get("image_base64") or "", validate=True)
        if not png.startswith(b"\x89PNG\r\n\x1a\n"):
            raise Halt("NO_IMAGE", "missing simulator PNG")
        digest = hashlib.sha256(png).hexdigest()
        self.images.pop(digest, None)
        self.images[digest] = png
        if len(self.images) > 3:
            del self.images[next(iter(self.images))]
        return {"phase": "succeeded", "observation": {"image_sha256": digest, "pose": result["pose"]}}
