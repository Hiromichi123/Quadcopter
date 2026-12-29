"""Immutable mission inputs. Model responses never supply a path, pose or v1 step."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

from jsonschema import Draft7Validator


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate key: {key}")
        result[key] = value
    return result


def _finite(token):
    value = float(token)
    if not math.isfinite(value):
        raise ValueError("non-finite number")
    return value


def decode(raw):
    return json.loads(raw, object_pairs_hook=_unique, parse_float=_finite, parse_constant=_finite)


def read(path, limit=1_000_000):
    with Path(path).open("rb") as stream:
        data = stream.read(limit + 1)
    if len(data) > limit:
        raise ValueError(f"input too large: {path}")
    return decode(data)


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def validate(data, schema):
    error = next(Draft7Validator(schema).iter_errors(data), None)
    if error:
        path = ".".join(map(str, error.absolute_path))
        raise ValueError(f"{path or 'root'}: {error.message[:300]}")


def obj(required, optional=None):
    return {"type": "object", "additionalProperties": False,
            "properties": {**required, **(optional or {})}, "required": list(required)}


def text(size=512):
    return {"type": "string", "minLength": 1, "maxLength": size, "pattern": r"\S"}


def bounded(n, low=1):
    return {"type": "integer", "minimum": low, "maximum": n}


def array(item, n=16, low=1):
    return {"type": "array", "items": item, "minItems": low, "maxItems": n}


def named(item, n=32):
    return {"type": "object", "propertyNames": NAME, "additionalProperties": item,
            "minProperties": 1, "maxProperties": n}


NAME = {"type": "string", "pattern": "^[a-zA-Z][a-zA-Z0-9_-]{0,47}$"}
LIMITS = {"depth": 3, "nodes": 16, "decisions": 24, "calls": 12, "seconds": 120,
          "model_seconds": 20}
SKILL = {"oneOf": [
    obj({"description": text(), "sim_view": text(), "stage": bounded(16)}),
    obj({"description": text(), "inspect": text()}, {"limit": bounded(32)}),
    obj({"description": text(), "sequence": text()}),
    obj({"description": text(), "feed": {"const": True}}, {"limit": bounded(32)}),
    obj({"description": text(), "pose": obj({k: {"type": "number"} for k in ("x", "y", "z", "yaw")})},
        {"limit": bounded(32)}),
]}
OUTPUT = obj({"description": text(), "type": {"enum": ["count", "text", "boolean", "receipt"]}},
             {"sources": {**array(NAME), "uniqueItems": True}, "min_evidence": bounded(16),
              "agree_on": NAME})
MISSION = obj({
    "version": {"const": 2}, "id": NAME, "objective": text(2048),
    "skills": named(SKILL), "outputs": named(OUTPUT, 16),
}, {
    "requirements": array(text()), "hints": array(text()),
    "budget": obj({}, {"depth": bounded(6, 0), "nodes": bounded(64), "decisions": bounded(128),
                       "calls": bounded(64), "seconds": bounded(3600), "model_seconds": bounded(120)}),
})


@dataclass(frozen=True)
class Mission:
    spec: dict
    plans: dict
    limits: dict

    @property
    def skills(self):
        return self.spec["skills"]

    @property
    def outputs(self):
        return self.spec["outputs"]


def load_mission(path):
    path = Path(path).resolve()
    spec = read(path)
    validate(spec, MISSION)
    if type(spec["version"]) is not int:
        raise ValueError("version must be an integer")
    limits = {**LIMITS, **spec.get("budget", {})}
    if any(type(n) is not int for n in limits.values()):
        raise ValueError("budgets require integer literals")
    plans = {}
    skills = spec["skills"]
    sequences = set()
    for name, skill in skills.items():
        if type(skill.get("limit", 1)) is not int:
            raise ValueError("skill limit must be an integer")
        if "pose" in skill or "feed" in skill:
            continue
        location = (path.parent / skill.get("inspect", skill.get("sim_view", skill.get("sequence")))).resolve()
        if not location.is_relative_to(path.parent) or location.suffix != ".json":
            raise ValueError(f"{name}: choose a v1 file inside the mission directory")
        plan = read(location)
        if (not isinstance(plan, dict) or type(plan.get("version")) is not int or plan["version"] != 1 or
                plan.get("platform") != "aircraft" or not isinstance(plan.get("steps"), list)
                or not plan["steps"] or not isinstance(plan.get("task_id"), str)):
            raise ValueError(f"{name}: expected v1 aircraft JSON")
        if "sim_view" in skill:
            steps = plan["steps"]
            if type(skill["stage"]) is not int or not all(isinstance(s, dict) for s in steps):
                raise ValueError(f"{name}: invalid simulation stage")
            actions = [s.get("action") for s in steps]
            expected = (["takeoff"] if skill["stage"] == 1 else []) + ["go_to_target", "vision"]
            if actions != expected or steps[-1].get("operation") != "inspect":
                raise ValueError(f"{name}: simulation views require a waypoint and a final inspection")
        elif "inspect" in skill:
            step = plan["steps"][0]
            if (len(plan["steps"]) != 1 or not isinstance(step, dict)
                    or step.get("action") != "vision" or step.get("operation") != "inspect"):
                raise ValueError(f"{name}: only a single vision/inspect is repeatable")
        else:
            sequences.add(name)
        plans[name] = plan  # Snapshot once, then C++ validates exactly this content.
    if len(sequences) > 1:
        raise ValueError("put ordered device actions together in a single v1 sequence")
    stages = {s["stage"] for s in skills.values() if "sim_view" in s}
    if stages:
        if (stages != set(range(1, max(stages)+1)) or len(sequences) != 1 or
                any("sim_view" not in s and "sequence" not in s for s in skills.values())):
            raise ValueError("simulation requires consecutive view stages and one return sequence")
        end = plans[next(iter(sequences))]["steps"]
        if [step.get("action") if isinstance(step, dict) else None for step in end] != ["go_to_target","land"]:
            raise ValueError("simulation must return and land")
        if limits["calls"] < len(stages)+1 or limits["depth"] != 0:
            raise ValueError("simulation needs calls for each stage plus landing and depth=0")
        if not any(o["type"] != "receipt" for o in spec["outputs"].values()):
            raise ValueError("simulation requires an observation output")
    receipts = []
    for key, output in spec["outputs"].items():
        sources = output.get("sources", [])
        if not set(sources).issubset(skills):
            raise ValueError(f"{key}: unknown source")
        count = output.get("min_evidence", 1)
        if type(count) is not int or count > limits["calls"]:
            raise ValueError(f"{key}: invalid evidence budget")
        if "agree_on" in output and output["type"] != "count":
            raise ValueError("agree_on requires a count output")
        if output["type"] == "receipt":
            if len(sources) != 1 or sources[0] not in sequences or count != 1:
                raise ValueError("receipt requires exactly one sequence")
            receipts.extend(sources)
        elif sequences.intersection(sources):
            raise ValueError("device receipts cannot prove semantic observations")
        else:
            if stages and (count != len(stages) or len({skills[k]["stage"] for k in sources}) != len(sources)):
                raise ValueError("simulation output requires one observation per stage")
            views = set(skills) - sequences
            if not views or len(sources) > limits["calls"] or count > min(
                    16, sum(skills[k].get("limit", 1) for k in views)):
                raise ValueError(f"{key}: insufficient observation capacity")
    if sorted(receipts) != sorted(sequences):
        raise ValueError("each sequence requires one receipt output")
    return Mission(spec, plans, limits)
