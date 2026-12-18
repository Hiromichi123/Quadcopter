"""Structural acceptance rules are independent of model prompts and task depth."""
from .context import Halt


def refs_for(state, output):
    sources = output.get("sources", [])
    # Sources are a minimum coverage requirement. Additional observations may clarify them.
    allowed = state.evidence
    if len(allowed) < output.get("min_evidence", 1):
        return []
    if not set(sources).issubset({v["source"] for v in allowed.values()}):
        return []
    if "agree_on" in output:
        # The submit tool is unavailable until a consistent subset can be cited.
        groups = {}
        for key, item in allowed.items():
            value = item["data"].get(output["agree_on"])
            if type(value) is int and 0 <= value <= 1000000:
                groups.setdefault(value, []).append(key)
        return [key for group in groups.values()
                if len(group) >= output.get("min_evidence", 1) and
                set(sources).issubset({allowed[r]["source"] for r in group})
                for key in group]
    return list(allowed)


def check_claim(state, output, decision):
    refs = decision["refs"]
    if len(set(refs)) != len(refs) or not set(refs).issubset(refs_for(state, output)):
        raise Halt("INVALID_EVIDENCE", "duplicate or unknown observation")
    sources = {state.evidence[ref]["source"] for ref in refs}
    if len(refs) < output.get("min_evidence", 1) or not set(output.get("sources", [])).issubset(sources):
        raise Halt("INVALID_EVIDENCE", "required evidence missing")
    if output.get("type") == "count" and type(decision["value"]) is not int:
        raise Halt("INVALID_COUNT", "expected integer literal")
    if "agree_on" in output and any(
            state.evidence[ref]["data"][output["agree_on"]] != decision["value"] for ref in refs):
        raise Halt("EVIDENCE_CONFLICT", "reported count disagrees with a cited observation")
    return {"value": decision["value"], "refs": refs}


def apply_result(state, node, skill, result):
    sequence = "sequence" in state.mission.skills[skill]
    if result.get("phase") == "unavailable" and not sequence:
        state.exhausted.add(skill)
        return {"skill": skill, "code": result.get("code", "NO_DATA")}
    if result.get("phase") != "succeeded":
        raise Halt(result.get("code", "SKILL_FAILED"), f"{skill}: execution not confirmed")
    if sequence:
        if (result.get("code") != "MISSION_COMPLETED" or result.get("completed") !=
                len(state.mission.plans[skill]["steps"]) or result.get("total") != result["completed"]):
            raise Halt("INVALID_RECEIPT", "incomplete device sequence")
        output = next(k for k in state.pending(node) if state.mission.outputs[k]["type"] == "receipt")
        state.results[output] = {"source": skill, "receipt": result}
        return {"skill": skill, "code": "SEQUENCE_CONFIRMED"}
    observation = result.get("observation")
    if not isinstance(observation, dict) or not observation:
        raise Halt("MISSING_OBSERVATION", skill)
    if "stamp_ns" in observation:
        stamp = observation["stamp_ns"]
        if type(stamp) is not int or stamp <= 0:
            raise Halt("INVALID_TIMESTAMP", skill)
        for item in state.evidence.values():
            previous = item["data"]
            if previous.get("frame") == observation.get("frame") and stamp <= previous.get("stamp_ns", -1):
                raise Halt("STALE_OBSERVATION", skill)
    ref = f"e{len(state.evidence)+1}"
    state.evidence[ref] = {"source": skill, "data": observation}
    return {"skill": skill, "code": "OBSERVED", "ref": ref}
