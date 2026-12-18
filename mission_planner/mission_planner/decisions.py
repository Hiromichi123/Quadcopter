"""Generate the smallest legal action set for the current node and its evidence."""
from .contract import array, bounded, obj, text
from .evaluator import refs_for


def action(name, **fields):
    return obj({"tool": {"type": "string", "enum": [name]}, **fields})


def choices(items):
    return {"type": "string", "enum": list(items)}


def schema_for(state, node, tools, role):
    pending = state.pending(node)
    options = []
    room = state.mission.limits["nodes"] - len(state.nodes)
    if role == "planner":
        child = obj({"objective": text(), "outputs": array(choices(pending), len(pending), 0)})
        options.append(action("split", children=array(child, min(room, 8), 2)))
    else:
        for kind in ("observe", "execute_once"):
            available = [name for name, spec in tools.items() if spec["type"] == kind]
            if available:
                options.append(action(kind, skill=choices(available)))
        if not node.outputs and state.evidence:
            options.append(action("note", value=text(), refs=array(choices(state.evidence), 16)))
        types = {"count": bounded(1000000, 0), "text": text(1024), "boolean": {"type": "boolean"}}
        for key in pending:
            output = state.mission.outputs[key]
            refs = refs_for(state, output)
            if output["type"] != "receipt" and refs:
                minimum = max(output.get("min_evidence", 1), len(output.get("sources", [])))
                value = types[output["type"]]
                if "agree_on" in output:
                    counts = {state.evidence[r]["data"][output["agree_on"]] for r in refs}
                    value = {"type": "integer", "enum": sorted(counts)}
                options.append(action("submit", output=choices([key]), value=value,
                                      refs=array(choices(refs), 16, minimum)))
        if pending and room >= 2 and node.depth < state.mission.limits["depth"]:
            options.append(action("decompose", reason=text()))
    options.append(action("stop", reason=text()))
    return obj({"decision": {"anyOf": options}})
