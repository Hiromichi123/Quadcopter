"""Append-only runs, offline replay, reviewed memory and imitation-data export."""
from copy import deepcopy
from pathlib import Path
from time import monotonic

from .contract import Mission, decode, encode, read, validate, MISSION, obj, text, array
from .models import PROMPTS


class Journal:
    def __init__(self, stream):
        self.stream = stream
        self.start = monotonic()
        self.seq = 0

    def __call__(self, event, **data):
        self.seq += 1
        record = dict(seq=self.seq, ms=round((monotonic()-self.start)*1000), event=event, data=data)
        self.stream.write(encode(record) + "\n")
        self.stream.flush()


def history(path):
    events = []
    with Path(path).open(encoding="utf8") as stream:
        for line in stream:
            event = decode(line)
            if (event["seq"] != len(events)+1 or
                    (events and (events[-1]["ms"] > event["ms"] or events[-1]["event"] == "finish"))):
                raise ValueError("invalid event order")
            events.append(event)
    if not events or events[0]["event"] != "start" or events[-1]["event"] != "finish":
        raise ValueError("truncated planner trace")
    return events


class Recorded:
    """Return recorded decisions and receipts, with no model, ROS, image or network access."""
    def __init__(self, events):
        self.events = iter(events)
        self.names = events[0]["data"]["models"]
        self.name = events[0]["data"]["backend"]
        self.next = None

    def __call__(self, event, **data):
        self.next = next(self.events, None)
        if not self.next or event != self.next["event"]:
            raise ValueError(f"replay diverged at {event}")
        expected = deepcopy(self.next["data"])
        actual = deepcopy(data)
        if event == "request":
            for item in (expected, actual):
                item["context"]["remaining"].pop("seconds")
        if event in ("decision", "finish"):
            for item in (expected, actual):
                item.pop("elapsed_ms")
        if expected != actual:
            raise ValueError(f"replay data mismatch at {event}")

    def _peek(self, kind):
        import itertools
        record = next(self.events, None)
        if not record or record["event"] not in kind:
            raise ValueError(f"missing {kind}")
        self.events = itertools.chain([record], self.events)
        return record["data"]

    def decide(self, role, context, schema, timeout):
        return self._peek(("decision", "rejected"))["decision"]

    def call(self, skill, index, node, remaining):
        return self._peek(("receipt",))["result"]


def replay(events):
    from .planner import Planner

    data = events[0]["data"]
    validate(data["mission"], MISSION)
    mission = Mission(data["mission"], data["plans"], data["limits"])
    memory = next((e["data"]["context"].get("examples") for e in events if e["event"] == "request"), None)
    recorded = Recorded(events)
    result = Planner(mission, recorded, recorded, recorded, memory).run()
    if next(recorded.events, None) is not None:
        raise ValueError("unconsumed events")
    return result


def score(result, expected):
    if not isinstance(expected, dict) or not expected:
        raise ValueError("truth file should contain expected output values")
    fields = {}
    for key, truth in expected.items():
        value = result["results"].get(key, {}).get("value")
        fields[key] = value is not None and type(value) is type(truth) and value == truth
    return {"correct": sum(fields.values()), "total": len(fields), "fields": fields}


def memory_for(path, mission):
    if not path:
        return []
    items = read(path)
    if not isinstance(items, list):
        raise ValueError("expected an array of reviewed memories")
    for item in items:
        validate(item, obj({"kind": {"enum": ["workflow", "subtask", "tool"]},
                            "condition": text(), "guidance": text(), "skills": array(text(48), 32, 0)}))
    return [i for i in items if set(i["skills"]).issubset(mission.skills)][:6]


def export(events, folder):
    """Create proposals for review, never automatically inject or train on them."""
    folder.mkdir(parents=True, exist_ok=False)
    start, final = events[0]["data"], events[-1]["data"]
    skills = set()
    actions, notes, pairs = [], [], []
    for e in events:
        data = e["data"]
        if e["event"] == "request":
            request = data
        elif e["event"] == "decision":
            decision = data["decision"]
            tool = decision["tool"]
            if tool == "split":
                notes.extend(c["objective"] for c in decision["children"])
            if "skill" in decision:
                skills.add(decision["skill"])
            actions.append(tool + (" " + decision["skill"] if "skill" in decision else ""))
            pairs.append({"role": request["role"], "model": start["models"][request["role"]],
                          "system": PROMPTS[request["role"]], "context": request["context"],
                          "schema": request["schema"], "response": {"decision": decision},
                          "outcome": final["code"], "reviewed": False})
    drafts = [{"kind": "workflow", "condition": start["mission"]["objective"][:512],
               "skills": sorted(skills), "guidance": " → ".join(actions)[:512]}]
    for note in notes:
        drafts.append({"kind": "subtask", "condition": start["mission"]["objective"][:512],
                       "skills": sorted(skills), "guidance": note})
    for skill in sorted(skills):
        drafts.append({"kind": "tool", "condition": skill, "skills": [skill],
                       "guidance": start["mission"]["skills"][skill]["description"]})
    (folder/"memory.draft.json").write_text(encode(drafts), encoding="utf8")
    (folder/"samples.jsonl").write_text("".join(encode(p)+"\n" for p in pairs), encoding="utf8")
