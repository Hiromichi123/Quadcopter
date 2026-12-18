"""Decision-time state. Never interpret a previous decision as a sensor measurement."""
from dataclasses import asdict, dataclass, field
from time import monotonic

from .contract import Mission


class Halt(Exception):
    def __init__(self, code, message):
        self.code = code
        super().__init__(message)


@dataclass
class Task:
    id: str
    parent: str
    depth: int
    objective: str
    outputs: list
    status: str = "running"
    note: dict = field(default_factory=dict)


@dataclass
class Context:
    mission: Mission
    nodes: list = field(default_factory=list)
    results: dict = field(default_factory=dict)
    evidence: dict = field(default_factory=dict)
    usage: dict = field(default_factory=dict)
    exhausted: set = field(default_factory=set)
    feedback: list = field(default_factory=list)
    decisions: int = 0
    start: float = field(default_factory=monotonic)

    def remaining(self):
        secs = self.mission.limits["seconds"] - (monotonic() - self.start)
        if secs <= 0:
            raise Halt("TIMEOUT", "mission deadline exceeded")
        return secs

    def pending(self, node):
        return [name for name in node.outputs if name not in self.results]

    def snapshot(self, node):
        budget = self.mission.limits
        return {
            "mission": self.mission.spec["objective"],
            "requirements": self.mission.spec.get("requirements", []),
            "hints": self.mission.spec.get("hints", []),
            "node": asdict(node),
            "remaining_outputs": {k: self.mission.outputs[k] for k in self.pending(node)},
            "results": self.results, "observations": self.evidence,
            "notes": [n.note for n in self.nodes if n.note],
            "feedback": self.feedback[-6:],
            "remaining": {"seconds": round(self.remaining(), 2), "nodes": budget["nodes"]-len(self.nodes),
                          "depth": budget["depth"]-node.depth, "decisions": budget["decisions"]-self.decisions,
                          "calls": budget["calls"]-sum(self.usage.values())},
        }
