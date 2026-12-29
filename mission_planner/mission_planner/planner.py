"""Depth-first, as-needed decomposition. The parent owns the ledger and all budgets."""
from dataclasses import asdict
from time import monotonic

from .context import Context, Halt, Task
from .contract import validate
from .decisions import schema_for
from .evaluator import apply_result, check_claim
from .tools import catalog


class Planner:
    def __init__(self, mission, backend, model, journal, memory=None):
        self.state = Context(mission)
        self.backend = backend
        self.model = model
        self.journal = journal
        self.memory = memory or []
        self.last_failure = None

    def run(self):
        state = self.state
        mission = state.mission
        self.journal("start", mission=mission.spec, backend=self.backend.name, limits=mission.limits,
                     plans=mission.plans, models=self.model.names)
        root = self._create(None, mission.spec["objective"], list(mission.outputs))
        code, message = "COMPLETED", ""
        try:
            self._solve(root)
            state.remaining()
        except Halt as exc:
            code, message = exc.code, str(exc)
        except Exception as exc:
            code, message = "EXECUTION_ERROR", f"{type(exc).__name__}: {str(exc)[:400]}"
        ok = code == "COMPLETED" and set(state.results) == set(mission.outputs) and root.status == "done"
        if not ok:
            for node in state.nodes:
                if node.status in ("running", "waiting"):
                    node.status = "blocked"
                elif node.status == "pending":
                    node.status = "skipped"
        result = dict(status="succeeded" if ok else "incomplete", code=code, message=message,
                      results=state.results, missing=state.pending(root), tree=[asdict(n) for n in state.nodes],
                      decisions=state.decisions, calls=sum(state.usage.values()),
                      elapsed_ms=round((monotonic()-state.start)*1000))
        if self.last_failure is not None:
            result["failed_skill"] = self.last_failure
        self.journal("finish", **result)
        return result

    def _create(self, parent, objective, outputs):
        nodes = self.state.nodes
        task = Task(f"n{len(nodes)+1}", parent.id if parent else "", parent.depth+1 if parent else 0,
                    objective, outputs, status="pending")
        nodes.append(task)
        self.journal("node", **asdict(task))
        return task

    def _ask(self, node, role, reason=None):
        state = self.state
        if state.decisions >= state.mission.limits["decisions"]:
            raise Halt("DECISION_BUDGET", "decision limit reached")
        tools = catalog(state, node)
        schema = schema_for(state, node, tools, role)
        context = state.snapshot(node)
        context["skills"] = tools
        if reason:
            context["decomposition_reason"] = reason
        if self.memory:
            context["examples"] = self.memory
        if len(schema["properties"]["decision"]["anyOf"]) == 1:
            raise Halt("NO_PROGRESS", "no tool or admissible result remains")
        state.decisions += 1
        self.journal("request", node=node.id, role=role, context=context, schema=schema)
        start = monotonic()
        timeout = min(state.mission.limits["model_seconds"], state.remaining())
        answer = self.model.decide(role, context, schema, timeout)
        elapsed = monotonic()-start
        state.remaining()
        if elapsed >= timeout:
            raise Halt("MODEL_TIMEOUT", role)
        try:
            validate({"decision": answer}, schema)
        except ValueError as exc:
            # Keep rejected replies replayable without turning them into demonstration data.
            self.journal("rejected", node=node.id, role=role, decision=answer)
            raise Halt("INVALID_DECISION", str(exc)) from exc
        self.journal("decision", node=node.id, role=role, decision=answer, elapsed_ms=round(elapsed*1000))
        if answer["tool"] == "stop":
            raise Halt("STOPPED", answer["reason"])
        return answer

    def _solve(self, node):
        state = self.state
        node.status = "running"
        while state.pending(node) or (not node.outputs and not node.note):
            decision = self._ask(node, "executor")
            tool = decision["tool"]
            if tool == "decompose":
                self._split(node, decision["reason"])
            elif tool in ("observe", "execute_once"):
                self._invoke(node, decision["skill"])
            elif tool == "submit":
                key = decision["output"]
                claim = check_claim(state, state.mission.outputs[key], decision)
                state.results[key] = claim
                self.journal("accepted", node=node.id, output=key, claim=claim)
            elif tool == "note":
                claim = check_claim(state, {}, decision)
                node.note = {"objective": node.objective, **claim}
                self.journal("note", node=node.id, claim=claim)
        node.status = "done"
        self.journal("done", node=node.id)

    def _split(self, node, reason):
        # All children are reserved before descent. No sibling can consume another's slot.
        state = self.state
        plan = self._ask(node, "planner", reason)
        children = plan["children"]
        assigned = [key for item in children for key in item["outputs"]]
        if sorted(assigned) != sorted(state.pending(node)):
            raise Halt("INVALID_PARTITION", "assign each pending field exactly once")
        if not children[-1]["outputs"]:
            raise Halt("INVALID_PARTITION", "a supporting investigation must precede the final answer")
        if len({c["objective"].strip() for c in children}) != len(children):
            raise Halt("INVALID_PARTITION", "repeated child objective")
        node.status = "waiting"
        tasks = [self._create(node, c["objective"], c["outputs"]) for c in children]
        for task in tasks:
            self._solve(task)
        if state.pending(node):
            raise Halt("INCOMPLETE_CHILDREN", node.id)

    def _invoke(self, node, skill):
        state = self.state
        index = state.usage.get(skill, 0)
        # Reserve before dispatch. Even a missing receipt must never cause a retry.
        state.usage[skill] = index + 1
        self.journal("dispatch", node=node.id, skill=skill, index=index)
        result = self.backend.call(skill, index, node.id, state.remaining())
        self.journal("receipt", node=node.id, skill=skill, result=result)
        # Preserve confirmed side effects if a result arrives after the deadline.
        try:
            feedback = apply_result(state, node, skill, result)
        except Halt:
            self.last_failure = {"skill": skill, "receipt": result}
            raise
        state.feedback.append(feedback)
        self.journal("feedback", node=node.id, **feedback)
        state.remaining()
