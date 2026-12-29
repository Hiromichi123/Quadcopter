"""H25 policy. Decisions still go through Planner, its live schema, and its evidence ledger."""

import math
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from time import monotonic

from mission_planner.context import Halt
from mission_planner.contract import read, validate
from vision import SPECIES


@dataclass(frozen=True)
class Settings:
    task: str
    review_calls: int
    review_seconds: float
    per_review_seconds: float
    confidence_floor: float
    border_margin_m: float
    confirm_radius_m: float
    aim_radius_m: float
    aim_hold_s: float
    aim_timeout_s: float

    def __post_init__(self):
        if not (
            self.task == "H25Survey"
            and type(self.review_calls) is int
            and 0 <= self.review_calls <= 12
            and 0 <= self.review_seconds <= 60
            and 0 < self.per_review_seconds <= 15
            and 0 < self.confidence_floor < 1
            and 0 <= self.border_margin_m < 0.25
            and 0 < self.confirm_radius_m <= 0.1
            and 0.004 <= self.aim_radius_m <= 0.02
            and 0.08 <= self.aim_hold_s <= 0.4
            and 2 <= self.aim_timeout_s <= 5
        ):
            raise ValueError("Invalid H25 scheduling limits")


def confirm(first, second, radius):
    """Match each detection at most once, preferring closer candidates."""
    edges = []
    for item in second:
        pairs = []
        for i, ref in enumerate(first):
            dist = math.hypot(ref["x"] - item["x"], ref["y"] - item["y"])
            if ref["name"] == item["name"] and dist < radius:
                pairs.append((dist, i))
        edges.append(sorted(pairs))
    pairs = {}

    def match(j, seen):
        for _, i in edges[j]:
            if i in seen:
                continue
            seen.add(i)
            if i not in pairs or match(pairs[i], seen):
                pairs[i] = j
                return True
        return False

    for j in range(len(second)):
        match(j, set())
    return [second[j] for j in sorted(pairs.values())]


def evidence_total(obs, cells):
    if (
        len(cells) != 60
        or type(obs.get("coverage")) is not int
        or obs["coverage"] != len(cells)
        or not isinstance(obs.get("by_cell"), dict)
        or not isinstance(obs.get("by_species"), dict)
        or any(type(n) is not int or n < 1 for n in obs["by_species"].values())
    ):
        return None
    count = Counter()
    for key, items in obs["by_cell"].items():
        if key not in cells or not isinstance(items, list) or not items:
            return None
        if any(name not in SPECIES for name in items):
            return None
        count.update(items)
    n = obs.get("count")
    if (
        type(n) is not int
        or sum(count.values()) != n
        or dict(count) != obs.get("by_species")
    ):
        return None
    return n


class Aim:
    """Time-bounded settling test for one target in the virtual H25 field."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.stable = None
        self.trim = [0.0, 0.0]
        self.trim_count = 0
        self.last_trim = -1.0
        self.previous = None
        self.filtered = None

    def step(self, elapsed, delta, speed, *, allow_trim=True):
        if not all(math.isfinite(v) for v in (elapsed, *delta, speed)) or speed < 0:
            raise ValueError("invalid aim sample")
        dt = elapsed - self.previous if self.previous is not None else 0.0
        if self.previous is not None and dt < 0:
            raise ValueError("time reversal")
        # Compare sensor times in integer nanoseconds. Subtracting two seconds
        # stamps (e.g. 181.795 - 181.675) can make exactly 120 ms look shorter.
        tick_ns = round(elapsed * 1_000_000_000)
        gap_ns = (
            tick_ns - round(self.previous * 1_000_000_000)
            if self.previous is not None
            else 0
        )
        self.previous = elapsed
        if gap_ns > 100_000_000 or self.filtered is None:
            self.stable = None
            self.filtered = list(delta)
        alpha = 1.0 - math.exp(-dt / 0.115)
        self.filtered = [a + alpha * (b - a) for a, b in zip(self.filtered, delta)]
        distance = math.hypot(*delta)
        if tick_ns >= round(self.cfg.aim_timeout_s * 1_000_000_000):
            return "expired", None
        if distance <= self.cfg.aim_radius_m and speed <= 0.05:
            if self.stable is None:
                self.stable = elapsed
            if tick_ns - round(self.stable * 1_000_000_000) >= round(
                self.cfg.aim_hold_s * 1_000_000_000
            ):
                return "settled", None
        else:
            self.stable = None
        if not allow_trim:
            return "waiting", None
        # Integral trim is in the *local* navigation frame. Limit the absolute
        # correction, not only each increment. Never move the verification point.
        residual = math.hypot(*self.filtered)
        if (
            self.trim_count < 3
            and 1.08 <= elapsed <= self.cfg.aim_timeout_s - 0.46
            and elapsed - self.last_trim >= 0.56
            and speed < 0.032
            and self.cfg.aim_radius_m < distance < 0.045
            and residual > 0.007
            and sum(x * y for x, y in zip(delta, self.filtered)) > 0
        ):
            gain = min(1.22 if not self.trim_count else 0.86, 0.02 / residual)
            proposed = [a + gain * b for a, b in zip(self.trim, self.filtered)]
            scale = min(1.0, 0.032 / max(math.hypot(*proposed), 1e-8))
            self.trim = [x * scale for x in proposed]
            self.last_trim = elapsed
            self.trim_count += 1
            return "adjusted", self.trim.copy()
        return "waiting", None


class Schedule:
    def __init__(self, policy, model, plans, emit, settings=None):
        if policy not in ("adaptive", "agent"):
            raise ValueError("Unknown H25 policy")
        self.policy = policy
        self.cfg = settings or Settings(
            **read(Path(__file__).with_name("scheduling.json"))
        )
        self.model = model
        self.names = {role: policy + "/" + name for role, name in model.names.items()}
        self.plans = plans
        self.emit = emit
        self.metrics = dict(
            policy=policy,
            rules=0,
            planner_calls=0,
            planner_ms=0,
            reviews=0,
            review_ms=0,
            skipped=0,
            repeats=0,
            aim_settled=0,
            aim_expired=0,
            aim_adjusted=0,
            errors=0,
            max_reviews=self.cfg.review_calls if policy == "adaptive" else 2,
            limit_ms=round(self.cfg.review_seconds * 1000)
            if policy == "adaptive"
            else 40000,
        )
        self.unresolved = []

    def record(self, stage, reason, **fields):
        self.emit(schedule=dict(self.metrics, stage=stage, reason=reason, **fields))

    def decision(self, context):
        skills = context["skills"]
        evidence = context["observations"]
        if context.get("hints") or set(context["remaining_outputs"]) != {"total"}:
            return None
        if (
            not evidence
            and set(skills) == set(self.plans)
            and all(s["type"] == "observe" for s in skills.values())
        ):
            if len({p["length"] for p in self.plans.values()}) < 2:
                return None
            best = min(self.plans, key=lambda k: self.plans[k]["length"])
            return dict(tool="observe", skill=best)
        if len(evidence) == 1 and not skills:
            ref, item = next(iter(evidence.items()))
            if item["source"] not in self.plans:
                return None
            total = evidence_total(
                item["data"], set(self.plans[item["source"]]["grid"])
            )
            if total is None:
                raise Halt(
                    "INCONSISTENT_SURVEY", "Coverage or per-cell counts disagree"
                )
            if self.unresolved or item["data"].get("unresolved_cells"):
                return None
            return dict(tool="submit", output="total", value=total, refs=[ref])
        return None

    def decide(self, role, context, schema, timeout):
        if role == "executor" and self.policy == "adaptive":
            answer = self.decision(context)
            if answer:
                validate({"decision": answer}, schema)
                self.metrics["rules"] += 1
                self.record(
                    "rule",
                    "shortest" if answer["tool"] == "observe" else "verified_count",
                    tool=answer["tool"],
                )
                return answer
        self.metrics["planner_calls"] += 1
        self.record("planner", role)
        start = monotonic()
        try:
            return self.model.decide(role, context, schema, timeout)
        except Exception:
            self.metrics["errors"] += 1
            raise
        finally:
            self.metrics["planner_ms"] += round((monotonic() - start) * 1000)
            self.record("planner_done", role)

    def classify(self, cell, found, static=False):
        if self.policy == "agent":
            return (
                "legacy"
                if not static and len(found) > 1 and self.metrics["reviews"] < 2
                else "pass"
            )
        if not found:
            return "pass"
        if not static and len({o["name"] for o in found}) < len(found):
            return "duplicate"
        if len(found) > 1:
            return "multiple"
        item = found[0]
        edge = max(abs(item["x"] - int(cell[1]) / 2), abs(item["y"] - int(cell[3]) / 2))
        if edge >= 0.25 - self.cfg.border_margin_m:
            return "border"
        return "weak" if item["score"] < self.cfg.confidence_floor else "pass"

    def check(self, cell, found, patch, reason, remaining):
        # Called in a single worker. The policy never sends coordinates to the controller.
        if reason == "duplicate":
            return dict(tool="recheck", reason=reason, ms=0)
        budget = (self.metrics["limit_ms"] - self.metrics["review_ms"]) / 1000
        timeout = min(
            20 if reason == "legacy" else self.cfg.per_review_seconds, budget, remaining
        )
        if timeout < 0.5 or self.metrics["reviews"] >= self.metrics["max_reviews"]:
            self.metrics["skipped"] += 1
            return dict(tool="recheck", reason="budget", ms=0)
        self.metrics["reviews"] += 1
        self.record("review", reason, cell=cell)
        start = monotonic()
        try:
            if reason == "legacy":
                from review import review

                reply = review(patch, found, timeout=timeout)
            else:
                from review import center_crop, identify

                items = identify(center_crop(patch), timeout=timeout)["animals"]
                same = Counter(items) == Counter(o["name"] for o in found)
                reply = dict(
                    tool="accept" if same else "recheck",
                    reason="match" if same else "disagree",
                    animals=items,
                )
            if monotonic() - start >= timeout:
                raise TimeoutError("review deadline")
        except Exception as exc:
            reply = dict(tool="recheck", reason="unavailable", error=str(exc)[:160])
        reply["ms"] = round((monotonic() - start) * 1000)
        self.metrics["review_ms"] += reply["ms"]
        self.metrics["errors"] += int("error" in reply)
        return reply

    def finish_check(self, cell, reply, static=False):
        if reply["tool"] == "recheck":
            if static:
                self.unresolved.append(cell)
            else:
                self.metrics["repeats"] += 1
        self.emit(review=reply, cell_id=cell)
        self.record(
            "recheck" if reply["tool"] == "recheck" else "accepted",
            reply.get("reason", "unavailable"),
            cell=cell,
        )
