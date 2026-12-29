"""Bounded in-flight decisions for Fieldkit SITL. Never expose a vehicle to the model."""

import math
import threading
import time
from queue import Empty, Queue
from urllib.request import Request, urlopen

from mission_planner.contract import decode, encode, obj, validate


class RecoveryExhausted(RuntimeError):
    pass


def prompt(context, actions):
    schema = obj({"action": {"type": "string", "enum": [*actions, "abort"]}})
    return dict(
        model="local",
        temperature=0,
        stream=False,
        max_tokens=48,
        messages=[
            dict(
                role="system",
                content=(
                    "你负责飞行中的单步恢复。只选一个允许动作，不改变原任务。"
                    "多码时优先 select_编号 选择中心偏差 offset 最小且未提交的候选，"
                    "若难以区分或丢失，选 rescan 从侧方重新观测。"
                    "车载广播中断后用 reacquire 重新截获并从零计时。"
                    "无法继续时才 abort。所有选择均须本地复核。"
                ),
            ),
            dict(role="user", content=encode(context)),
        ],
        response_format=dict(
            type="json_schema",
            json_schema=dict(name="recovery", strict=True, schema=schema),
        ),
    )


def infer(body, timeout):
    from model_route import check_route, endpoint

    check_route(True)
    request = Request(
        endpoint(),
        data=encode(body).encode(),
        headers={"Content-Type": "application/json"},
    )
    with urlopen(request, timeout=timeout) as response:
        return decode(response.read(128000))


def ask(body, hold, timeout, provider):
    """The worker owns no mission state. An expired result has no way back into flight."""
    replies = Queue(maxsize=1)
    start = time.monotonic()

    def run():
        try:
            replies.put((provider(body, timeout), ""))
        except Exception as exc:
            replies.put((None, type(exc).__name__))

    threading.Thread(target=run, daemon=True).start()
    record = dict(error="timeout", answer=None)
    while time.monotonic() - start < timeout:
        hold()
        if time.monotonic() - start >= timeout:
            break
        try:
            result, error = replies.get_nowait()
        except Empty:
            continue
        record["error"] = error
        if not error:
            try:
                choice = result["choices"][0]
                if choice["finish_reason"] != "stop":
                    raise ValueError("truncated")
                raw = choice["message"]["content"]
                record["answer"] = raw[:500] if isinstance(raw, str) else None
                decision = decode(raw)
                validate(decision, body["response_format"]["json_schema"]["schema"])
                record["action"] = decision["action"]
                record["usage"] = result.get("usage")
            except (KeyError, TypeError, IndexError, ValueError, RecursionError):
                record["error"] = "invalid_response"
        break
    record["ms"] = round((time.monotonic() - start) * 1000)
    return record


def hold_position(ctx, point, phase="decision_hold"):
    v = ctx.v
    ctx.fly.sample(phase)
    if not v.armed or math.dist(v.xyz, point[:3]) > 0.20:
        raise RecoveryExhausted("hold outside envelope")
    _, _, cmd = ctx.fly.nav.tick(
        (*v.xyz, v.yaw), v.vel, v.received_ns, time.monotonic_ns()
    )
    v.velocity(*cmd)


class Supervisor:
    def __init__(self, ctx, model, scenario=None, provider=infer):
        self.ctx, self.provider = ctx, provider
        self.model, self.scenario = model, scenario
        self.trials = {}
        self.stats = dict(
            scenario=scenario,
            calls=0,
            fallbacks=0,
            incidents=0,
            retries=0,
            ms=0,
            code="",
            action="",
            target="",
            pending=False,
        )
        self.online = model != "teacher"
        self.sequence = 0

    def log(self, kind, **data):
        c = self.ctx
        self.sequence += 1
        row = dict(
            seq=self.sequence,
            t=c.v.timestamp * 1e-9,
            kind=kind,
            target=c.label or c.tool,
            **data,
        )
        with (c.out / "runtime.jsonl").open("a") as stream:
            stream.write(encode(row) + "\n")
        return self.sequence

    def retry(self, code):
        self.stats["retries"] += 1
        self.stats.update(
            code=code, target=self.ctx.label or self.ctx.tool, action="recheck"
        )
        self.log("retry", code=code)

    def decide(self, code, actions, point, evidence):
        c, s = self.ctx, self.stats
        target = c.label or c.tool
        attempt = self.trials.get(target, 0) + 1
        s.update(code=code, target=target, action="", pending=False)
        if (
            attempt > 2
            or s["incidents"] >= 4
            or c.fly.deadline - c.v.timestamp * 1e-9 < 9
        ):
            s.update(action="stop")
            self.log("exhausted", code=code)
            raise RecoveryExhausted(f"{target} {code} recovery budget exhausted")
        self.trials[target] = attempt
        s["incidents"] += 1
        number = s["incidents"]
        context = dict(
            code=code,
            target=target,
            attempt=attempt,
            tool=c.tool,
            completed=list(c.goods.values()),
            evidence=evidence,
        )
        body = prompt(context, actions)
        self.log(
            "incident", number=number, context=context, actions=actions, point=point
        )
        c.event("incident", number=number, **context)
        reply = dict(ms=0, error="", answer=None)
        if self.online:
            s.update(calls=s["calls"] + 1, pending=True)
            c.fly.nav.maintain(point, 8.0, time.monotonic_ns())
            try:
                reply = ask(body, lambda: hold_position(c, point), 6.0, self.provider)
            finally:
                s.update(pending=False)
            s["ms"] += reply["ms"]
            if reply["error"]:
                s["fallbacks"] += 1
                # Do not queue another model request behind a timed-out call.
                self.online = False
        # The last permitted action is always a deterministic observation recovery.
        action = reply.get("action", actions[-1])
        s.update(action=action)
        record = dict(
            number=number,
            code=code,
            action=action,
            source="model" if "action" in reply else "local",
            ms=reply["ms"],
            error=reply["error"],
        )
        (c.out / f"runtime-{number}.json").write_text(
            encode(dict(model=self.model, request=body, reply=reply, applied=record))
        )
        self.log("decision", **record)
        c.event("recovery", **record)
        if action == "abort":
            raise RecoveryExhausted(f"{target} {code} aborted")
        return action
