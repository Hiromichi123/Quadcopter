"""Simulation goal compiler. Only typed facts, never model-supplied flight commands."""

from collections import deque
from pathlib import Path
import json
import re
import unicodedata
from policy import TOOLS, initial, transition, validate, scope_check

BASE = Path(__file__).resolve().parent
SPECS = BASE.parents[2] / "tasks/simulation"
LIBRARY = BASE / "compositions.json"
# Goals describe observable effects. Tool order is inferred from the tool contracts.
OPERATIONS = {
    "全库盘点": ("warehouse", "inventory", ["racks"], ["all", "scanned"]),
    "凭码复查": (
        "warehouse",
        "lookup",
        ["racks", "ticket", "index"],
        ["one", "scanned"],
    ),
    "按货位抽查": (
        "warehouse",
        "inspection",
        ["racks", "selection"],
        ["selected", "scanned"],
    ),
    "单件投递": ("circuit", "delivery", ["deck", "parcel"], ["delivered"]),
    "落车搭乘": ("circuit", "ride", ["deck"], ["relaunched"]),
    "定时伴飞": ("circuit", "escort", ["deck", "timed"], ["followed"]),
}
NO = "不支持"


def options(field):
    return [k for k, v in OPERATIONS.items() if v[0] == field]


def search(task):
    """Breadth-first STRIPS planning with no repeated actions and a bounded frontier."""
    start = frozenset(initial(task))
    queue = deque([(start, ())])
    seen = {(start, frozenset())}
    required = set(task["success"]) | {"landed"}
    expanded = 0
    while queue:
        facts, path = queue.popleft()
        expanded += 1
        if required <= facts and "air" not in facts:
            return validate(task, list(path)), expanded
        if expanded > 4096:
            raise ValueError("搜索超过范围，拒绝执行")
        for name in sorted(TOOLS):
            if name in path:
                continue
            try:
                after = transition(facts, name)
            except ValueError:
                continue
            state = after, frozenset((*path, name))
            if state in seen:
                continue
            seen.add(state)
            queue.append((after, (*path, name)))
    raise ValueError("资源和前置条件无法满足目标")


def proof(task, plan):
    facts = initial(task)
    rows = []
    for key in validate(task, plan):
        after = transition(facts, key)
        rows.append(
            dict(
                tool=key,
                requires=TOOLS[key][1],
                added=sorted(after - facts),
                removed=sorted(facts - after),
            )
        )
        facts = after
    return dict(steps=rows, required=task["success"], final=sorted(facts))


def normalized(text):
    return re.sub(r"\s+", "", unicodedata.normalize("NFKC", text)).upper()


def locations(text):
    return re.findall(r"[A-Z][0-9]+", normalized(text))


TIME = re.compile(r"([-+]?\d+(?:\.\d+)?|[零一二两三四五六七八九十]+)(?:秒|S(?![A-Z]))")


def durations(text):
    digits = "零一二三四五六七八九十"
    nums = TIME.findall(normalized(text))

    def as_int(word):
        if word.isdecimal():
            return int(word)
        if word == "两":
            return 2
        if len(word) == 1 and word in digits:
            return digits.index(word)
        raise ValueError("请用整秒描述持续时间")

    return [as_int(n) for n in nums]


def timed_fields(text):
    """Bind explicit milestones, retaining uncertainty for an unqualified hold."""
    anchors = {
        "start_s": r"起点|起飞点|起飞后|升空后|离地后|先(?:定住|悬停)",
        "finish_s": r"终点|降落前|落地前|返航后|返回H|回H|黑圆|圆形降落区|回到起点",
        "follow_s": r"伴飞|跟车|跟随|尾随|同步飞行",
        "ride_s": r"搭乘|搭车|坐车|坐满|坐足|随车|乘车|搭载|车上停留|车顶停留",
    }
    last = 0
    for m in TIME.finditer(text):
        prefix = text[last : m.start()]
        last = m.end()
        matches = [
            (found.end(), len(found.group()), role)
            for role, pattern in anchors.items()
            for found in re.finditer(pattern, prefix)
        ]
        yield max(matches)[-1] if matches else None


def contract(field, objective, goal):
    """Bind observations and literal parameters independently of the model."""
    if (
        not isinstance(objective, str)
        or not 0 < len(objective.strip()) <= 240
        or not isinstance(goal, dict)
    ):
        raise ValueError("需要一条明确的场地目标")
    if set(goal) - {"job", "slots", "start_s", "finish_s", "follow_s"}:
        raise ValueError("意图包含不支持的参数")
    job = goal.get("job")
    if job not in options(field):
        raise ValueError("当前场地无法完成该要求")
    _, kind, resources, success = OPERATIONS[job]
    resources, success = resources.copy(), success.copy()
    text = normalized(objective)
    slots = goal.get("slots", [])
    if not isinstance(slots, list) or slots != locations(text):
        raise ValueError("货位必须按输入顺序逐一对应")
    if kind == "inspection":
        if (
            not 1 <= len(slots) <= 8
            or len(slots) != len(set(slots))
            or not all(re.fullmatch("[A-D][1-6]", k) for k in slots)
        ):
            raise ValueError("需提供 1 至 8 个不重复的有效货位 A1 至 D6")
    elif slots:
        raise ValueError("不能忽略指定货位")
    times = {k: goal.get(k, 0) for k in ("start_s", "finish_s", "follow_s")}
    if any(type(v) is not int or not 0 <= v <= 10 for v in times.values()):
        raise ValueError("仅接受 1 到 10 整秒的计时")
    if (kind == "escort") != bool(times["follow_s"]):
        raise ValueError("持续伴飞需要明确指定秒数")
    if kind == "escort" and times["follow_s"] < 2:
        raise ValueError("伴飞至少两秒")
    if field == "circuit" and times["start_s"] > 4:
        raise ValueError("起点悬停过长，不能保证赛道时限")
    if kind == "delivery" and times["start_s"] not in (0, 3, 4):
        raise ValueError("投递起点需悬停至少三秒")
    if kind == "delivery" and times["finish_s"] and not times["start_s"]:
        raise ValueError("请明确投递任务的起点悬停时间")
    keys = [k for k in ("start_s", "follow_s", "finish_s") if times[k]]
    actual = durations(objective)
    roles = list(timed_fields(text))
    if "ride_s" in roles:
        i = roles.index("ride_s")
        if kind != "ride" or roles.count("ride_s") != 1 or actual[i] != 5:
            raise ValueError("只有搭乘支持五秒停桨要求")
        actual.pop(i)
        roles.pop(i)
    if actual != [times[k] for k in keys] or any(
        role and role != key for key, role in zip(keys, roles)
    ):
        raise ValueError("计时与原文中的阶段、顺序或数量不一致")
    if kind == "delivery" and not times["start_s"]:
        times["start_s"] = 3
    if times["start_s"]:
        resources.extend(["hold_enabled", "start_timer"])
        success.append("hovered")
    if times["finish_s"]:
        resources.append("finish_timer")
        success.append("finished_hold")
    if field == "circuit":
        success.append("complete")
    success.append("landed")
    if kind in ("inventory", "lookup", "delivery", "ride"):
        task = json.loads((SPECS / (kind + ".json")).read_text())
        task.pop("paraphrase", None)
    else:
        task = {"deadline": 180 if field == "warehouse" else 90}
        if field == "circuit":
            task["speed"] = 0.14
    shape = dict(
        field=field,
        job=job,
        start=bool(times["start_s"]),
        finish=bool(times["finish_s"]),
    )
    task.update(
        version=1,
        goal=kind,
        field=field,
        objective=objective,
        resources=resources,
        success=success,
        shape=shape,
        binding=dict(slots=slots, **times),
        name=title(shape),
    )
    return task


def title(shape):
    return " · ".join(
        part
        for part in (
            "起点悬停" if shape["start"] else "",
            shape["job"],
            "终点悬停" if shape["finish"] else "",
        )
        if part
    )


def check(task, plan):
    validate(task, plan)
    scope_check(task["objective"], plan)
    if "selection" in task["resources"] and "plan_slots" not in plan:
        raise ValueError("货位未绑定")
    if ("hover" in plan) != task["shape"]["start"] or ("hold_finish" in plan) != task[
        "shape"
    ]["finish"]:
        raise ValueError("缓存的悬停要求与目标不一致")
    return plan


def resolve(task, library=None):
    if library is None:
        plan, n = search(task)
        source = dict(method="search", expanded=n)
    else:
        if library.get("version") != 1:
            raise ValueError("经验格式不兼容")
        cases = [c for c in library["cases"] if c["shape"] == task["shape"]]
        if len(cases) != 1:
            raise ValueError("缺少唯一的已验收组合，请先由教师试飞")
        case = cases[0]
        plan = case["tools"]
        source = dict(method="reuse", teacher=case["run"], expanded=0)
    check(task, plan)
    return plan, dict(
        **source, shape=task["shape"], binding=task["binding"], **proof(task, plan)
    )
