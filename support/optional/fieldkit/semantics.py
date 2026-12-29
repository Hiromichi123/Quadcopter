"""One constrained semantic decision. Values and order are bound from the original instruction."""

import json
import re
from time import monotonic
from urllib.request import Request, urlopen
from composition import (
    NO,
    options,
    locations,
    durations,
    title,
    contract,
    normalized,
    resolve,
    timed_fields,
)


def prompt(field, objective, library=None):
    from mission_planner.contract import obj

    def choice(items):
        return {"type": "string", "enum": items}

    if library is not None:
        labels = [
            title(c["shape"]) for c in library["cases"] if c["shape"]["field"] == field
        ]
        if not labels or len(labels) != len(set(labels)):
            raise ValueError("当前场地没有唯一的已验证技能")
        schema = obj({"skill": choice([*labels, NO])})
        content = dict(可用技能=labels, 请求=objective)
        instructions = "为请求选择一个匹配全部阶段的技能。秒数、货位和货位数量是变量。"
    else:
        jobs = options(field)
        phases = ["无", "起点", "终点", "起点和终点"]
        schema = obj({"job": choice([*jobs, NO]), "hold": choice(phases)})
        content = dict(作业=jobs, 悬停位置=phases, 请求=objective)
        instructions = (
            "拆成主作业 job 和明确要求的固定悬停位置 hold。没有额外悬停选无。"
        )
    system = instructions + (
        "起飞后定住是起点，返航后或降落前在终点等候是终点。伴飞、搭车和落地后等待不算悬停。"
        "按货位抽查直接使用指定格号。定时伴飞必须不接触车顶，落车搭乘必须在车上再次起飞。"
        "超出可用动作或有冲突，选择不支持。"
    )
    return dict(
        model="local",
        temperature=0,
        stream=False,
        max_tokens=80,
        messages=[
            dict(role="system", content=system),
            dict(
                role="user",
                content=json.dumps(content, ensure_ascii=False, separators=(",", ":")),
            ),
        ],
        response_format=dict(
            type="json_schema",
            json_schema=dict(name="mission_goal", strict=True, schema=schema),
        ),
    )


def bind(field, text, answer, library=None):
    if library is not None:
        cases = [
            c["shape"]
            for c in library["cases"]
            if c["shape"]["field"] == field and title(c["shape"]) == answer["skill"]
        ]
        if len(cases) != 1:
            raise ValueError("找不到匹配的教师示范")
        shape = cases[0]
        job, start, finish = shape["job"], shape["start"], shape["finish"]
    else:
        job = answer["job"]
        if job == NO:
            raise ValueError("当前工具无法满足该请求")
        start, finish = "起点" in answer["hold"], "终点" in answer["hold"]
    times = durations(text)
    roles = list(timed_fields(normalized(text)))
    if job == "落车搭乘" and "ride_s" in roles:
        times.pop(roles.index("ride_s"))
    keys = []
    if start:
        keys.append("start_s")
    if job == "定时伴飞":
        keys.append("follow_s")
    if finish:
        keys.append("finish_s")
    if len(keys) != len(times) or any(n <= 0 for n in times):
        raise ValueError("时长与所选作业不一致，请分别明确起飞后、伴飞或降落前的秒数")
    goal = dict(job=job, slots=locations(text), **dict(zip(keys, times)))
    contract(field, text, goal)
    return goal


def possible(field, text, library=None):
    """Generate only plans whose literal arguments can be bound without invention."""
    available = {}
    keys = options(field)
    text_key = normalized(text)
    if re.search(
        r"改高度|米高|米每秒|经度|纬度|坐标|越过|翻滚|绕圈|倒序|随机|重复|如果|否则|直至|或者|直到|然后再去|拍照|录制|录影",
        text_key,
    ):
        raise ValueError("请求含有工具库尚未支持的附加要求")
    if field == "circuit":
        if re.search(r"投递|包裹|投送|投放|送货", text_key):
            keys = ["单件投递"]
        elif re.search(r"搭乘|搭车|坐车|落车|再次起飞|复飞|重新起飞|着车", text_key):
            keys = ["落车搭乘"]
        elif re.search(r"伴飞|跟随|跟车|同步飞行|尾随|不接触", text_key):
            keys = ["定时伴飞"]
        else:
            raise ValueError("请指定投递、伴飞或落车搭乘")
    elif locations(text):
        keys = ["按货位抽查"]
    elif re.search(r"抽签|提货码|查表|出示|凭码|客户", text_key):
        keys = ["凭码复查"]
    elif not re.search(r"盘点|库存|货架|遍历|全库|扫码", text_key):
        raise ValueError("请说明盘点范围或指定货位")
    else:
        keys = ["全库盘点"]
    if re.search("搭乘|坐车|搭车", text_key) and re.search(
        "包裹|投递|投放|送货|投送", text_key
    ):
        raise ValueError("投送和搭乘需要分开验证")
    # Validate each candidate before exposing its name to constrained decoding.
    for job in keys:
        for hold in ["无", "起点", "终点", "起点和终点"]:
            try:
                goal = bind(field, text, dict(job=job, hold=hold))
                task = contract(field, text, goal)
                resolve(task, library)
            except ValueError:
                continue
            available[task["name"]] = goal
    if not available:
        raise ValueError(
            "已验收经验无法覆盖该目标"
            if library is not None
            else "货位、时间、操作或前置条件不满足"
        )
    return available


def constrained_prompt(field, text, available):
    from mission_planner.contract import obj

    schema = obj({"skill": {"type": "string", "enum": [*available, NO]}})
    content = dict(候选阶段=list(available), 请求=text)
    return dict(
        model="local",
        temperature=0,
        stream=False,
        max_tokens=64,
        messages=[
            dict(
                role="system",
                content="请选择完整覆盖要求的阶段组合。起飞后定住是起点，返航后再停是终点。货位和时长由程序按原文绑定。搭乘必须着车，定时伴飞不能着车。多出要求或无法完成选不支持。",
            ),
            dict(
                role="user",
                content=json.dumps(content, ensure_ascii=False, separators=(",", ":")),
            ),
        ],
        response_format=dict(
            type="json_schema",
            json_schema=dict(name="mission_goal", strict=True, schema=schema),
        ),
    )


def decide(field, text, endpoint, record, library=None, grounded=True):
    from mission_planner.contract import encode, decode, validate

    if grounded:
        try:
            candidates = possible(field, text, library)
        except ValueError as e:
            record(dict(strategy="preflight", ms=0, error=str(e), blocked=True))
            raise
        body = constrained_prompt(field, text, candidates)
    else:
        body = prompt(field, text, library)
    req = Request(
        endpoint,
        data=encode(body).encode(),
        headers={"Content-Type": "application/json"},
    )
    t = monotonic()
    with urlopen(req, timeout=60) as f:
        response = decode(f.read(256000))
    elapsed = round((monotonic() - t) * 1000)
    choice = response["choices"][0]
    raw = choice["message"]["content"]
    decision = dict(
        strategy="reuse" if library is not None else "compose",
        prompt=body["messages"],
        answer=raw,
        ms=elapsed,
        usage=response.get("usage"),
        error="",
    )
    try:
        if choice.get("finish_reason") != "stop":
            raise ValueError("模型输出不完整")
        data = decode(raw)
        validate(data, body["response_format"]["json_schema"]["schema"])
        if grounded:
            if data["skill"] == NO:
                raise ValueError("模型拒绝了无法满足的请求")
            goal = candidates[data["skill"]]
        else:
            goal = bind(field, text, data, library)
        decision["goal"] = goal
        return goal
    except (TypeError, KeyError, ValueError) as exc:
        decision["error"] = str(exc)
        raise
    finally:
        record(decision)


def extract(field, text, out, journal, library):
    from model_route import endpoint

    def record(event):
        (out / "decision-1.json").write_text(
            json.dumps(event, ensure_ascii=False, indent=2)
        )
        journal("request", role=event["strategy"], **event)

    return decide(field, text, endpoint(), record, library)
