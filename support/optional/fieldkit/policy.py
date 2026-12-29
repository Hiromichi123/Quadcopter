"""Compile open-language intent into a closed vocabulary. No model can supply coordinates."""

import json
import re
from pathlib import Path
from time import monotonic
from urllib.request import Request, urlopen

HERE = Path(__file__).resolve().parent
TOOLS = json.loads((HERE / "tools.json").read_text())
MEMORY = HERE / "experience.json"


def initial(task):
    facts = {"ground", *task["resources"]}
    if "deck" in facts:
        facts.add("hold_enabled")
    return facts


def catalog(task, definitions=TOOLS):
    # Reachability is an over-approximation; exact preconditions are checked separately.
    possible = initial(task)
    available = {}
    while True:
        prev = len(available)
        for k, (title, pre, add, _) in definitions.items():
            if set(pre) <= possible:
                available[k] = title
                possible.update(add)
        if len(available) == prev:
            return dict(sorted(available.items()))


def selected_tools(task, definitions=TOOLS):
    tools = catalog(task, definitions)
    resources = set(task["resources"])
    if "racks" in resources:
        omit = {"return", "plan_all"} if "ticket" in resources else {"return"}
    else:
        omit = {"dock", "ride", "relaunch"} if "parcel" in resources else {"hover"}
    return {key: title for key, title in tools.items() if key not in omit}


def transition(facts, key):
    """One implementation of tool semantics for both planning and preflight."""
    _, requires, adds, remove = TOOLS[key]
    missing = set(requires) - facts
    if missing:
        raise ValueError(f"{key} 缺少 {sorted(missing)}")
    if key.startswith("plan_") and "planned" in facts:
        raise ValueError("只能选一条盘点路线")
    if "landed" in facts and key != "await_lap":
        raise ValueError("已落地")
    if (
        key == "hover"
        and {"formation", "scanned", "over_finish", "delivered", "relaunched"} & facts
    ):
        raise ValueError("起点悬停须在作业开始前完成")
    if (
        key in ("scan", "intercept")
        and "start_timer" in facts
        and "hovered" not in facts
    ):
        raise ValueError("尚未完成起点悬停")
    if key == "return" and "racks" in facts:
        raise ValueError("盘点航线已包含终点")
    if key == "return" and not {"delivered", "relaunched", "followed"} & facts:
        raise ValueError("尚未完成平台作业")
    if key == "dock" and {"parcel", "timed"} & facts:
        raise ValueError("当前作业不允许着车")
    if key == "plan_all" and {"ticket", "selection"} & facts:
        raise ValueError("已指定货物")
    if key == "land" and "finish_timer" in facts and "finished_hold" not in facts:
        raise ValueError("尚未完成终点悬停")
    return frozenset((facts - set(remove)) | set(adds))


def validate(task, plan):
    if not isinstance(plan, list) or not 1 <= len(plan) <= len(TOOLS):
        raise ValueError("需要有限工具序列")
    facts = initial(task)
    seen = set()
    for i, key in enumerate(plan):
        if not isinstance(key, str) or key not in TOOLS or key in seen:
            raise ValueError(f"第{i + 1}步工具未知或重复")
        seen.add(key)
        facts = transition(facts, key)
    missing = set(task["success"]) - facts
    if missing:
        raise ValueError(f"尚缺 {sorted(missing)}")
    if "landed" not in facts or "air" in facts:
        raise ValueError("没有安全结束")
    return plan


def examples(task, memory):
    current = set(task["resources"])
    ranked = []
    for case in memory.get("cases", []):
        resources = set(case["resources"])
        overlap = len(current & resources) / len(current | resources)
        if overlap and set(case["tools"]) <= set(catalog(task)):
            ranked.append(
                (overlap + int(set(task["success"]) == set(case["success"])), case)
            )
    return [
        dict(intent=c["intent"], tools=c["tools"])
        for _, c in sorted(ranked, key=lambda item: -item[0])[:1]
    ]


def skill_options(memory):
    # Supply the whole library. No success labels, slot numbers or map IDs in the input.
    if memory.get("version") != 1:
        raise ValueError("缺少已验收经验库")
    options = {}
    for i, case in enumerate(memory["cases"]):
        validate(case, case["tools"])
        options[f"S{i + 1}"] = case
    if not options:
        raise ValueError("经验库为空")
    return options


def skill_request(task, memory):
    options = skill_options(memory)
    catalog = {key: case["intent"] for key, case in options.items()}
    schema = {
        "type": "object",
        "additionalProperties": False,
        "required": ["skill"],
        "properties": {"skill": {"type": "string", "enum": [*catalog, "NONE"]}},
    }
    ctx = dict(library=catalog, objective=task["objective"])
    return dict(
        model="local",
        temperature=0,
        stream=False,
        max_tokens=40,
        messages=[
            dict(
                role="system",
                content="为模拟飞机选一个能完整满足请求的已有技能，返回编号。允许同义改写。区分全量与单件、投递与搭乘。请求额外操作、目标矛盾或无法满足就选 NONE。",
            ),
            dict(
                role="user",
                content=json.dumps(ctx, ensure_ascii=False, separators=(",", ":")),
            ),
        ],
        response_format=dict(
            type="json_schema",
            json_schema=dict(name="choose_skill", strict=True, schema=schema),
        ),
    )


def bounded_request(task, memory):
    body = skill_request(task, memory)
    # The positive examples are the actual teacher intents. State the scope
    # separately so that a partial match is not treated as sufficient.
    body["messages"][0]["content"] = (
        "严格的单选题。选择可一次满足全部要求的模拟飞行技能。只要有一项超出能力或违背约束，必须答 NONE，不能只匹配关键词。"
        "四种飞行都必须起飞并降落。货架支持全库盘点，或凭码查表单件复核。"
        "场上只有一车，车辆任务仅有单件单次投送，或在车顶降落搭乘至少五秒后复飞回家。"
        "别名、终点和简写允许省略，不能增加动作。没有通信外发、抓取、额外航点或第二次投递能力。"
    )
    return body


def skill_names(memory):
    # Stable human-readable labels instead of ordinal tokens that depend on library order.
    names = {}
    for key, case in skill_options(memory).items():
        title = case["name"]
        if (
            not isinstance(title, str)
            or title in names
            or not title.strip()
            or title == "NONE"
        ):
            raise ValueError("经验技能名称无效或重复")
        names[title] = key
    return names


def named_request(task, memory):
    body = skill_request(task, memory)
    names = skill_names(memory)
    body["response_format"]["json_schema"]["schema"]["properties"]["skill"]["enum"] = [
        *names,
        "NONE",
    ]
    body["messages"][0]["content"] = (
        "用请求的主要操作选技能名称。只允许完整匹配，同义改写可接受。每项都要起飞降落。"
        "额外要求、禁止必要动作、操作不同或多车多次均选 NONE。禁止部分匹配。"
    )
    cases = skill_options(memory)
    library = {name: cases[key]["intent"] for name, key in names.items()}
    body["messages"][1]["content"] = json.dumps(
        dict(library=library, objective=task["objective"]),
        ensure_ascii=False,
        separators=(",", ":"),
    )
    return body


def scope_check(objective, tools):
    # Conservative vetoes for explicit contradictions. Never infer permission here.
    text = re.sub(r"\s+", "", objective)
    if re.search(
        r"机械臂|搬运|搬到|抓取|抓起|夹取|取下|取走|拿走|打印|邮件|发信", text
    ):
        raise ValueError("缺少物品操作或外发工具")
    if re.search(
        r"(不准|不得|不许|不要|不用|不必|禁止|不允许|不能|无需|不)(?:再|让飞机|进行)?(?:起飞|升空|离地|飞行|降落)",
        text,
    ):
        raise ValueError("请求排除了必要的起降操作")
    if "dock" in tools and re.search(
        r"(不准|不得|不许|不要|不用|禁止|不允许|不能|避免|不)(?:再|与)?(?:接触|碰|落|降|上车)",
        text,
    ):
        raise ValueError("搭乘需要接触车顶")
    if "deliver" in tools and re.search(
        r"第[二三2-9]|[两二三多2-9](?:件|个|辆|次|台)|另[一1]|再送", text
    ):
        raise ValueError("仅支持单车单次投送")


def expand(task, memory, key):
    options = skill_options(memory)
    if key == "NONE":
        raise ValueError("没有可完整满足请求的已验收技能")
    case = options[key]
    if not set(case["resources"]) <= set(task["resources"]) or set(
        case["success"]
    ) != set(task["success"]):
        raise ValueError("技能与当前任务验收条件不符")
    return validate(task, case["tools"])


def request(task, strategy, memory, feedback=""):
    if strategy == "named":
        return named_request(task, memory)
    if strategy == "bounded":
        return bounded_request(task, memory)
    if strategy == "skills":
        return skill_request(task, memory)
    menu = catalog(task)
    schema = {
        "type": "object",
        "additionalProperties": False,
        "required": ["tools"],
        "properties": {
            "tools": {
                "type": "array",
                "minItems": 1,
                "maxItems": len(menu),
                "items": {"type": "string", "enum": list(menu)},
            }
        },
    }
    system = "按目标选择需要的工具，按执行顺序组成完整的飞行任务。输出 tools 数组。"
    ctx = dict(goal=task["objective"], tools=menu)
    if strategy != "baseline":
        system += " 只选必要工具，每个最多一次。先满足条件再使用工具。ground 表示未起飞，land 表示最终落地。"
        ctx.update(initial=["ground", *task["resources"]], required=task["success"])
        ctx["tools"] = {
            k: [name, "+".join(TOOLS[k][1]), "+".join(TOOLS[k][2])]
            for k, name in menu.items()
        }
        ctx["format"] = "工具值依次是用途、前置条件、完成后新增状态。"
        if strategy in ("optimized", "distilled"):
            # Strip mutually exclusive actions and irrelevant modules before decoding.
            if "racks" in task["resources"]:
                rule = "货架必须先做地面准备和航线规划，然后才能起飞。扫描包括终点上空，仍须落地。"
            else:
                rule = "车先发启动广播。起飞、伴飞前的动作不可省略。最后在家降落，再确认整圈完成。"
            menu = selected_tools(task)
            schema["properties"]["tools"]["items"]["enum"] = list(menu)
            schema["properties"]["tools"]["maxItems"] = len(menu)
            system = (
                "给模拟飞机编排工具。每个操作只能选一次，排成可执行的完整顺序。不要输出参数。"
                + rule
            )
            ctx = {"objective": task["objective"], "catalog": menu}
        if strategy == "distilled":
            ctx["demonstrations"] = examples(task, memory)
        if feedback:
            ctx["repair"] = "上次计划无效，重新排序并补齐必要步骤。" + feedback
    return dict(
        model="local",
        temperature=0,
        stream=False,
        max_tokens=200,
        messages=[
            dict(role="system", content=system),
            dict(
                role="user",
                content=json.dumps(ctx, ensure_ascii=False, separators=(",", ":")),
            ),
        ],
        response_format=dict(
            type="json_schema",
            json_schema=dict(name="skill_plan", strict=True, schema=schema),
        ),
    )


def infer(task, strategy, memory, endpoint, record):
    from mission_planner.contract import decode, encode
    from mission_planner.contract import validate as verify

    feedback = ""
    for trial in range(
        1 if strategy in ("baseline", "skills", "bounded", "named") else 2
    ):
        body = request(task, strategy, memory, feedback)
        req = Request(
            endpoint,
            data=encode(body).encode(),
            headers={"Content-Type": "application/json"},
        )
        start = monotonic()
        with urlopen(req, timeout=60) as f:
            resp = decode(f.read(256000))
        ms = round((monotonic() - start) * 1000)
        choice = resp["choices"][0]
        reply = choice["message"]["content"]
        try:
            if choice.get("finish_reason") != "stop":
                raise ValueError("模型输出截断")
            data = decode(reply)
            verify(data, body["response_format"]["json_schema"]["schema"])
            if strategy == "named" and data["skill"] != "NONE":
                data["skill"] = skill_names(memory)[data["skill"]]
            plan = (
                expand(task, memory, data["skill"])
                if strategy in ("skills", "bounded", "named")
                else validate(task, data["tools"])
            )
            if strategy in ("bounded", "named"):
                scope_check(task["objective"], plan)
        except (ValueError, TypeError, KeyError) as error:
            feedback = str(error)
        else:
            feedback = ""
        record(
            dict(
                trial=trial + 1,
                strategy=strategy,
                prompt=body["messages"],
                answer=reply,
                ms=ms,
                error=feedback,
                usage=resp.get("usage"),
            )
        )
        if not feedback:
            return plan
    raise ValueError("preflight: " + feedback)


def select(task, args, out, journal):
    if args.teach:
        journal("request", role="teacher", objective=task["objective"])
        return validate(task, args.teach)
    from model_route import endpoint

    memory = json.loads(MEMORY.read_text()) if MEMORY.exists() else {}

    def record(data):
        (out / f"decision-{data['trial']}.json").write_text(
            json.dumps(data, ensure_ascii=False, indent=2)
        )
        journal("request", role=args.policy, **data)

    return infer(task, args.policy, memory, endpoint(), record)
