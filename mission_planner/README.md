# 自适应任务规划器

`mission_planner` 在已有 C++ 执行器上运行按需分解的任务树。普通任务仍用 `mission_runner` 和 v1 JSON。只有需要在运行时选择观测、处理歧义或分解目标的任务才需要 v2。

[分阶段测试手册](../support/doc/ADAPTIVE_PLANNER_TESTS.md) · [两地块对照任务](../tasks/semantic/survey.json) · [ROS 检查示例](../tasks/semantic_inspect.json) · [一次性任务回执](../tasks/semantic_sequence.json)

## 运行流程

```mermaid
flowchart TD
    M[任务 v2 与预设技能] --> E[执行模型处理当前目标]
    E -->|需要分解| P[规划模型只划分未完成的输出]
    P -->|校验划分后依次处理子节点| E
    E -->|选择技能 ID| T[工具目录与预算]
    T -->|ROS| R[v1 快照经 C++ 校验与执行]
    T -->|离线或仿真| S[观测记录或 MissionBench]
    R --> F[回执与带编号的证据]
    S --> F
    F --> E
    E -->|提交字段或辅助笔记| V[核对类型、来源及引用]
    V -->|还有未完成项| E
    V -->|全部字段齐全| D[完成并保留证据]
    E -->|无法处理| H[退出并保留已完成项]
```

1. [contract.py](mission_planner/contract.py) 读取 v2，严格校验字段、预算和关联关系。`inspect` 与 `sequence` 的文件必须位于 v2 所在目录或子目录，启动时固定其内容。ROS 后端先以 `mission_runner --validate` 校验全部引用，再调用模型。
2. [context.py](mission_planner/context.py) 持有单次任务树、观测、调用次数和已完成结果。各子任务共享全局时限与工具预算。图像采样、位置和控制状态继续由原有 C++ 上下文管理。
3. [planner.py](mission_planner/planner.py) 先调用执行模型。若返回 `decompose`，再由规划模型给出顺序子任务。每个未完成字段恰好分配一次。`outputs: []` 表示辅助调查，必须用带证据的 `note` 结束，末尾节点必须负责实际输出。父节点会先预留全部子节点名额。
4. [decisions.py](mission_planner/decisions.py) 每轮生成受限 JSON Schema。模型只能选择允许的 `observe`、`execute_once`、`submit`、`note`、`decompose`、`split` 或 `stop`。编排器和 C++ 在各自边界继续校验。
5. [tools.py](mission_planner/tools.py) 接入记录、ROS 或仿真。每次 ROS 调用启动一个 C++ 子进程并读取独立的 `--report` 文件。`MissionStatus.details_json.parent_node` 对应任务节点。C++ 原有 JSONL 使用独立运行 ID，回执中的 `run_id` 可用于关联。
6. [evaluator.py](mission_planner/evaluator.py) 验收证据和回执。任务成功表示所有输出已按契约提交，语义正确率需用独立真值评判。
7. [history.py](mission_planner/history.py) 记录请求、决策、工具返回及结果，支持无副作用回放与候选经验导出。[models.py](mission_planner/models.py) 可为规划与执行配置独立的推理服务。

## v2 的字段

| 字段 | 含义 |
|---|---|
| `version`、`id`、`objective` | 版本 2、任务编号、自然语言目标 |
| `requirements`、`hints` | 可选的验收要求和经验提示。硬性限制由程序和设备执行 |
| `skills` | 技能名映射到描述、后端绑定和可选调用次数。默认每项一次 |
| `outputs` | 每一项声明 `description` 和 `type`，支持 `count`、`text`、`boolean`、`receipt` |
| `sources` | 输出必须引用的来源集合，可引用额外补证 |
| `min_evidence` | 至少引用多少个不同观测 ID，默认 1。多个 ID 不保证物理上相互独立 |
| `agree_on` | 可选，仅用于计数。所有引用的观测必须在该字段上与提交值严格相等 |
| `budget` | 默认最大深度 3、节点 16、模型决策 24、技能调用 12、全局 120 秒、单次模型 20 秒 |

通过 `python3 -m mission_planner schema` 输出可用于任务生成的 JSON Schema。跨字段关系还有额外校验。运行时任务树保存在 `node` 事件和最终 `tree` 中，保留原有 v1 的解析与执行流程。

| 技能绑定 | 能力与约束 |
|---|---|
| `feed` | 只从离线夹具取下一个观测。取尽后移除对应技能 |
| `inspect` | 只能绑定一条 v1 的 `vision/inspect`。回执含时间戳、相机、尺寸、总数及最多 64 个质心和外接框。截断时 `truncated=true` |
| `sequence` | 一份不可拆开的 v1 任务。最多登记一份并绑定一个 `receipt`，由 C++ 成功回执自动完成。ROS 模式下另需 `--allow-sequence` |
| `pose` | MissionBench 中的固定仿真观测点，模型只选择技能名。取回 PNG 和位姿供多模态模型使用 |

## 实现边界

- 任务树当前串行执行。分解由执行模型请求，预算与结构由程序校验。设备失败、超时或失去回执时停止，保留已确认结果和未完成事项。不会重放飞行动作来恢复环境。一次性限制作用于本次进程，重启后须先核对设备实际状态。
- ROS 执行保留原有 `find_and_hold` 的局部决策服务，若选择启用，需要另行启动 `mission_agent`。外层决策计数不包含内层服务请求。上层时间预算不替代飞控看门狗、模式保持与取消确认。系统没有自动恢复被中断的物理任务。
- 结构化检查无法验证所有自然语言条件。相邻目标归属、跨帧身份和实际效果仍需独立真值或专用证据。ROS 检查提供候选摘要。原始图像走 MissionBench 适配器，最多附带最近三次观测。
- 以 [ADaPT](https://aclanthology.org/2024.findings-naacl.264/) 的按需拆分为参考，未嵌入其环境重置逻辑。经验导出是人工审阅和后续训练的数据入口，当前没有自动微调或部署权重。
