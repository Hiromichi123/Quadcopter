# Quadcopter 自适应任务规划器测试手册

适用于 WSL Ubuntu 22.04、ROS 2 Humble、Python 3.10 的 `main` 工作区。路径均相对于 `~/ros2/Quadcopter`。本手册列出可复现实验和期望结果，未执行的部分不代表已通过。

| 先回答的问题 | 阶段 | 依赖 |
|---|---|---|
| 规划器能否拆分、补证、验收、回放 | 1 | Python 与 jsonschema |
| 小模型会不会根据新观测改结论 | 2 | 支持 JSON Schema 的模型服务 |
| 新规划器能否复用 C++ 解析器和视觉检查 | 3 | ROS 2、OpenCV、cv_bridge、yolip |
| 模型能否自主选择仿真视角 | 4 | 正在运行的 MissionBench、可读图的模型 |
| 经验迁移有没有实际收益 | 5 | 已保存的运行日志与独立真值 |

先做阶段 1。测试小模型时直接跳到阶段 2。只有阶段 3 需要启动 ROS 节点，本手册的 ROS 示例均为只读视觉检查，无起飞、降落和速度动作。

## 1　离线验证任务树

在一个新终端准备环境。若 `python3 -c 'import jsonschema'` 失败，在 Ubuntu 环境安装 `python3-jsonschema`。

```bash
cd ~/ros2/Quadcopter
export PYTHONPATH="$PWD/mission_planner${PYTHONPATH:+:$PYTHONPATH}"
RUN=$(mktemp -d)
echo "$RUN"
S=tasks/semantic
python3 -m mission_planner validate "$S/survey.json"
python3 -m mission_planner run "$S/survey.json" \
  --fixture "$S/survey.frames.json" --script "$S/survey.script.json" \
  --trace "$RUN/survey.jsonl"
python3 -m mission_planner replay "$RUN/survey.jsonl" --truth "$S/survey.truth.json"
```

`RUN` 每轮使用新目录。指定的日志文件必须尚不存在。下列命令默认沿用该终端环境。脚本输入只在 `--fixture` 下开放，全程无需联网、ROS 或模型权重。

**期望**　根节点读取全景后请求拆分。规划模型角色安排一次局部调查和两个地区的统计。辅助节点用近景补证，后续节点引用同一批证据。

| 输出 | 期望值 |
|---|---|
| `status / code` | `succeeded / COMPLETED` |
| `tree` | 根节点 n1，子节点 n2、n3、n4 都为 done |
| `results.A.value / results.B.value` | 2 和 1 |
| `decisions / calls` | 7 次预设决策，2 次观测 |
| `score.correct / total` | 2 / 2 |

`replay` 将记录的决策和工具回执重新送入规划器，检查节点、Schema 和结果。适用于完整的可重现轨迹。超时、外部进程错误和不完整响应可用 `summary` 查看已有结束记录。缺少 `finish` 的日志视为中断，需要直接查看末尾事件。

### 1.1 多帧一致性与一次性回执

```bash
python3 -m mission_planner run tasks/semantic_inspect.json \
  --fixture "$S/inspect.frames.json" --script "$S/inspect.script.json" \
  --trace "$RUN/inspect.jsonl"
python3 -m mission_planner summary "$RUN/inspect.jsonl" --truth "$S/inspect.truth.json"

python3 -m mission_planner run tasks/semantic_sequence.json \
  --fixture "$S/sequence.frames.json" --script "$S/sequence.script.json" \
  --trace "$RUN/sequence.jsonl"
```

三次观测依次为 2、1、2。前两次数据不一致，第三次后才能提交 `count=2`，证据为 `e1` 和 `e3`。一次性示例应只有一次调用，输出含模拟的 `MISSION_COMPLETED` 回执。

### 1.2 负例

```bash
python3 -m unittest discover -s mission_planner/test -p 'test_*.py' -v
```

在 `mission_planner/test/test_planner.py` 中修改夹具即可增加场景。验收重点如下。

| 注入条件 | 应有结果 |
|---|---|
| 划分子任务时丢失 B | `INVALID_PARTITION`，不能宣布完成 |
| B 重复引用 e1 | `INVALID_EVIDENCE`，保留已提交的 A |
| 两个观测使用相同相机和时间戳 | `STALE_OBSERVATION` |
| 总决策次数只有 4 | `DECISION_BUDGET`，子任务不能重置预算 |
| 模型额外输出坐标 | `INVALID_DECISION`，工具不执行 |
| 一次性任务返回 `RESULT_TIMEOUT` | 调用次数 1，无成功回执，结果保留 `failed_skill` |

## 2　真实模型对照

阶段 1 的脚本已包含答案。以下运行去掉 `--script`。先用相同的本地推理服务承担两个角色，将 `MODEL` 替换为服务公布的模型名。

```bash
MODEL=local
URL=http://127.0.0.1:8080/v1/chat/completions
for CASE in survey survey.single; do
  python3 -m mission_planner run "$S/survey.json" \
    --fixture "$S/$CASE.frames.json" --model "$MODEL" --endpoint "$URL" \
    --trace "$RUN/$CASE-model.jsonl"
  python3 -m mission_planner summary "$RUN/$CASE-model.jsonl" \
    --truth "$S/$CASE.truth.json"
done
```

两份夹具的全景相同，近景分别证实有两个个体或一个个体。正确结果应从 `A=2, B=1` 变为 `A=2, B=0`。检查日志中是否真的调用 `detail`，以及答案是否引用了补充观测。只看 `succeeded` 会漏掉猜对或猜错的情况。这里使用文字化观测，不能用于报告真实图像识别能力。

### 2.1 分开配置规划模型与执行模型

模型服务需要支持 Chat Completions 风格的 `response_format.json_schema`、对象和嵌套 `anyOf`。先用本地模型验证，再根据需要设置远端 HTTPS 服务。推理将发送目标、可见上下文、已选经验和候选摘要。仿真图像也会发送到所选的多模态服务。只使用允许发往该服务的数据。

```bash
# 先通过环境变量设置实际的 PLANNER_URL、PLANNER_MODEL 和 QUAD_PLANNER_KEY
python3 -m mission_planner run "$S/survey.json" \
  --fixture "$S/survey.frames.json" --model "$MODEL" --endpoint "$URL" \
  --planner-endpoint "$PLANNER_URL" --planner-model "$PLANNER_MODEL" \
  --trace "$RUN/mixed.jsonl"
```

执行端密钥取自 `QUAD_EXECUTOR_KEY`。两个角色共用服务且未指定规划端密钥时可共用执行端密钥。不同服务需要独立配置。不要把密钥写入任务 JSON 或日志。只有执行模型发出 `decompose` 后才会调用规划模型，比较效果时要分别统计实际分解比例。

### 2.2 比较任务划分与经验

```bash
python3 -m mission_planner run "$S/survey.json" \
  --fixture "$S/survey.frames.json" --model "$MODEL" --endpoint "$URL" \
  --memory "$S/experience.json" --trace "$RUN/memory.jsonl"

cat > "$RUN/compare.json" <<EOF
[
  {"group":"base","trace":"$RUN/survey-model.jsonl","truth":"$S/survey.truth.json"},
  {"group":"base","trace":"$RUN/survey.single-model.jsonl","truth":"$S/survey.single.truth.json"},
  {"group":"memory","trace":"$RUN/memory.jsonl","truth":"$S/survey.truth.json"}
]
EOF
python3 evaluation/compare_planners.py "$RUN/compare.json"
```

上述示范仅检查指标格式。正式比较时各组需使用相同场景和轮数，可通过复制 v2 并设置 `budget.depth=0` 禁止任务拆分。推荐固定模型、工具和时间后交叉比较无分解、按需分解、有无经验。所有真值文件仅用于运行后的独立打分。

`complete` 为通过结构验收的运行数，`all_correct` 还要求所有被评字段正确。`field_accuracy` 对各次运行的字段正确率取平均。`response_p95_ms` 只统计已返回的有效决策，另记超时、请求失败与日志中断。图像类开放文本建议人工评审，默认评分器严格比较数据类型和数值。

## 3　复用 C++ 解析器和 ROS 视觉检查

每个 ROS 终端先进入仓库。首次使用按下面方式构建隔离目录。若只需要校验 v1，可从构建命令中移除 `yolip`。运行相机夹具需要已安装可用的 OpenCV、cv_bridge、NumPy 和 yolip 依赖。

```bash
cd ~/ros2/Quadcopter
source /opt/ros/humble/setup.bash
colcon --log-base build/adaptive-dev/log build \
  --build-base build/adaptive-dev/build --install-base build/adaptive-dev/install \
  --packages-up-to mission_planner yolip --cmake-args -DBUILD_TESTING=OFF
```

**三个终端共用的环境**　选择没有其他控制节点的独立 ROS 域。

```bash
cd ~/ros2/Quadcopter
source /opt/ros/humble/setup.bash
source build/adaptive-dev/install/setup.bash
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1
```

**终端 A**　发布 10 Hz 合成图像，画面中有两个黄色圆形。

```bash
python3 mission_planner/test/camera_fixture.py
```

**终端 B**　运行现有视觉服务。

```bash
ros2 run yolip scene_analyzer --ros-args -p image_topic:=/planner_test/image
```

**终端 C**　先检查 v1 和 v2，再单独获取 C++ 回执。

```bash
ROS_RUN=$(mktemp -d)
ros2 run mission_runner mission_runner --validate tasks/example_flight.json
ros2 run mission_planner mission_planner validate tasks/semantic_inspect.json --cpp
ros2 run mission_runner mission_runner --report "$ROS_RUN/inspect.json" tasks/vision_inspect.json
cat "$ROS_RUN/inspect.json"
```

期望 `phase=succeeded`，`completed=total=1`，`observation.count=2`，图像大小 320×240。`objects` 中应有两个带质心与像素范围的候选，时间戳随新帧递增。若文件已存在，改用新的路径。

接着启动支持 Schema 的本地模型服务，再执行下面的命令。

```bash
ros2 run mission_planner mission_planner run tasks/semantic_inspect.json \
  --ros --model local --endpoint http://127.0.0.1:8080/v1/chat/completions \
  --trace "$ROS_RUN/inspect.jsonl"
ros2 run mission_planner mission_planner summary "$ROS_RUN/inspect.jsonl" \
  --truth tasks/semantic/inspect.truth.json
```

期望两次及以上独立观测支持 `count=2`。若直接检查通过而规划器失败，区分模型返回格式、规划器的 `refs` 引用和 C++ 的设备回执。日志内的 `receipt.result.run_id` 对应 `$ROS_HOME/mission_history` 或 `~/.ros/mission_history` 中的 C++ 日志。

**一次性任务测试**　`tasks/semantic_sequence.json` 默认也只引用 `vision_inspect.json`，不含运动。先验证无授权开关时拒绝，然后使用该只读示例检查一次回执。

```bash
ros2 run mission_planner mission_planner run tasks/semantic_sequence.json --ros --model local
ros2 run mission_planner mission_planner run tasks/semantic_sequence.json \
  --ros --allow-sequence --model local --trace "$ROS_RUN/once.jsonl"
```

第一条预期返回 2。第二条由执行模型选择 `execute_once` 后，C++ 成功回执自动填入 `inspection_receipt`。如果模型选择停止，核对日志中的决策。不要把该开关作为所有任务的默认值。换成飞行序列后会真实调用配置的 ROS Action。上层不会自动重试设备动作，也没有重启后跨进程去重或硬实时保护。

原版视觉 Agent 的 A/B/C 回归另见仓库内 `support/doc/MISSION_AGENT.md`。本手册的 ROS 测试无需启动 `decide_mission` 服务。

## 4　MissionBench 仿真观察

本阶段使用 [MissionBench 的 AirSim 服务接口](https://github.com/FraunhoferIVI/MissionBench/blob/master/airsim_api_server.py)。需要自行按其项目说明启动对应版本的 Cosys-AirSim 场景与 API 服务，确认已经初始化一个可控仿真回合。规划器只请求本机 `/step`，不自动下载环境、调用 `/reset`、重放设备动作或运行官方评分。

在阶段 1 的终端执行。复制示例，根据当前仿真场景修改两个预设视角。先核对服务坐标系、偏航单位和视角是否可用。默认端口写作 5001，可替换为实际值。

```bash
cp "$S/missionbench.json" "$RUN/mb.json"
# 修改 "$RUN/mb.json" 的两个仿真 pose，并设置 VLM_MODEL 和 VLM_URL
python3 -m mission_planner run "$RUN/mb.json" \
  --missionbench-port 5001 --model "$VLM_MODEL" --endpoint "$VLM_URL" \
  --trace "$RUN/mb.jsonl"
python3 -m mission_planner summary "$RUN/mb.jsonl"
```

核对每次返回的 `pose` 和 `image_sha256`。最近三个观测的图片会随决策上下文提交给模型。任务需要同时引用两个来源才能提交共同地标，无法辨认时应允许退出。服务报告碰撞、缺少碰撞状态或 PNG 缺失时应终止。日志只保留摘要与哈希，复查原图需要保留仿真服务生成的图像。

此处验证的是预设观察点选择和多图判断。与官方自由导航任务比较时需单列可用技能、传感器信息和评分条件。若要测不同模型，先在仿真端把每轮的初始条件恢复一致。

## 5　提取经验并准备训练资料

```bash
python3 -m mission_planner export "$RUN/survey.jsonl" "$RUN/review"
ls "$RUN/review"
```

- `memory.draft.json` 包含工作流程、已分解子目标和工具说明。先人工审阅，删除具体编号和答案，改写成带适用条件的通用经验。另存后通过 `--memory` 加载。按技能集合匹配，最多传入六条。
- `samples.jsonl` 每条包括模型角色、系统提示、输入上下文、Schema、输出与整次任务结局。默认 `reviewed=false`。先按独立真值和执行记录判断决策质量，再决定是否纳入训练。失败样例单独保留。导出不会训练模型。
- 夹具的预设输出仅用于调试。采集教师模型数据要移除 `--script`。盲测题的真值、后续观测和同题执行示范应与开发数据隔离。

## 故障定位与记录

| 现象或代码 | 优先检查 |
|---|---|
| `MODEL_HTTP_ERROR`、`INVALID_MODEL_RESPONSE` | 地址、密钥、模型名称、`json_schema` 和嵌套 `anyOf` 支持 |
| `INVALID_DECISION` | 检查最后一条 `request` 的动态 Schema。工具可能已经没有次数或证据不足 |
| `NO_PROGRESS`、`DECISION_BUDGET` | 查看剩余输出、全局预算、是否还有补观测机会 |
| `ACTION_UNAVAILABLE`、`UNKNOWN_EXECUTION` | 核对 ROS 域、服务可见性、C++ 日志与设备实际状态。不要盲目重发 |
| `STALE_OBSERVATION` | 检查相机时间戳、ROS 时钟及重复帧 |
| `summary` 成功但独立评分失败 | 分开记录任务格式通过与语义错误，检查观测是否充分 |

每次实验建议登记模型与量化版本、硬件、任务文件、场景号、经验版本、是否启用分解、人工修改时间、正确字段、错误来源、总耗时与超时次数。`run` 和 `summary` 的退出码 0 表示完成且所选评分通过，1 表示未完成或答案错误，2 表示参数、配置或加载异常。按 Ctrl+C 等外部中断可能只留下部分轨迹。
