# 找到黄色圆形并悬停

[示例任务](../../tasks/vision_find_hold.json) 把寻找、对准和悬停写成一个 `vision` 步骤。任务假定平台已具备保持位置的能力，示例没有起飞、降落或搜索航线。默认使用颜色和形状筛选。增加 `"label": "黄色圆形"` 并启用中文 CLIP 后，语义头也会参与筛选。

## 三条执行路径

| 场景 | C++ 观察到的事件 | 下一步 | 正常完成时的 LLM 调用次数 |
| --- | --- | --- | --- |
| A 唯一目标 | `TARGET_ACQUIRED` | 通过短时速度 Action 对准，稳定后请求并确认悬停 | 0 |
| B 两个候选 | `HOLD_CONFIRMED` → `TARGET_AMBIGUOUS` | 模型选择候选 ID，C++ 校验后在新帧关联原目标，确认后才移动 | 1 |
| C 接近中丢失 | `LOCAL_RECOVERY` → `HOLD_CONFIRMED` → `RECOVERY_FAILED` → `TARGET_LOST` | 模型提议重新搜索，C++ 校验计划，重新观察、对准并确认悬停 | 1 |

C 在第一次丢失时就先请求悬停，接着观察两帧。如果目标恢复，重置 PID 后继续，模型调用次数为 0。两帧都无法关联才进入决策。丢帧、错误相机、过期画面和推理异常不会被当成“本帧没有目标”。运动后发生这类异常时，执行器会尝试限时悬停并终止任务。

`select: unique` 才触发多目标决策。明确指定了 `rightmost` 等策略时由 C++ 选择。首次搜索最多观察 3 帧。重新搜索只在原地取新帧，前一轮的候选 ID 失效。新目标满足原查询即可，无法保证遮挡前后是同一个物理对象。若任务必须确认身份，需要设备侧提供持久跟踪信息。

## 阅读顺序

1. [中文指令解析](../yolip/yolip/scripts/visual_plan.py) 和 [JSON 解析器](../../core/src/task_sequence_parser.cpp) 把目标、时限和悬停时长编译成 `VisualStep`。`hold_sec` 默认为 1，范围为大于 0 且不超过 30，并须小于步骤时限。
2. [执行循环](../../mission_runner/src/find_and_hold.cpp) 调用 [ROS 适配器](../../mission_runner/src/ros_action_step_executor.cpp) 观察图像和执行动作。[VisualServo](../../core/src/visual_task.cpp) 负责掩膜关联、稳定帧计数和 PID。等模型期间不会执行速度脉冲。
3. [MissionSupervisor](../../mission_runner/src/mission_supervisor.cpp) 持有本次运行的上下文引用、决策预算和最近 12 个事件码。它只在需要决策时生成 Schema，并通过 [DecideMission](../messages/srv/DecideMission.srv) 调用 `decide_mission`。
4. [mission_agent](../../mission_runner/scripts/mission_agent.py) 加入同类任务的历史摘要，向支持 `response_format.json_schema` 的服务请求约束解码。Python 按 Draft 7 验证结果。C++ 再次检查请求 ID、类型、字段集合、计划、范围和时限。每次工具执行后重新观察，直到成功、终止或预算耗尽。

## 工具边界

| 事件 | 合法响应示例 | C++ 约束 |
| --- | --- | --- |
| `TARGET_AMBIGUOUS` | `{"tool":"select_target","target_id":2}` | 限本次请求中的候选整数 ID，最多 16 个候选。必须在新帧通过距离、面积和唯一性校验 |
| `TARGET_LOST` | `{"tool":"replan","plan":["search","align","hold"],"search_frames":3}` | 仅此操作序列，观察上限为 2、3 或 4 帧。保留原目标、控制参数与总截止时间 |
| 两个阶段均可 | `{"tool":"stop"}` | 结束任务，保留已确认的悬停状态 |

模型没有直接调用 ROS 控制接口的权限入口。候选 ID 只对同一个 `request_id` 有效。禁止改目标、插入速度、修改航点、起降、延长期限或指定任意任务文件。无服务、超时、非法输出、预算耗尽、重新搜索未命中均终止，不会自动选择第一项。模型可以选择停止，约束解码只能保证输出形式，不能保证决策符合用户意图。

### ROS 接口与状态记录

- `analyze_scene` 返回带时间戳的候选掩膜。沿用[原视觉标定要求](VISUAL_TASKS.md#参数与时间约束)。
- `track_velocity` 执行受限的短时速度动作。设备端必须落实脉冲截止、停止和控制权切换。
- [`hold_position`](../messages/action/HoldPosition.action) 需要控制端进入定点定高模式，测量稳定持续时间达到 `stable_time_sec` 后才能返回成功，并保持到下一动作或安全控制接管。中间悬停要求稳定 0.2 秒，最终使用 `hold_sec`。没有服务时预检失败。收到目标、零速度和已稳定悬停是不同的状态。
- [`mission_status`](../messages/msg/MissionStatus.msg) 发布版本、时间戳、运行 ID、任务 ID、事件序号、步骤 ID、已完成步数、总步数、阶段、事件码、消息、`needs_decision` 和附加 JSON。外层步骤成功才增加 `completed`。状态为可靠传输，发布者存活期间缓存最近 64 条。解析失败发生在创建运行上下文之前，走 CLI 报错。
- `history_dir` 默认为 `$ROS_HOME/mission_history`，未指定 ROS_HOME 时使用 `~/.ros/mission_history`。执行器按运行 ID 写 JSONL，包含事件、关键动作参数、请求上下文、Schema 和已接受决策。Agent 从最近 32 份日志中读取最多 3 条同目标、同原因的工具和结局摘要，不跨任务复用候选 ID。两端应指向同一目录。日志长期保留，含目标信息，需按部署环境管理。回放只复核事件与决策，不重发 Action 或重新推理。

## 构建与回放

从仓库根目录执行。Agent 和回放依赖 `python3-jsonschema`。测试使用 ROS 2 Humble、NumPy 1.x、cv_bridge 和 OpenCV。建议使用独立的 ROS 域。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner yolip
source install/setup.bash
ros2 run yolip visual_plan '找到黄色圆形并悬停' > /tmp/find_hold.json
ros2 run mission_runner mission_runner --validate /tmp/find_hold.json

python3 -m unittest discover -s mission_runner/test -v
python3 mission_runner/test/agent_integration.py --history build/agent-test
ros2 run mission_runner mission_agent --replay "$(ls -t build/agent-test/*.jsonl | head -1)"
```

基础集成测试使用随机 ROS 命名空间、合成相机、真实分割和 C++ PID、模拟控制 Action 与可控决策服务。场景 B 的两个目标分居主点两侧，测试根据选中候选检查运动方向。场景 C 在第一条接近指令后隐藏目标，连续三帧丢失，重新搜索的第一帧仍不可见，第二帧才恢复。还覆盖短暂丢失、B 后再出现 C、预算耗尽、非法 ID、额外字段、重复字段、错误计划、过期响应、悬停失败、停止、选中后消失、搜索耗尽、超时与离线。

### 使用本地模型复测

先按[视觉指南](VISUAL_TASKS.md)准备 CN-CLIP RN50 权重和依赖，并在本机启动支持 JSON Schema 的聊天服务。以下命令会启动独立的测试 Agent，无需另开决策节点。参数中的模型名和缓存目录须与本机一致。

```bash
OMP_NUM_THREADS=2 MKL_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE \
python3 mission_runner/test/agent_integration.py \
  --clip ~/.cache/yolip --endpoint http://127.0.0.1:8080/v1/chat/completions \
  --model local --repeat 3 --history build/agent-benchmark
```

在独立系统中，决策节点可用 `ros2 run mission_runner mission_agent --ros-args -p model:=local` 启动，默认连接上述本机地址。执行器参数 `agent.enabled` 默认 `false`。开启后每次运行共享 `agent.max_decisions`，默认 3，范围 1 至 8。每轮 `agent.timeout_ms` 默认 8000，范围 100 至 30000，并受外层任务截止时间限制。旧版视觉任务沿用原执行逻辑。

## 2026-12-16 的 WSL 测量

Ubuntu 22.04、ROS 2 Humble、仅回环的 Cyclone DDS，CPU 运行中文 CLIP RN50 和 Qwen2.5-0.5B-Instruct Q4_K_M，模型服务为本地 llama.cpp b6023。相机输入是合成的 320×240 图像，运动由短时指令更新像素位置，控制端按模拟时间完成 Action。使用同一份任务，切换 `agent.enabled`，每格 3 次。时间为中位数，取自 `metrics.json` 的运行时长和决策请求至校验通过的时长。

| 场景 | 静态完成 | Agent 完成 | 静态耗时 | Agent 耗时 | 每次 LLM 调用 | 决策耗时 |
| --- | --- | --- | --- | --- | --- | --- |
| A 唯一目标 | 3/3 | 3/3 | 3.065 s | 3.032 s | 0 | 0 |
| B 两个候选 | 0/3 | 3/3 | 0.589 s | 6.329 s | 1 | 1.934 s |
| C 持续丢失 | 0/3 | 3/3 | 0.810 s | 5.688 s | 1 | 2.186 s |

静态 B、C 已确认悬停，随后因没有决策者退出，未完成目标。两组中断点不同，不能将总时长之差直接当成模型开销。B 的三轮都选择了候选 1，C 的三轮都提交了最多观察 3 帧的计划，第二帧找回目标。A 的两种模式都执行 6 条控制 Action，差异属于本次计时波动。这里只覆盖固定的合成场景，不能据此推算真实环境成功率。

调试时，早期提示下模型曾选择 `stop`，执行器保留悬停并退出。补充原地搜索语义并让工具名先解码后重新测量。CPU 推理也曾出现超过 2 秒的旧帧，执行器拒绝执行。上表使用预热后的模型和受限线程数。夹具的帧龄上限为 2 秒，单次决策超时 12 秒，均为测试配置。实际节点默认帧龄上限仍为 0.5 秒。

## 实机验证状态

此次未接入飞控或相机，也未做飞行动力学仿真。仓库定义了 `HoldPosition` 合约并提供测试服务，真实设备侧还需要实现这一 Action。建议按同一验收表分阶段核对。

| 验证阶段 | 需要记录的证据 |
| --- | --- |
| 台架与相机 | 真实标定、时间同步、CLIP 预热后帧龄分布、错误流及过期帧的拒绝记录 |
| 控制器在环 | 飞控模式与位置测量证明悬停确实保持，决策超时不解除保持，控制权可由安全控制接管 |
| 授权测试环境 | 在相同初始条件下重复 A/B/C，保存状态、飞控遥测、动作结果和相机时间戳，分别统计成功率、丢失恢复率和决策耗时 |

JSONL 的 `HOLD_CONFIRMED` 仅代表设备服务返回成功。实机验收要把它与独立定位和飞控遥测对齐。
