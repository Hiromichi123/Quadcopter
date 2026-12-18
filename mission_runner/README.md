# 线性任务与视觉决策

`mission_runner` 在启动时读取并校验完整的 JSON 任务，按 `steps` 的数组顺序发送 ROS 2 Action。飞行动作需要 Action 成功且结果中的 `success` 为真。视觉步骤按返回掩膜选择分支或生成子动作，所有子动作成功后才推进外层游标。服务器拒绝或返回失败时，进程报错退出。控制层负责兑现 Action 的超时、到位与完成语义。

在已加载 ROS 2 Humble 的工作区根目录构建：

```bash
colcon build --packages-up-to mission_runner
source install/setup.bash
```

运行需要单独启动实现下表 Action 的控制节点。动作名是相对名称，支持通过 ROS 2 命名空间或重映射接入控制节点。完成整个任务时退出码为 `0`。

```bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```

支持 [TaskSequence v1](../core/config/task_sequence/README.md) 的 `aircraft` 配置，也兼容顶层为 `mission_id` 和 `steps` 的旧飞行 JSON。每步包含 `action` 和相应的必填字段。多余字段或执行器尚未实现的动作会在派发前报错。发出的 Action 目标使用 `任务ID/步骤序号` 作 `task_id`，步骤从 1 开始，`priority` 固定为普通任务优先级 4。

| `action` 和默认 Action 名称 | 必填字段 |
| --- | --- |
| `takeoff` | `target_altitude`、`timeout_sec` |
| `go_to_target` | `x`、`y`、`z`、`yaw`、`timeout_sec`、`stable_time_sec` |
| `track_velocity` | `vx`、`vy`、`vz`、`yaw_rate`、`duration_sec` |
| `land` | `timeout_sec` |
| `vision`（感知端 `analyze_scene`） | `operation`、`target` 和操作专属参数 |

使用 `ros2 run mission_runner mission_runner --validate tasks/vision_land.json` 可只校验任务文件。视觉步骤的分支、PID、地标绕行、降落条件及标定方法见 [视觉任务实现指南](../support/doc/VISUAL_TASKS.md)。

距离用米，角度用弧度，时长用秒。目标坐标系和速度指令坐标系沿用控制端 Action 的约定。样例展示配置结构。

## 执行上下文

共用解析器生成 `TaskSequence`，飞行入口校验平台及步骤后生成 `MissionPlan`，并初始化一次 `MissionContext`，其中包含任务 ID、已校验的步骤和当前步骤游标。执行器的 `prepare(const MissionContext&)` 和每次 `execute(const MissionContext&)` 接收同一个上下文。执行成功后由顺序循环前移游标。失败时游标停在失败步骤。

ROS 2 适配器读取当前步骤并构造对应的 Action Goal。相机、定位及 DVS 按各自的节奏更新，由控制或感知端的适配器管理。

## 任务反馈与可选 Agent

执行器在 `mission_status` 发布带运行 ID、事件序号、步骤进度和决策标志的 [MissionStatus](../support/messages/msg/MissionStatus.msg)。默认保存 JSONL，可用 `ros2 run mission_runner mission_agent --replay <文件>` 离线检查。

[找到黄色圆形并悬停](../tasks/vision_find_hold.json) 需要 `analyze_scene`、`track_velocity` 和可持续保持位置的 `hold_position`。默认关闭 Agent。启用后，唯一目标仍由 C++ 处理。只有候选歧义或跟踪丢失且本地恢复失败时，才向 `decide_mission` 请求决策。详见[运行方式、接口边界和对照实验](../support/doc/MISSION_AGENT.md)。

## 上层规划器回执

通过 `mission_runner --report <新文件> <v1任务>` 获取结构化结果。解析成功并完成初始化后，执行器记录任务状态、已完成步数、末次下发与确认动作、设备失败信息以及最近一次检查观测。运行过程中断或回执缺失时不能推断设备是否完成动作。

`planner.node_id` 标识上层节点，`planner.timeout_ms` 限制等待和后续派发，默认 0 沿用原行为。保护性悬停可能跨过外层时限。详见[任务树与工具](../mission_planner/README.md)和[分阶段测试](../support/doc/ADAPTIVE_PLANNER_TESTS.md)。
