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
