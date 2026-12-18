# TaskSequence JSON

`TaskSequence` 是线性任务的结构化输入。配置声明目标平台，解析器检查版本、字段、动作适用范围和数据类型，并返回带类型的步骤。数据模型位于 `core/data/task_sequence.hpp`，解析接口位于 `core/task_sequence_parser.hpp`。任务游标和设备状态由各自的执行器管理。

新版顶层包含四个必填字段：

| 字段 | 语义 |
| --- | --- |
| `version` | JSON 格式版本，目前为整数 `1` |
| `task_id` | 非空任务标识 |
| `platform` | `pwm_differential`、`quadruped` 或 `aircraft` |
| `steps` | 非空步骤数组，按顺序排列，每步含 `action` |

| 平台 | 动作 | 参数 |
| --- | --- | --- |
| 通用 | `wait` | `duration_sec`，可为零 |
| 通用 | `detect_region` | `region_id`，1 至 65535 的整数 |
| 差速轮、四足狗 | `drive_to` | `x`、`y`、`frame_id`、`timeout_sec`。可选 `yaw`，省略表示终点航向不限 |
| 差速轮、四足狗 | `drive_velocity` | `vx`、`yaw_rate`、`duration_sec`。可选 `vy`，默认零。差速轮要求 `vy` 为零 |
| 四足狗 | `check_stand` | `timeout_sec` |
| 四足狗 | `set_posture` | `posture` 为 `standing`、`locomotion` 或 `resting`。可选 `settle_sec`，省略时由适配器决定 |
| 飞机 | `takeoff` | `target_altitude`、`timeout_sec` |
| 飞机 | `go_to_target` | `x`、`y`、`z`、`yaw`、`timeout_sec`、`stable_time_sec` |
| 飞机 | `track_velocity` | `vx`、`vy`、`vz`、`yaw_rate`、`duration_sec` |
| 飞机 | `land` | `timeout_sec` |
| 飞机 | `vision` | `operation` 和 `target`，条件动作、绕行和对准参数见 [视觉任务实现指南](../../../support/doc/VISUAL_TASKS.md) |

位置、角度和时间分别用米、弧度和秒。地面速度使用机体系，地面航点以 `frame_id` 标明坐标系。飞机动作沿用现有 ROS 2 Action 的坐标和完成约定。设备适配器负责实际坐标系、运动限制、准备状态和安全检查。

`load_task_sequence(path)` 读取文件，`parse_task_sequence(stream)` 读取流。CMake 消费者使用 `find_package(core REQUIRED)` 并链接 `core::task_sequence`。接口头和数据模型只依赖标准库，解析库使用 JsonCpp。

`vision.find_and_hold` 使用原有目标筛选字段。可选的 `hold_sec` 默认为 1 秒，要求大于 0、不超过 30 秒并短于 `timeout_sec`。运行时需要设备端实现 `hold_position`。Agent 策略由 ROS 参数配置，见[示例与验证](../../../support/doc/MISSION_AGENT.md)。

已有的 `{"mission_id": "...", "steps": [...]}` 飞行文件仍可读取，支持原有四种飞行动作。旧 Web 的 `name/type/confirm` 配置需要按新版示例转换。当前飞行执行器使用共用解析器，C++ 版本支持原有四种飞行动作和 v1 的 `vision` 扩展。差速轮、四足狗、通用等待和视觉步骤已定义解析能力。新增动作时增加步骤类型和解析注册项，再由相应平台实现执行能力。
