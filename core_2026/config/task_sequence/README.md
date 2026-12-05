# TaskSequence JSON

`TaskSequence` 是线性任务的结构化输入。配置声明目标平台，解析器检查版本、字段、动作适用范围和数据类型，并返回带类型的步骤。数据模型位于 `core_2026/data/task_sequence.hpp`，解析接口位于 `core_2026/task_sequence_parser.hpp`。任务游标和设备状态由各自的执行器管理。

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

位置、角度和时间分别用米、弧度和秒。地面速度使用机体系，地面航点以 `frame_id` 标明坐标系。飞机动作沿用现有 ROS 2 Action 的坐标和完成约定。设备适配器负责实际坐标系、运动限制、准备状态和安全检查。

`load_task_sequence(path)` 读取文件，`parse_task_sequence(stream)` 读取流。CMake 消费者使用 `find_package(core_2026 REQUIRED)` 并链接 `core_2026::task_sequence`。接口头和数据模型只依赖标准库，解析库使用 JsonCpp。

已有的 `{"mission_id": "...", "steps": [...]}` 飞行文件仍可读取，支持原有四种飞行动作。旧 Web 的 `name/type/confirm` 配置需要按新版示例转换。当前飞行执行器使用共用解析器，执行范围仍为原有四种飞行动作。差速轮、四足狗、通用等待和视觉步骤已定义解析能力。新增动作时增加步骤类型和解析注册项，再由相应平台实现执行能力。
