# Quadcopter C++ 接口库

[English](README.en.md)

`core_2026` 提供 C++17 接口头文件和独立的 `TaskSequence` JSON 解析库。接口头文件只依赖标准库，解析库使用 JsonCpp。ROS 2 工作区通过 ament 安装和导出两个 CMake 目标。

| 位置 | 内容 |
| --- | --- |
| `core_2026/include/core_2026/` | 数据类型和抽象接口 |
| `core_2026/config/task_sequence/` | [跨平台任务格式及三种平台的配置示例](core_2026/config/task_sequence/README.md) |
| `tasks/` | 仓库内的任务 JSON，见[飞行示例](tasks/example_flight.json) |
| `mission_runner/` | 通过 JSON 配置并顺序派发任务，见[配置与运行说明](mission_runner/README.md) |
| `support/messages/` | 标准飞行动作、视觉消息与区域识别 Action |
| `core_2026/include/core_2026/navigation/` | [地面局部导航、避障地图与安全检查](support/ros2_tools/NAVIGATION.md) |
| `support/ros2_tools/`、`support/cv_tools/`、`support/vision_py/`、`support/yolip/` | 现有定位、相机和视觉包 |
| `support/optional/cooperation_interfaces/` | [按需构建的协同接口](support/optional/cooperation_interfaces/README.md) |
| `support/optional/jxg_web_server/` | [JXG Web 控制台和设备侧网关](support/optional/jxg_web_server/README.md) |
| `support/launch/`、`support/doc/` | 独立工具启动文件和历史资料 |

单独构建接口包。在已加载 ROS 2 Humble 的工作区根目录运行：

```bash
colcon build --packages-select core_2026
source install/setup.bash
```

下游 CMake 项目使用以下目标：

```cmake
find_package(core_2026 REQUIRED)
target_link_libraries(my_target PRIVATE core_2026::core_2026)
```

通过 `#include <core_2026/i_state_provider.hpp>` 等头文件使用 `core_2026` 命名空间中的接口。旧节点和任务启动文件已随控制实现移除。历史文档描述的是原架构。

按需识别由 `yolip` 提供，见[视觉 Action 使用说明](support/yolip/README.md)。

## 任务文件

把任务 JSON 放在仓库根目录的 `tasks/`。从仓库根目录把文件路径传给执行器。执行飞行任务前，需要启动对应的 ROS 2 Action 服务端。

```bash
colcon build --packages-up-to mission_runner
source install/setup.bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```

## 数据上下文

`core_2026/include/core_2026/data/` 按数据来源定义快照。适配器按各自收到更新的频率生成数据，消费者通过对应的 C++ 接口按需读取。

| 上下文 | 内容与使用位置 |
| --- | --- |
| `LocalizationContext` | 位姿、速度、坐标系和采样时间，由控制端通过 `IStateProvider::get_localization_context()` 读取 |
| `VisionContext` | 已处理的识别观测、相机坐标系和时间，由感知消费者通过 `IVisionProvider::get_vision_context()` 读取 |
| `DvsAvoidanceContext` | 事件相机的避障速度建议和时间，通过 `IDvsAvoidProvider::get_dvs_avoidance_context(max_age)` 按有效期读取 |

源时间用于关联同一时钟域的观测，适配器记录的单调接收时间用于计算本地数据年龄。任务步骤与相机帧分别使用[任务执行上下文](mission_runner/README.md)和[视觉上下文](support/yolip/README.md)。
