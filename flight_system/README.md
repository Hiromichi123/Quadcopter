# 五层飞行架构与 Agent 接入

本次从 `305a984` 恢复命名参数、控制动作和分层职责。控制层链接 `core::flight_control` 即可使用。可选的 `flight_system` 包负责将同一份 C++ 实现提供给 Python 仿真适配器。

| 层 | 代码入口 | 职责 |
| --- | --- | --- |
| L0 公共类型 | [layer0_common](../core/include/core/layer0_common/)、[data](../core/include/core/data/) | Target、Velocity、Path、DroneState、具名参数及独立时间戳 |
| L1 HAL | [DroneHAL](../core/include/core/layer1_hal/drone_hal.hpp) | 缓存定位、视觉、DVS 样本，通过注入回调发布位置或速度，支持平面模式 |
| L2 控制 | [FlightController](../core/include/core/layer2_control/flight_controller.hpp) | 位置设定点、速度 PID、定时速度、路径、到位检查 |
| L3 任务 | [mission_runner](../mission_runner/README.md) | 在执行前校验 v1 计划，按回执推进步骤，处理视觉分支 |
| L4 系统 | [FlightSystem](../core/include/core/layer4_system/flight_system.hpp) | 管理飞行会话、控制权交接、保持、故障和落地确认 |
| Agent | [mission_planner](../mission_planner/README.md) | 按证据选择 v2 技能，调度已有 L3 JSON 任务 |

L3 通过 ROS 2 Action 发出请求。AirSim 的 [bridge.py](../support/optional/airsim/bridge.py) 在同一进程内调用 L4 和 L2，将 L1 的世界系速度转换为 AirSim NED 命令。bridge 仍负责解锁、起降 RPC、碰撞、场地约束和保护降落。系统收到落地确认后才回到 Grounded。模型不直接发布速度。

## 旧 C++ 调用迁移

保留 `core/target.hpp` 等已有包含路径。数据类型和控制类在 `core` 命名空间，Target 和 Velocity 使用米、秒、弧度，支持圆括号构造和公共字段。Path 为 `std::vector<Target>`，以 `push_back` 添加航点，执行时不会修改路径。旧 ROS 消息转换、MAVROS 自动解锁和比赛任务状态机未引入。

```cmake
find_package(core REQUIRED)
target_link_libraries(my_target PRIVATE core::flight_control)
```

```cpp
#include "core/layer1_hal/drone_hal.hpp"
#include "core/layer2_control/flight_controller.hpp"

core::ControlStatus visit(core::DroneHAL& hal) {
    core::FlightController flight(hal, hal);
    using namespace core::fly_to_target_pid_args;
    return flight.fly_to_target_pid(
        target = core::Target{4.f, .5f, 1.5f, 0.f},
        stable_time_sec = .5f, timeout_sec = 10.f, frame_rate = 20);
}
```

- 构造 HAL 时提供速度回调，使用 `fly_to_target` 或 `fly_by_path` 时另需位置回调。只提供速度输出的后端使用 `fly_to_target_pid`。调用前从独立线程持续向 `hal.update(LocalizationContext)` 提交样本。
- `fly_by_velocity` 发送一次世界系速度。`fly_by_vel_duration` 在垂直速度为零时保留旧版高度修正。L4 的 `track` 接受机体系前、左、上速度，按偏航转为世界系，不额外修正高度。平面模式忽略 Z 轴，差速运动学仍由相应平台处理。
- 阻塞方法返回 ControlStatus，路径遇到失败立即中止。单线程 Action 回调使用 `start_target` 或 `start_velocity` 加 `tick`，所有控制操作由同一个线程串行驱动。取消调用 `cancel`。切换 PID 配置会清空积分和微分历史。
- 控制周期用本地单调时钟，样本时间使用 `received_at`。默认过期阈值 0.5 秒，重复样本不会累计稳定时间。定位失效、超时或取消会请求零速度。控制器依赖调用方继续驱动 tick，设备本身仍需具备失联保护。
- 仿真适配器的速度反馈用于水平阻尼。控制增益和速度上限在 [Bridge 初始化](../support/optional/airsim/bridge.py) 中配置。等待模型期间保持上一目标，超时或超过允许漂移量由桥接器处理。

## 构建与离线验证

ROS 2 Humble 工作区需要 pybind11-dev、python3-dev 和 ament_cmake_python。测试从仓库根目录运行。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner flight_system --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
python3 -c 'from quad_flight import FlightSystem'
ctest --test-dir build/core --output-on-failure
ctest --test-dir build/flight_system --output-on-failure
PYTHONNOUSERSITE=1 python3 support/optional/airsim/bridge_integration.py
PYTHONPATH=mission_planner python3 -m unittest discover -s mission_planner/test
```

[控制自测](../core/test/flight_control_selftest.cpp) 验证具名参数、PID、失效和时间语义。[会话测试](test/session.py) 读取 2025 任务，在简单运动学模型中执行两条预选复核路线和一条静态航线。视觉步骤只验证等待期间的位置保持。

[ROS 集成测试](../support/optional/airsim/bridge_integration.py) 从 2025 示例取出起飞、首个航点和降落三步。测试使用随机命名空间、独立的 Fast DDS 回环配置和内存 RPC 替身。无需启动 UE、模型或接触设备。WSL 上测试配置将 DDS 报文上限设为 1400 字节，仅在测试进程中生效。

真实 UE 动力学复测需要先在相同的仿真容器内重新构建并加载 flight_system。见 [AirSim 试飞说明](../support/optional/airsim/README.md)。Gazebo 与 PX4 SITL 见 [H25 联调入口](../support/optional/edge_h25/README.md)。实体机使用独立的 [AGX 台架入口](../support/optional/airframe_bench/README.md) 核对定位、相机和心跳，尚未开放真机控制输出。
