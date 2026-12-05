# Quad Rust 版本

`rust-ver` 从 `main` 派生。`rust/core` 提供任务 JSON 解析、任务执行上下文和地面到点控制算法。它可以独立构建。`rust/mission_runner` 提供 ROS 2 包 `mission_runner_rs`，通过 `rclrs` 0.8 和 `ros-env` 使用 `messages` 现有的 Action 定义。

## 任务兼容性

`version: 1` 支持 `aircraft`、`pwm_differential`、`quadruped`，也支持原有的飞行 `mission_id` 格式。任务文件仍放在仓库根目录的 [tasks](../tasks/)。

| 平台或能力 | Rust 执行支持 |
| --- | --- |
| 无人机 | `takeoff`、`go_to_target`、`track_velocity`、`land` 通过现有 ROS 2 Action |
| 通用 | `wait` 本地计时，`detect_region` 通过视觉 Action |
| 差速底盘和四足 | JSON 校验可用，地面动作需要平台适配器。当前执行器在任务开始前拒绝包含这些动作的计划 |

执行器在派发前检查计划要求的 Action 服务端，收到成功结果才推进任务上下文。视觉动作使用 `DetectRegion` 定义中的 `error_code` 判定结果。到点控制器接收独立的 `PoseSample`，通过样本序号和单调接收时间计算航向导数，可用于后续地面适配器。设备侧控制、局部轨迹与恢复、ROS 2 安全节点和 Web 网关仍沿用现有实现。

## 无 ROS 环境校验 JSON

从仓库根目录运行。Rust 最低版本为 1.85。

```bash
cargo run --locked --manifest-path rust/core/Cargo.toml -- tasks/example_flight.json
cargo test --locked --manifest-path rust/core/Cargo.toml
```

## 在 ROS 2 Humble 下构建

准备 Humble、Rust 和 `colcon-cargo`、`colcon-ros-cargo` 插件。若已配置可生成 Rust 接口的 ROS 2 underlay，加载它后构建 `messages` 及以下的执行器。已有 WSL 工作区可以复用 `~/ros2/ros2_rust/ros2` 的三个 Humble 源码仓库。以下命令从 Quad 根目录执行，在 `build/` 生成一套独立的接口环境。

```bash
source /opt/ros/humble/setup.bash
repo="$PWD"
base="$repo/build/rust"
interface_src="${ROS_INTERFACE_SOURCES:-$HOME/ros2/ros2_rust/ros2}"
mkdir -p "$base"
cd "$base"
```

若 `interface_src` 尚未准备，获取三个 Humble 源码仓库。

```bash
mkdir -p "$interface_src"
for package in rcl_interfaces common_interfaces unique_identifier_msgs; do
  git clone --branch humble "https://github.com/ros2/${package}.git" "$interface_src/$package"
done
```

生成标准接口与 Quad 的 `messages`。以下指令使用已验证的 `rosidl_generator_rs` 版本。

```bash
git clone https://github.com/ros2-rust/rosidl_rust.git
git -C rosidl_rust checkout 19d57818dab3

colcon --log-base generator-log build --merge-install \
  --base-paths rosidl_rust --build-base generator-build --install-base generator-install
source generator-install/local_setup.bash

colcon --log-base interfaces-log build --merge-install \
  --base-paths "$interface_src/rcl_interfaces" "$interface_src/common_interfaces" \
    "$interface_src/unique_identifier_msgs" "$repo/support/messages" \
  --build-base interfaces-build --install-base interfaces-install \
  --packages-select builtin_interfaces unique_identifier_msgs action_msgs rcl_interfaces \
    rosgraph_msgs std_msgs geometry_msgs sensor_msgs messages \
  --allow-overriding builtin_interfaces unique_identifier_msgs action_msgs rcl_interfaces \
    rosgraph_msgs std_msgs geometry_msgs sensor_msgs
source interfaces-install/local_setup.bash
```

构建执行器并校验示例。带 `--validate` 时仅解析 JSON。

```bash
colcon --log-base runner-log build --merge-install \
  --base-paths "$repo/rust/mission_runner" --build-base runner-build \
  --install-base runner-install --packages-select mission_runner_rs --cargo-args --locked
source runner-install/local_setup.bash

ros2 run mission_runner_rs mission_runner_rs --validate "$repo/tasks/example_flight.json"
ROS_LOCALHOST_ONLY=1 cargo test --locked --manifest-path "$repo/rust/mission_runner/Cargo.toml"
```

需要执行任务时，先启动设备侧 Action 服务端，再传入任务路径。ROS 2 命名空间等参数可以放在任务路径之后。

```bash
ros2 run mission_runner_rs mission_runner_rs "$repo/tasks/example_flight.json"
```
