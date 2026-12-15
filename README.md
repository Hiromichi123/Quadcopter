# Quadcopter · ROS 2 机器人任务与控制

[English](README.en.md)

Quadcopter 最初用于四旋翼飞行控制，现有工作区提供跨平台任务描述、ROS 2 Action 调度、定位与视觉接口，以及地面导航和安全检查。任务 JSON 支持无人机、差速底盘与四足平台。当前 `mission_runner` 派发无人机动作，由设备侧 Action 服务端执行。

## 系统架构

```text
tasks/*.json → core 的 TaskSequence 解析器 → mission_runner
                                                 ↓ ROS 2 Action
                                           设备侧控制适配器

传感器 → ros2_tools / vision_py / yolip → 状态、观测与局部地图
设备侧 Web 控制台 ↔ 原设备网关 ↔ 遥测、相机和任务话题
```

`core` 导出 C++17 数据类型和状态、指令、视觉接口。定位快照携带坐标系与源时间戳，接收时间可用于有效期检查。解析目标 `core::task_sequence` 使用 JsonCpp。地面导航模块包含到点控制、足迹扫掠、局部轨迹选择和恢复算法。

| 组件 | 用途 |
| --- | --- |
| [core](core/config/task_sequence/README.md) | 通用接口、数据上下文、任务格式和跨平台示例 |
| [tasks](tasks/example_flight.json) | 仓库根目录的任务配置与飞行示例 |
| [mission_runner](mission_runner/README.md) | 校验完整任务，按 JSON 顺序派发飞行动作 |
| [messages](support/messages/) | 飞行动作、区域识别和实例分割 Action |
| [ros2_tools](support/ros2_tools/NAVIGATION.md) | 定位、点云与里程计对齐、避障地图和速度安全检查 |
| [cv_tools](support/cv_tools/)、[vision_py](support/vision_py/)、[yolip](support/yolip/README.md) | 相机与视觉工具，含按需区域识别 |
| [协同接口](support/optional/cooperation_interfaces/README.md) | 按需构建的多平台协同消息与 Action |
| [JXG Web](support/optional/jxg_web_server/README.md) | 桌面与移动控制台、设备侧 HTTP/WebSocket 网关 |

## 环境与构建

工作区以 Ubuntu 22.04 和 ROS 2 Humble 为基线。核心使用 C++17、CMake、ament 和 JsonCpp，任务执行器依赖 ROS 2 Action。相机与感知依赖按包安装，使用 RealSense 相机时需要对应 SDK。部署到飞控时，准备能实现仓库 Action 接口的设备侧适配器。

在 ROS 2 工作区根目录运行以下命令。改动 launch 或 Python 文件较频繁时，可用 `--symlink-install` 进行开发。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner
source install/setup.bash
```

下游 CMake 项目可以选择接口目标或任务解析目标。

```cmake
find_package(core REQUIRED)
target_link_libraries(my_target PRIVATE core::core core::task_sequence)
```

## 快速开始

将任务 JSON 放在仓库根目录的 `tasks/`。所需的 Action 服务端启动后，从仓库根目录传入配置路径。执行器仅在收到成功结果后派发下一步。

```bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```

任务字段、平台支持和运行细节见 [TaskSequence 格式](core/config/task_sequence/README.md) 与 [mission_runner 使用说明](mission_runner/README.md)。定位、避障地图和安全检查见 [地面导航说明](support/ros2_tools/NAVIGATION.md)。

## 视觉任务与结构化指令

C++ 执行器通过 `analyze_scene` 获取带时间戳的实例掩膜，支持[单帧统计](tasks/vision_inspect.json)、[条件分支](tasks/vision_branch.json)、[PID 对准](tasks/vision_align.json)、[地标绕行](tasks/vision_bypass.json)和[对准后降落](tasks/vision_land.json)。默认按颜色和形状分割，可选用 YOLO 实例分割、中文 CLIP 或 Qwen 视觉服务。

下面的命令将中文指令转换为任务 JSON 并校验，验证过程无需相机或飞控。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner yolip
source install/setup.bash
ros2 run yolip visual_plan '统计画面里黄色圆形的数量和分布' > /tmp/quad_plan.json
ros2 run mission_runner mission_runner --validate /tmp/quad_plan.json
```

运行视觉任务需要启动 `scene_analyzer` 并接入图像源。对准和绕行需要下视相机标定，绕行还需要同步定位与地面标高。模型配置、动作约定和模拟测试见[视觉任务实现指南](support/doc/VISUAL_TASKS.md)。

## JXG Web 控制台

JXG Web 提供桌面和移动端页面，覆盖相机视频、遥测、地图、任务页面和设备管理。C++ 后端提供 HTTP/WebSocket 网关，并按设备依赖接入 WebRTC、语音和板端编码。Web 工程位于 `support/optional/jxg_web_server/`，由独立的 CMake 构建入口管理。

```bash
python3 support/optional/jxg_web_server/tools/prepare_vendor.py
python3 -m http.server 8080 --bind 127.0.0.1 --directory support/optional/jxg_web_server/web
```

本地预览可访问桌面页 `http://127.0.0.1:8080/` 和移动页 `http://127.0.0.1:8080/mobile.html`。遥测、视频和任务下发需要设备侧服务。当前 Web 任务页面通过原设备的 ROS Topic 协议通信。构建依赖和部署资源见 [JXG Web 文档](support/optional/jxg_web_server/README.md)。

## Gazebo 仿真与视觉测试

![新版 JXG Web 仿真控制台，左侧显示仓库和过道相机，右侧调节吊灯、日光和曝光](support/doc/images/gazebo/console.png)

Gazebo Classic 11 负责物理仿真。桌面浏览器用 Three.js 显示实时场景，可放置模型、查看碰撞体、调节环境光，并在同一相机位姿下批量采集不同光照的图像。

在装有 Gazebo Classic 11 的 Linux 或 WSL 环境中，从仓库根目录启动仿真服务。

```bash
./support/optional/jxg_web_server/tools/gazebo_web.sh
```

打开[本地仿真控制台](http://127.0.0.1:18771/?gazebo)，选择 **warehouse.world · 拱顶仓库 / 4 × 20 m**，点击“加载世界”。示例依赖 PX4 的 `shelves_high2` 模型。选择 Three.js 过道相机可观察窗光和吊灯变化，Gazebo 原生相机保留世界文件中的灯光设置。

| 仓库外观 | 俯视剖面 |
| --- | --- |
| ![弧形屋顶、侧窗与卷帘门](support/doc/images/gazebo/exterior.png) | ![四排 20 米货架与过道布局](support/doc/images/gazebo/layout.png) |

[查看过道相机原图](support/doc/images/gazebo/aisle.png) · [安装依赖、地图路径和采集说明](support/optional/jxg_web_server/README.md)

## 开发与维护

使用 `colcon list` 检查包发现情况，使用 `colcon test --packages-select core ros2_tools` 运行 C++ 导航和安全测试。Python 模块遵循 PEP 8。仓库的日常开发在 `main` 上进行。

旧版分层控制、安装手册、历史启动流程和更早的 Rust 指南保存在 [原中文 README](https://github.com/Hiromichi123/Quadcopter/blob/305a984/README.md)。原控制实现的设计说明见 [历史重构记录](support/doc/REFACTOR.md)。

维护者为 **Hiromichi123**。问题和改进可通过 GitHub Issues 提交。各包的许可证声明见各自的 `package.xml`。感谢 ROS 2 社区及 ros2-rust、PX4 和 MAVROS 项目。
