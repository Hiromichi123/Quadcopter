<h1 align="center">Quadcopter</h1>
<p align="center"><strong>用 JSON 描述目标，按观测拆分任务，由 C++ 和 ROS 2 Action 执行。</strong></p>
<p align="center">
  <a href="README.en.md">English</a> ·
  <a href="#快速开始">快速开始</a> ·
  <a href="#自适应任务规划">自适应任务规划</a> ·
  <a href="#视觉任务">视觉任务</a> ·
  <a href="#电赛场地">电赛场地</a> ·
  <a href="#仿真与控制台">仿真与控制台</a> ·
  <a href="#开发指南">开发指南</a>
</p>

[![静态布局预览，从左至右为 2024 年货架、2025 年巡查区、2026 年协同场地](support/doc/images/nuedc-fields.png)](support/optional/jxg_web_server/simulation/nuedc/README.md)

**Ubuntu 22.04 · ROS 2 Humble · C++17 · Python 3.10**

Quadcopter 从四旋翼飞控项目发展而来。共用的任务格式可以描述无人机、差速底盘和四足平台的动作。当前 C++ 执行器 `mission_runner` 负责无人机任务，设备侧控制节点负责实际飞行。

## 快速开始

在仓库根目录构建执行器并校验示例。这个过程无需连接飞控或相机。构建依赖包括 ROS 2 Humble、colcon、CMake 和 JsonCpp。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner
source install/setup.bash
ros2 run mission_runner mission_runner --validate tasks/example_flight.json
```

示例包含三个步骤。飞机起飞至 1.5 米，前往局部坐标 `(1, 0, 1.5)`，到位稳定 1 秒后降落。任务文件统一放在 [tasks/](tasks/)。

<details>
<summary><strong>执行飞行示例</strong> · 需要设备侧 Action 服务</summary>

启动实现 `takeoff`、`go_to_target` 和 `land` 的控制节点，确认坐标系和飞行条件后运行下方命令。执行器会预检所需服务，每步成功后才派发下一步。

```bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```

[查看示例 JSON](tasks/example_flight.json) · [任务字段与平台支持](core/config/task_sequence/README.md) · [执行器与返回状态](mission_runner/README.md)

</details>

## 自适应任务规划

**v1 用步骤描述任务**，适合已有航线和确定的动作序列。**v2 用目标、可用技能和验收字段描述任务**。执行模型可以补充观测，遇到复杂问题时请求规划模型拆分剩余目标。两种角色可以共用一个模型，也可以分别配置。ROS 后端只执行预先登记并经 C++ 校验的 v1 任务。

下面的[两地块巡查](tasks/semantic/survey.json)演示了一次完整分解。全景中有一个跨界轮廓，近景显示两个个体分处边界两侧。只需 Python 3.10 和 `jsonschema`，无需启动 ROS、模型或设备。

```bash
export PYTHONPATH="$PWD/mission_planner${PYTHONPATH:+:$PYTHONPATH}"
S=tasks/semantic
RUN=$(mktemp -d)
python3 -m mission_planner run "$S/survey.json" \
  --fixture "$S/survey.frames.json" --script "$S/survey.script.json" \
  --trace "$RUN/survey.jsonl"
python3 -m mission_planner replay "$RUN/survey.jsonl" --truth "$S/survey.truth.json"
```

回放应得到 **A 区 2 只、B 区 1 只**。预设决策只用于检查流程。评估模型时去掉 `--script`，对照测试手册切换近景，检查结论是否随证据改变。

[规划器与 v2 格式](mission_planner/README.md) · [分阶段测试手册](support/doc/ADAPTIVE_PLANNER_TESTS.md) · [模型对比工具](evaluation/compare_planners.py) · [2027 电赛规划](support/doc/NUEDC_2027_PLAN.md)

## 视觉任务

例如，收到“在画面里最右侧的黄色圆形上方降落”时，执行器先筛选黄色圆形，再按掩膜质心选出最右侧目标。随后用连续图像修正水平位置，确认对准后才发出降落请求。

| 示例 | 视觉决策 | 执行结果 |
| --- | --- | --- |
| [场景统计](tasks/vision_inspect.json) | 单帧中有几个黄色圆形？ | 输出数量、像素位置和左中右分布 |
| [条件分支](tasks/vision_branch.json) | 是否看到了目标？ | 命中后请求悬停 1 秒，未命中则继续 |
| [寻找并悬停](tasks/vision_find_hold.json) | 有唯一目标、多个候选，还是跟踪丢失？ | C++ 负责对准和确认悬停，可选 [Agent 决策与 A/B/C 验证](support/doc/MISSION_AGENT.md) |
| [PID 对准](tasks/vision_align.json) | 目标偏离画面主点多少？ | 根据多帧误差修正水平速度 |
| [地标绕行](tasks/vision_bypass.json) | 怎样从黄色地标右侧经过？ | 将地面标记投影为三个局部航点 |
| [对准后降落](tasks/vision_land.json) | 同一目标是否连续稳定居中？ | 检查掩膜覆盖后请求降落 |

**从中文生成任务**。下面的命令只生成并校验 JSON。基础分割使用 OpenCV，模型可按需接入 YOLO 实例分割、中文 CLIP 或 Qwen 视觉服务。

```bash
colcon build --packages-up-to mission_runner yolip
source install/setup.bash
ros2 run yolip visual_plan '统计画面里黄色圆形的数量和分布' > /tmp/quad_plan.json
ros2 run mission_runner mission_runner --validate /tmp/quad_plan.json
```

实际执行需要 `scene_analyzer` 和相机图像。对准、降落和绕行需要已标定的下视相机，绕行还依赖同步定位和地面标高。地标投影适用于平面标记，三维避障由设备侧处理。[视觉任务实现指南](support/doc/VISUAL_TASKS.md) · [模型与感知节点](support/yolip/README.md)

## 电赛场地

| 年份 | Gazebo 世界 | 场地与静态起点 |
| --- | --- | --- |
| 2024 D | [立体货架盘点](support/optional/jxg_web_server/simulation/worlds/nuedc_2024.world) | 5 × 4 m，双面货架和 24 张二维码，飞机在黑色起飞方块 |
| 2025 H | [野生动物巡查](support/optional/jxg_web_server/simulation/worlds/nuedc_2025.world) | 5 × 4 m，9 × 7 栅格和五类动物，飞机在 A9B1 红圈 |
| 2026 D | [陆空协同](support/optional/jxg_web_server/simulation/worlds/nuedc_2026.world) | 4 × 5 m，飞机在 H 点，小车前沿对齐 A 线 |

在下方仿真控制台搜索 `nuedc` 即可选场。仓库包含 Gazebo 世界、贴图和 [UE 5.6 关卡生成模板](support/optional/jxg_web_server/simulation/nuedc/unreal/)。场景里的飞机和小车均为静态模型。MissionBench 适配器需要另行启动仿真服务。

[坐标与重建说明](support/optional/jxg_web_server/simulation/nuedc/README.md) · [本轮抽签记录](support/optional/jxg_web_server/simulation/nuedc/draw.json) · [MissionBench 示例](tasks/semantic/missionbench.json)

## 仿真与控制台

[![JXG Web 仿真控制台：仓库过道、实时相机和光照设置](support/doc/images/gazebo/console.png)](support/optional/jxg_web_server/README.md)

| 仓库外观 | 货架布局 |
| :---: | :---: |
| ![拱顶仓库、侧窗与卷帘门](support/doc/images/gazebo/exterior.png) | ![四排 20 米货架和三条过道](support/doc/images/gazebo/layout.png) |

### Gazebo 仿真

Gazebo Classic 11 运行物理仿真，浏览器通过 Three.js 显示场景。在 Linux 或 WSL 中启动服务，即可放置模型、检查碰撞体，并固定相机位姿比较不同光照。

```bash
./support/optional/jxg_web_server/tools/gazebo_web.sh
```

打开[本地仿真控制台](http://127.0.0.1:18771/?gazebo)，选择 **warehouse.world · 拱顶仓库 / 4 × 20 m**，点击“加载世界”。示例依赖 PX4 的 `shelves_high2` 模型。选择 Three.js 过道相机观察光照变化。Gazebo 原生相机使用世界文件里的静态灯光。[过道相机原图](support/doc/images/gazebo/aisle.png) · [安装依赖与采集说明](support/optional/jxg_web_server/README.md)

### JXG Web

桌面和移动控制台提供相机视频、遥测、地图、任务页面和设备管理。以下命令可在本机预览页面。

```bash
python3 support/optional/jxg_web_server/tools/prepare_vendor.py
python3 -m http.server 8080 --bind 127.0.0.1 --directory support/optional/jxg_web_server/web
```

[桌面预览](http://127.0.0.1:8080/) · [移动预览](http://127.0.0.1:8080/mobile.html)

实时功能依赖独立构建的 C++ HTTP/WebSocket 网关。Web 任务页面沿用设备侧 ROS 话题协议。WebRTC、语音和板端编码按设备依赖启用。

## 开发指南

```mermaid
flowchart LR
    V["v2 目标与验收字段"] --> P["mission_planner · 按需分解"]
    P -->|"选择已登记的技能"| A["v1 任务 JSON"]
    C -->|"执行回执与证据"| P
    A --> B["core · 解析与校验"]
    B --> C["mission_runner"]
    C -->|"飞行 Action"| D["设备侧控制节点"]
    E["相机"] --> F["yolip · 场景分析"]
    C -->|"分析请求"| F
    F -->|"带时间戳的实例掩膜"| C
    G["ros2_tools"] -->|"同步定位"| C
```

| 模块 | 开发入口 |
| --- | --- |
| [core](core/) | C++17 数据上下文、任务解析、到点控制、局部轨迹与恢复算法 |
| [mission_planner](mission_planner/) | 任务树、证据验收、模型调度、记忆与回放 |
| [mission_runner](mission_runner/README.md) | 任务游标、Action 预检、视觉决策与结果处理 |
| [messages](support/messages/) | 飞行动作、区域识别、场景分析和实例掩膜定义 |
| [ros2_tools](support/ros2_tools/NAVIGATION.md) | 定位、点云与里程计对齐、地面避障地图和速度安全检查 |
| [cv_tools](support/cv_tools/) · [vision_py](support/vision_py/) · [yolip](support/yolip/README.md) | 相机、感知工具和视觉 Action 服务 |
| [协同接口](support/optional/cooperation_interfaces/README.md) | 按需构建的多平台协同消息和 Action |

<details>
<summary><strong>接入 CMake 与运行测试</strong></summary>

```cmake
find_package(core REQUIRED)
target_link_libraries(my_target PRIVATE core::core core::task_sequence)
```

使用 `colcon list` 检查包发现。频繁修改 launch 或 Python 文件时，可在构建时加入 `--symlink-install`。使用 RealSense 时需要匹配的 SDK。安装对应包的依赖后可运行以下测试。

```bash
colcon build --packages-up-to mission_planner yolip ros2_tools
source install/setup.bash
colcon test --packages-select core ros2_tools
colcon test-result --verbose
python3 -m unittest discover -s support/yolip/test -v
python3 mission_runner/test/visual_integration.py
python3 -m unittest discover -s mission_planner/test -v
python3 -m unittest discover -s mission_runner/test -v
python3 mission_runner/test/agent_integration.py
```

集成测试使用合成相机、模拟定位和模拟飞控，要求 ROS 2 能跨进程发现服务。

</details>

---

维护者 **Hiromichi123** · [提交问题](https://github.com/Hiromichi123/Quadcopter/issues) · [早期架构与安装手册](https://github.com/Hiromichi123/Quadcopter/blob/305a984/README.md) · [重构记录](support/doc/REFACTOR.md)

日常开发在 `main` 上进行。各包许可证见对应的 `package.xml`。感谢 ROS 2、PX4 和 MAVROS 社区。
