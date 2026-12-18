<h1 align="center">Quadcopter</h1>
<p align="center"><strong>Describe goals in JSON, adapt the plan to observations, and execute through C++ and ROS 2 Actions.</strong></p>
<p align="center">
  <a href="README.md">简体中文</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#adaptive-planning">Adaptive planning</a> ·
  <a href="#vision-tasks">Vision tasks</a> ·
  <a href="#competition-fields">Competition fields</a> ·
  <a href="#simulation-and-web-console">Simulation and web console</a> ·
  <a href="#development">Development</a>
</p>

[![Static layouts from left to right, 2024 inventory, 2025 survey and 2026 coordination](support/doc/images/nuedc-fields.png)](support/optional/jxg_web_server/simulation/nuedc/README.md)

**Ubuntu 22.04 · ROS 2 Humble · C++17 · Python 3.10**

Quadcopter began as a quadrotor control project. The shared task format describes aircraft, differential-drive and quadruped missions. The C++ runner, `mission_runner`, dispatches aircraft actions to a device-side controller.

## Quick start

From the repository root, build the runner and validate the sample mission. Validation works without a camera or flight controller. The build requires ROS 2 Humble, colcon, CMake and JsonCpp.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner
source install/setup.bash
ros2 run mission_runner mission_runner --validate tasks/example_flight.json
```

The example takes off to 1.5 m, moves to local coordinates `(1, 0, 1.5)`, holds the target for one second and lands. Store mission files in [tasks/](tasks/).

<details>
<summary><strong>Run the flight example</strong> · Requires device-side Action servers</summary>

Start the controller that implements `takeoff`, `go_to_target` and `land`. Check coordinate frames and flight conditions before running the command below. The runner checks all required servers before dispatch and advances only after each step succeeds.

```bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```

[Sample JSON](tasks/example_flight.json) · [Task fields and platforms](core/config/task_sequence/README.md) · [Runner and result handling](mission_runner/README.md)

</details>

## Adaptive planning

**v1 describes an ordered sequence of steps.** Use it for known routes and actions. **v2 describes goals, available skills and required outputs.** The executor can request more observations or ask the planner to split remaining work. Both roles can share a model or use separate endpoints. The ROS backend runs only predeclared v1 plans validated by C++.

The [two-region survey](tasks/semantic/survey.json) resolves a merged detection near a boundary using a closer observation. This offline example needs Python 3.10 and `jsonschema`. It requires no ROS installation, model or hardware.

```bash
export PYTHONPATH="$PWD/mission_planner${PYTHONPATH:+:$PYTHONPATH}"
S=tasks/semantic
RUN=$(mktemp -d)
python3 -m mission_planner run "$S/survey.json" \
  --fixture "$S/survey.frames.json" --script "$S/survey.script.json" \
  --trace "$RUN/survey.jsonl"
python3 -m mission_planner replay "$RUN/survey.jsonl" --truth "$S/survey.truth.json"
```

Replay should yield **2 animals in A and 1 in B**. The scripted decisions exercise the workflow. To evaluate a model, omit `--script` and vary the close-up observation as described in the test guide.

[Planner and v2 schema](mission_planner/README.md) · [Test guide](support/doc/ADAPTIVE_PLANNER_TESTS.md) · [Model comparison](evaluation/compare_planners.py) · [2027 roadmap](support/doc/NUEDC_2027_PLAN.md)

## Vision tasks

For a request to land over the rightmost yellow circle, the runner first filters instances by color and shape. It compares mask centroids, associates the selected target across frames, and requests landing once alignment is stable.

| Example | Visual decision | Result |
| --- | --- | --- |
| [Inspect](tasks/vision_inspect.json) | How many yellow circles are visible? | Report counts, pixel coordinates and distribution across the frame |
| [Branch](tasks/vision_branch.json) | Is the target visible? | Request a one-second hold on a match, otherwise continue |
| [Find and hold](tasks/vision_find_hold.json) | Is there one target, a choice, or a tracking loss? | C++ handles alignment and confirmed hold. [Optional agent and A/B/C tests](support/doc/MISSION_AGENT.md) |
| [Align](tasks/vision_align.json) | How far is the target from the principal point? | Apply horizontal PID corrections across frames |
| [Bypass](tasks/vision_bypass.json) | Where is the right edge of the ground marker? | Project its bounds and generate three local waypoints |
| [Land](tasks/vision_land.json) | Has the same target stayed centered? | Check mask coverage and request landing |

The commands below turn a Chinese instruction into a task and validate it. The default pipeline uses OpenCV. Optional backends include YOLO instance segmentation, Chinese CLIP and a Qwen vision endpoint.

```bash
colcon build --packages-up-to mission_runner yolip
source install/setup.bash
ros2 run yolip visual_plan '统计画面里黄色圆形的数量和分布' > /tmp/quad_plan.json
ros2 run mission_runner mission_runner --validate /tmp/quad_plan.json
```

Execution requires `scene_analyzer` and a camera stream. Alignment, landing and bypass require a calibrated downward-facing camera. Bypass also needs synchronized poses and the ground elevation. The projection assumes a flat marker. The device controller handles 3D collision avoidance. [Vision task guide](support/doc/VISUAL_TASKS.md) · [Models and perception nodes](support/yolip/README.md)

## Competition fields

| Year | Gazebo world | Layout and starting position |
| --- | --- | --- |
| 2024 D | [Inventory](support/optional/jxg_web_server/simulation/worlds/nuedc_2024.world) | 5 × 4 m, two double-sided racks, 24 QR codes, aircraft on the black square |
| 2025 H | [Wildlife survey](support/optional/jxg_web_server/simulation/worlds/nuedc_2025.world) | 5 × 4 m, 9 × 7 grid, five species, aircraft on the red circle in A9B1 |
| 2026 D | [Air–ground coordination](support/optional/jxg_web_server/simulation/worlds/nuedc_2026.world) | 4 × 5 m, aircraft at H and front edge of the cart on line A |

Search for `nuedc` in the simulation console below. The repository includes Gazebo worlds, textures and an [Unreal Engine 5.6 project template](support/optional/jxg_web_server/simulation/nuedc/unreal/). Aircraft and carts are static. The MissionBench adapter requires a separate simulation service.

[Coordinates and build instructions](support/optional/jxg_web_server/simulation/nuedc/README.md) · [Fixed draw](support/optional/jxg_web_server/simulation/nuedc/draw.json) · [MissionBench sample](tasks/semantic/missionbench.json)

## Simulation and web console

[![JXG Web showing the warehouse, aisle camera and lighting controls](support/doc/images/gazebo/console.png)](support/optional/jxg_web_server/README.md)

| Warehouse exterior | Shelf layout |
| :---: | :---: |
| ![Arched roof, side windows and roller door](support/doc/images/gazebo/exterior.png) | ![Four 20 m shelf rows and three aisles](support/doc/images/gazebo/layout.png) |

### Gazebo

Gazebo Classic 11 runs the physics simulation. The Three.js console lets you place models, inspect collision geometry and compare light settings from a fixed camera pose. Start the service on Linux or WSL.

```bash
./support/optional/jxg_web_server/tools/gazebo_web.sh
```

Open [the local simulator](http://127.0.0.1:18771/?gazebo), select the **4 × 20 m** version of `warehouse.world` and load the world. The warehouse uses the PX4 `shelves_high2` model. Choose the Three.js aisle camera to see lighting changes. Native Gazebo cameras use the lighting in the world file. [Aisle view](support/doc/images/gazebo/aisle.png) · [Setup and capture guide](support/optional/jxg_web_server/README.md)

### JXG Web

The desktop and mobile consoles include video, telemetry, maps, mission pages and device management. Preview the pages locally with the following commands.

```bash
python3 support/optional/jxg_web_server/tools/prepare_vendor.py
python3 -m http.server 8080 --bind 127.0.0.1 --directory support/optional/jxg_web_server/web
```

[Desktop preview](http://127.0.0.1:8080/) · [Mobile preview](http://127.0.0.1:8080/mobile.html)

Live features require the separately built C++ HTTP/WebSocket gateway. The mission page uses the device's ROS topic protocol. WebRTC, audio and hardware encoding depend on the target platform.

## Development

```mermaid
flowchart LR
    V["v2 goals and required outputs"] --> P["mission_planner · Split as needed"]
    P -->|"Select registered skill"| A["v1 task JSON"]
    C -->|"Receipts and evidence"| P
    A --> B["core · Parse and validate"]
    B --> C["mission_runner"]
    C -->|"Flight Action"| D["Device controller"]
    E["Camera"] --> F["yolip · Scene analysis"]
    C -->|"Analysis request"| F
    F -->|"Timestamped instance masks"| C
    G["ros2_tools"] -->|"Synchronized pose"| C
```

| Module | Responsibility |
| --- | --- |
| [core](core/) | C++17 data contexts, task parsing, waypoint control, local planning and recovery |
| [mission_planner](mission_planner/) | Task trees, evidence checks, model selection, memory and replay |
| [mission_runner](mission_runner/README.md) | Task progress, Action preflight, vision decisions and result handling |
| [messages](support/messages/) | Flight Actions, region detection, scene analysis and instance masks |
| [ros2_tools](support/ros2_tools/NAVIGATION.md) | Localization, point cloud and odometry alignment, obstacle maps and velocity checks |
| [cv_tools](support/cv_tools/) · [vision_py](support/vision_py/) · [yolip](support/yolip/README.md) | Cameras, perception tools and vision Action servers |
| [Cooperation interfaces](support/optional/cooperation_interfaces/README.md) | Optional multi-platform coordination messages and Actions |

<details>
<summary><strong>CMake integration and tests</strong></summary>

```cmake
find_package(core REQUIRED)
target_link_libraries(my_target PRIVATE core::core core::task_sequence)
```

Use `colcon list` to inspect package discovery and `--symlink-install` when editing launch files or Python code. RealSense cameras require the matching SDK. Install the dependencies for the selected packages before running the tests.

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

The integration test uses synthetic camera frames, mock poses and simulated flight controls. It requires ROS 2 discovery across processes.

</details>

---

Maintained by **Hiromichi123** · [Report an issue](https://github.com/Hiromichi123/Quadcopter/issues) · [Original architecture and setup](https://github.com/Hiromichi123/Quadcopter/blob/305a984/README.en.md) · [Refactoring notes](support/doc/REFACTOR.md)

Regular development takes place on `main`. Each package lists its license in `package.xml`. Thanks to the ROS 2, PX4 and MAVROS communities.
