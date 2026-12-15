# Quadcopter · ROS 2 Robot Missions and Control

[简体中文](README.md)

Quadcopter began as a quadrotor control project. The current workspace provides cross-platform task descriptions, ROS 2 Action dispatch, localization and perception interfaces, and ground navigation and safety checks. Task JSON describes aircraft, differential-drive and quadruped missions. The current `mission_runner` dispatches aircraft actions to device-side Action servers.

## Architecture and packages

| Component | Purpose |
| --- | --- |
| [core](core/config/task_sequence/README.md) | C++17 interfaces, data snapshots, TaskSequence JSON parser, and ground navigation algorithms |
| [tasks](tasks/example_flight.json) | Repository-level task files and the example flight |
| [mission_runner](mission_runner/README.md) | Full task validation and sequential flight-action dispatch |
| [messages](support/messages/) | Flight and perception message and Action definitions |
| [ros2_tools](support/ros2_tools/NAVIGATION.md) | Localization, time-aligned point clouds, obstacle maps, and velocity safety checks |
| [cv_tools](support/cv_tools/), [vision_py](support/vision_py/), [yolip](support/yolip/README.md) | Camera and perception tools, including on-demand region detection |
| [Cooperation interfaces](support/optional/cooperation_interfaces/README.md) | Optional multi-platform coordination messages and Actions |
| [JXG Web](support/optional/jxg_web_server/README.md) | Desktop and mobile console and the device-side HTTP/WebSocket gateway |

## Build and run

The workspace targets Ubuntu 22.04 and ROS 2 Humble. The C++ core uses C++17, CMake, ament, and JsonCpp. Install camera and vision dependencies for the selected packages. RealSense cameras require the matching SDK. Deployments need a controller implementing the repository's Action interfaces.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner
source install/setup.bash
```

With the required Action servers running, pass a task from the repository's `tasks/` directory to the runner. The runner advances after a successful result.

```bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```

Downstream CMake consumers can use the `core::core` interface and `core::task_sequence` parser targets. Use `--symlink-install` for development involving Python or launch files.

## Vision tasks and structured instructions

The C++ runner requests timestamped instance masks through `analyze_scene`. Examples cover [scene counts](tasks/vision_inspect.json), [conditional actions](tasks/vision_branch.json), [PID alignment](tasks/vision_align.json), [landmark bypass](tasks/vision_bypass.json), and [landing after alignment](tasks/vision_land.json). The default pipeline uses color and shape filters. Optional backends include YOLO segmentation, Chinese CLIP, and a Qwen vision endpoint.

The following example converts a Chinese instruction to count yellow circles and report their distribution into JSON. Validation works without a camera or flight controller.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner yolip
source install/setup.bash
ros2 run yolip visual_plan '统计画面里黄色圆形的数量和分布' > /tmp/quad_plan.json
ros2 run mission_runner mission_runner --validate /tmp/quad_plan.json
```

Execution requires `scene_analyzer` and a camera stream. Alignment and bypass require a calibrated downward-facing camera. Bypass also needs synchronized poses and the ground elevation. See the [vision task guide in Chinese](support/doc/VISUAL_TASKS.md) for model settings and simulation tests.

## JXG Web console

The console provides camera streaming, telemetry, maps, mission pages, and device administration. Build the C++ HTTP/WebSocket backend separately from the ROS 2 workspace. The device integration uses the original ROS Topic protocol.

```bash
python3 support/optional/jxg_web_server/tools/prepare_vendor.py
python3 -m http.server 8080 --bind 127.0.0.1 --directory support/optional/jxg_web_server/web
```

The preview serves the desktop and mobile pages. Telemetry, video streams, and task submission require the device backend. See the [JXG Web documentation](support/optional/jxg_web_server/README.md) for dependencies and deployment resources.

## Gazebo simulation

![JXG Web showing the warehouse aisle, lighting controls and camera preview](support/doc/images/gazebo/console.png)

Gazebo Classic 11 runs the physics simulation. The desktop console renders the scene in Three.js and lets you inspect collision geometry, place models and compare lighting presets from a fixed camera pose.

```bash
./support/optional/jxg_web_server/tools/gazebo_web.sh
```

Open [the local simulator](http://127.0.0.1:18771/?gazebo) and choose the **4 × 20 m** version of `warehouse.world`. The warehouse uses the PX4 `shelves_high2` model. The Three.js lighting controls affect browser-rendered images only. See the [setup and usage guide](support/optional/jxg_web_server/README.md) for dependencies and camera options.

## Development and maintenance

Use `colcon list` to inspect package discovery and `colcon test --packages-select core ros2_tools` for the navigation and safety tests. Regular development takes place on `main`.

The [original English README](https://github.com/Hiromichi123/Quadcopter/blob/305a984/README.en.md) preserves the earlier control architecture, build guide, launches, and Rust setup. Individual packages declare their licenses in `package.xml`.

Maintained by **Hiromichi123**. Report issues through GitHub Issues. Thanks to the ROS 2 community and the ros2-rust, PX4, and MAVROS projects.
