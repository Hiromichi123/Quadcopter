# Quadcopter C++ Interface Library

[简体中文](README.md)

`core_2026` provides C++17 interfaces for platform state, commands, and perception. The interface headers use the C++ standard library. The separate [TaskSequence parser](core_2026/config/task_sequence/README.md) uses JsonCpp. Both targets are installed and exported with ament.

The `support/` directory contains the existing ROS messages and actions, localization and camera tools, vision packages, the standalone LiDAR launch file, and historical documentation.

The [mission runner](mission_runner/README.md) loads a JSON file and sends each step to a ROS 2 Action server in sequence.

In a workspace with ROS 2 Humble sourced, build and load the package:

```bash
colcon build --packages-select core_2026
source install/setup.bash
```

Link the exported target in a downstream CMake project:

```cmake
find_package(core_2026 REQUIRED)
target_link_libraries(my_target PRIVATE core_2026::core_2026)
```

Include headers such as `<core_2026/i_state_provider.hpp>` and use the `core_2026` namespace. The former control nodes and mission launch files have been removed. The historical documentation describes the previous architecture.

[YOLIP](support/yolip/README.md) exposes on-demand detection as an Action. [Cooperation interfaces](support/optional/cooperation_interfaces/README.md) are available through an opt-in build.

The device export of the [JXG web console](support/optional/jxg_web_server/README.md) is available as an optional standalone build.

Save task JSON files in the repository's `tasks/` directory. With the required ROS 2 Action servers running, pass the file path to the runner from the repository root:

```bash
ros2 run mission_runner mission_runner tasks/example_flight.json
```
