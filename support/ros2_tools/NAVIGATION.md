# 地面局部导航与安全

`core_2026/include/core_2026/navigation/` 包含到点控制、足迹扫掠、局部轨迹选择和恢复算法。这些接口只处理数据并返回候选速度或安全判定，适用于平面运动。ROS 2 接线由 `ros2_tools` 提供。

| 接口 | 数据与用途 |
| --- | --- |
| `local_nav::WaypointGoal` | 地面 XY 目标与可选航向，供 `GotoController` 使用。控制器按位姿样本序号和单调接收时间更新测量导数 |
| `navigation_origin_node` | 从指定里程计和静态 TF 建立启动导航坐标系，发布 `/navigation_origin` 和带源时间戳的 `/navigation_pose` |
| `local_obstacle_node` | 以点云采集时间匹配或有界插值里程计，将地面和障碍证据累积为 `/local_safety/map` |
| `ros2_tools::LocalSafety` | 给地面适配器提供安全快照和速度检查，诊断发布到 `/local_safety/guard_status` |

两个感知节点使用同一个里程计源和相同的 `odom_child_frame`、`base_frame`。当它们不同时，节点通过 TF 读取外参。新进程生成新的导航会话，地图包含该会话、配置版本和最旧参与观测的时间。数据过期、时间回退或会话不符时，强制模式拒绝运动请求。原有 `lidar_data_node` 接口可以继续使用。

## 构建与被动感知

使用已加载 ROS 2 环境的工作区构建：

```bash
colcon build --packages-up-to ros2_tools
source install/setup.bash
ros2 launch ros2_tools local_navigation.launch.py \
  odom_topic:=/aft_mapped_to_init lidar_topic:=/cloud_registered_body \
  odom_child_frame:=body base_frame:=base_link cloud_frame:=body
```

启动文件只发布导航位姿和局部地图。接入地面控制适配器时，可从安装后的 `ros2_tools` 包链接 `ros2_tools::local_safety`，并在实际速度出口调用 `check`。适配器负责在判定拒绝时停速，也负责由定位接收时间计算传入的 `pose_fresh`。现场使用前需要依据底盘核实 TF、足迹、地面过滤范围和制动参数。

安全检查提供 `disabled`、`observe`、`enforce` 三种模式。默认关闭，应用层明确选择 `enforce` 后才会拒绝不安全的有限速度。两项允许未知栅格的策略默认关闭。旧机型的安装角度和任务执行器未迁入。
