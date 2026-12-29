# AGX Orin 实机部署准备

本目录用于在**拆桨、固定机体且飞控未解锁**的台架上逐个检查传感器和链路。不要同时运行旧的 `core_launch.py`，其中包括控制和投放节点。先断开推进与载荷执行机构的动力，检查实际配电方案，再按设备手册给检查所需的设备供电。测试前移除全部桨叶。[PX4 执行机构测试说明](https://docs.px4.io/main/en/config/actuators)

板上快捷入口为 `~/quad-bench/bench`。不启动 MAVROS、Offboard、任务执行器、舵机或激光器，不修改飞控参数，不自启动。工具不具备解锁或起飞功能。命令返回 0 只表示本项检查通过。没有任何一项检查会授予实飞权限。

## 从这里开始

在 AGX 上用普通用户 `jetson` 运行。先不连接飞机也可以执行前三项。

```bash
~/quad-bench/bench test
~/quad-bench/bench selftest --seconds 30 --bag
~/quad-bench/bench doctor
```

- `test` 使用伪终端、合成棋盘格和 ROS 2 测试图验证解码、掉帧与错误位姿处理。若保留了 `~/quad-edge/pointlio/lio-flight1/raw-odom.csv`，会同时回放上次仿真的运动轨迹。
- `selftest` 用静止模型产生理想墙面、顶板、地面和重力观测。运行现有 Point-LIO，检查链路吞吐、位置变化及桥接一致性。不能从这项检测推断真实定位精度。
- `doctor` 核对软件包和设备目录，向配置的雷达地址做一次本地连通性检查，不打开串口或相机。未找到硬件或未填安装参数时返回 `BLOCKED` 和退出码 2。看到设备地址也不等同于设备身份、标定或质量已经确认。

## 装机与接线

| 部件 | 本机约定 | 实装需要确认 |
|---|---|---|
| AGX Orin | `eno1` 已配置为 `192.168.1.50/24` | 当前网口由 173 工作站直连。保留 SSH 时可用独立千兆交换机接入工作站、AGX、雷达。若改为直连雷达，先准备另一条管理链路 |
| MID‑360 | 现有配置的目标 IP 为 `192.168.1.152` | 对照实物序列号确认 IP。雷达水平装在机顶中央，方向与机体系一致。复核遮挡、固定件、线缆、整机重心和载荷。不要把仿真安装高度当成实测值 |
| PX4 | 按旧工程预填 57600 和系统编号 1 | 先确认飞控型号、固件和接口，使用已核实的 USB 或 USB 转串口设备。此版本禁止自动选择 ttyACM0、ttyUSB0 或板载 UART |
| 下视相机 | V4L2，默认请求 1280 × 720、30 Hz | 选彩色采集节点，确认画面方向和实际分辨率。若实际是 CSI、深度流或需专用 SDK，需另接采集适配器 |
| 电源与保护 | 本工具不控制电源 | 核对电源规格、线束、散热、质量和动力余量。遥控接管、失联保护、电池保护需单独验收 |

在板端编辑 `~/quad-bench/board.json`。首次运行会从仓库模板复制，之后不会覆盖本机配置。以下内容逐项按实物填写。

- `fcu_by_id` 取自 `/dev/serial/by-id/`，`camera_by_id` 取自 `/dev/v4l/by-id/`。使用完整绝对路径。无对应稳定路径就保持未配置，查清设备身份后再接入。用 `v4l2-ctl --list-devices` 辨认彩色采集节点。
- `baud`、`system_id`、`camera_size`、`camera_hz` 均按实际配置填写。未核对前不要改飞控去迎合默认值。
- `base_to_imu_m` 是机体参考点指向**雷达内置 IMU** 的三维偏移，顺序为前、左、上，单位米。未测量时保留 `null`，预览输出仍以 IMU 为参考点。此参数与 `mid360.yaml` 的雷达到 IMU 内参分开。仅支持安装轴对齐。安装有旋转时须先校准外参，不能只改位置。
- 现有 Livox 配置在 `~/utils/ws_livox/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json`。驱动和板端配置不一致时拒绝采集。板端工具不修改驱动配置。[Livox 驱动配置说明](https://github.com/Livox-SDK/livox_ros_driver2)

## 分项台架检查

以下操作必须先实际拆桨并固定机体。`--props-removed` 只是操作者声明，程序无法检测桨叶。每次仅执行一个命令。建议先测雷达和相机，最后单独接通飞控数据线。

```bash
~/quad-bench/bench lidar --props-removed --seconds 30 --bag
~/quad-bench/bench camera --props-removed
~/quad-bench/bench fcu --props-removed
```

**雷达**　保持静置，等待 10 秒预热和采样完成。驱动发送 Livox CustomMsg 和 IMU，Point-LIO 使用原机 `mid360.yaml`，仅进程内将帧间隔设置为 0.02 秒并关掉路径、注册点云和 TF。里程计进入仓库的 C++ 位姿桥。台架编译只允许输出到预览和测试话题。不会发布到飞控。

```text
/drone/livox/lidar   50 Hz ─┐
                            ├─ pointlio_mapping → /drone/aft_mapped_to_init → /bench/vision_pose
/drone/livox/imu    200 Hz ─┘
```

用单调时钟评估接收间隔，使用传感器时间戳匹配位姿。检查静止时的重力单位、角速度、位置和航向变化。代码里的 5 cm 峰值漂移、3° 航向变化和 98% 匹配率属于本项目的排查阈值。没有测量绝对定位误差。检查失败时先看采集率、时钟和安装，再分析滤波参数。可用 `Ctrl+C` 停止。只停止本次创建的进程。

**相机**　默认采集约 3 秒，保存首尾图。若要估算针孔相机内参，保持机身固定，移动平面棋盘格覆盖中央和四角，改变倾角及距离。采集模式约 30 秒，每秒保存一张。下例假定内角点 9 列 6 行、实测格边长 25 mm。替换为实际尺寸和输出目录。

```bash
~/quad-bench/bench camera --props-removed --collect
~/quad-bench/bench calibrate "$HOME/quad-bench/runs/采图编号-camera" --grid 9 6 --square-mm 25
```

至少需要 12 张位置分散、倾角有变化且分辨率一致的图像。查看重投影误差和 `intrinsics.json`。标定结果仅保存到本次输出目录。还需要实测相机到机体的外参、同步和地面投影误差，H25 的仿真针孔参数没有迁移到实体相机。

**飞控**　先关闭占用该串口的其他程序。通过 `O_RDONLY` 读取，临时配置本地终端并在退出时恢复，USB 串口打开本身可能影响设备控制线。只解析预期系统的 PX4 四旋翼心跳，要求未解锁且收到至少三帧不同序列的心跳。收不到、编号错误或已解锁会失败。此检查不发 MAVLink 请求，不判断飞控 EKF 或遥控链路是否可用。

## 记录、构建和后续边界

每次采集写入 `~/quad-bench/runs/<时间>-<操作>/`，包含配置快照和 `report.json`。定位检查还保存 CSV、各节点日志、实际进程参数和可选 `bag/`。点云 CSV 每秒抽一帧的点数和时间，原始点云需加 `--bag`。各自使用本机 DDS 域 64（实物）、65（模拟）、66（回归），避免与 47/48 的 H25 联调混用。不要跨域转发台架话题。

AGX 当前已经编译。更新 C++ 后执行以下命令。需要既有 Humble、Livox、Point-LIO、MAVROS、仓库工作区的 install 和 MAVLink 头文件。独立构建只引用 `support/ros2_tools/src/lidar_to_px4_bridge.cpp`，不引入地面导航依赖。普通 ROS 包仍保留原始默认发布话题，切勿用其默认启动方式替代台架入口。

```bash
cd ~/ros2/quadcopter/support/optional/airframe_bench
./bench build
./bench test
```

**实飞前尚需独立验收**。核对飞控固件和参数备份，在拆桨状态检查时间基准、机体与场地坐标、手持移动的方向和比例、外部定位时延与融合日志。确保机体偏移只补偿一次。检查遥控优先、断联、定位失效、机载电脑重启和低电量处理。没有接入真实控制输出时，上述检查无法由本工具自动通过。不要把 PX4 v1.13 SITL 的 EKF 参数直接写入真实飞控。[PX4 外部位置估计说明](https://docs.px4.io/main/en/ros/external_position_estimation)
