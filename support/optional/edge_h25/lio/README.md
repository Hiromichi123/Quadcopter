# 2025 场地的 MID‑360 与 Point‑LIO

支持 **Gazebo Classic + PX4 SITL + AGX** 的 H25 联调。主入口 `edge_h25/link.py` 默认要求板上 Point‑LIO。[Web 工作台](../../jxg_web_server/simulation/workbench/README.md) 可以整套拆装 MID-360 和内置 BMI088，修改六轴安装位姿，并在本机预览点云与惯性数据。浏览器配置只影响 Web 仿真，下面的板端链路仍采用固定机顶外参。此目录不会启动实体雷达、MAVROS 或串口飞控。

## 数据链路

1. 同一份场馆几何生成 Gazebo 碰撞体和雷达射线的求交平面。地垫、场馆地面、墙壁、顶板、梁、立柱和器材柜可见。安全网简化为透射，标线和装饰面没有独立回波。适用于当前轴对齐、静止的场馆，未模拟动态遮挡和多径。
2. `simulation/mid360.py` 将传感器装在 Iris 的 `base_link` 顶部中心，安装姿态为零，底面高 63 mm，光心高 107.12 mm。尺寸 65 × 65 × 60 mm，质量 265 g，合并到机体惯量。尺寸、质量、360° × (−7° 到 52°) 视场和 20 万点/秒依据 [Livox 规格](https://www.livoxtech.com/mid-360/specs)。光心高度、支座和近似非重复扫描轨迹为本项目的建模选择。
3. `mid360.cpp` 在 Gazebo 的 250 Hz 物理步间插值，在发射时刻计算首个交点。模拟距离白噪声标准差 12 mm，0.1～40 m。IMU 由安装位置的线速度差与机体角速度生成，加入重力、噪声和 40 ms 滑动平均，先等待地面接触稳定。仅通过 Unix socket 和独立 SSH 通道发送原始点坐标、采样时间、加速度及角速度。线号、反射率与标签为模拟值。
4. 板端 `gate.cpp` 在 ROS 2 Humble 本地隔离域 48 发布 `/drone/livox/lidar`（livox_ros_driver2/CustomMsg，每点 offset_time 单位 ns）和 `/drone/livox/imu`（sensor_msgs/Imu，g 与 rad/s）。传感器共用仿真时钟加 100 秒固定偏移，在回传前减去。禁止将墙钟当作点时间。
5. `run-lio.sh` 直接运行已安装的 `point_lio/pointlio_mapping`，读取其 `mid360.yaml`。使用板上外参 T = [−0.011, −0.02329, 0.04412] 米、R = I。为了适应小场馆，仅在此进程将表面和地图滤波体素改为 0.20 米、iVox 分辨率 0.75 米、平面阈值 0.055，关闭路径和注册点云输出。原配置文件和实机工程不变。
6. AGX 订阅 `/drone/aft_mapped_to_init`。前 12 帧静止定位用于首帧坐标标定，约定起飞点 A9B1、水平、朝场地 +X。扣除机体到 IMU 的杆臂。原节点只提供位姿，故以点云更新修正惯性推算的速度和位置，按 50 Hz 输出。板端不读地图坐标真值，绝对原点来自起飞标记。
7. 按实机视觉定位桥的坐标约定转换 ENU/FLU 到 NED/FRD，适配器向私有 SITL 端口发送 MAVLink VISION_POSITION_ESTIMATE。临时 PX4 v1.13 实例使用 EKF2_AID_MASK=24、EKF2_HGT_MODE=3。位置、航向和高度用外部视觉源，不融合 GPS。飞控内环仍有自己的惯性估计。AGX 外环、相机校正和地面站轨迹使用板端估计。Gazebo 真值只在传感器生成、独立场地保护、起降检查和离线误差评估使用。若失去定位，不会用真值代替。
8. 需要连续 65 个控制采样满足静止起点检查。传输过期或点云校正延迟过长会中止，进入仿真降落路径。旧的 `EDGE_TEST_POSE_GAP` 只模拟主机读取中断，不能用来证明 Point‑LIO 断流恢复能力。

## 复现

主机目录约定与上级 README 一致。确保当前版本的 `simulation/{flight.py,mid360.py,worlds/nuedc_2025.world}` 已部署到容器的 `/workspace/Quadcopter/support/optional/jxg_web_server/` 下。编译只需在首次部署或修改源文件后执行。

在主机工作区构建传感器插件

```bash
docker start quad-sim-sim-1
edge=Quadcopter/support/optional/edge_h25
mkdir -p ~/quad-sim/artifacts/edge-h25/lio
cp "$edge"/lio/{packets.hpp,mid360.cpp,build-sensor.sh,preview.py} ~/quad-sim/artifacts/edge-h25/lio/
docker exec quad-sim-sim-1 bash /artifacts/edge-h25/lio/build-sensor.sh
```

AGX 须具备现有的 `~/utils/ws_livox/install`、`~/utils/slam/install` 及其 Point‑LIO。构建消息桥

```bash
cd ~/ros2/quadcopter/support/optional/edge_h25
./lio/run-lio.sh build
```

主机执行静止检查，使用现有 SSH 别名或复用套接字，测试名每次换新

```bash
export EDGE_SSH=jetson@192.168.1.50
python3 "$edge/link.py" static-lio-next --stationary
```

静止检查无需推理服务。完整联调前按上级 README 在 AGX 启动模型。在主机运行

```bash
python3 "$edge/link.py" survey-lio-next
folder=~/quad-sim/artifacts/edge-h25/survey-lio-next
python3 "$edge/lio/assess.py" "$folder"
python3 "$edge/evaluate.py" "$folder" agx-test/assets
```

`assess.py` 需要 pyulog 和 NumPy。主机 `ground.jsonl` 的顶层 xyz 为评分真值，lio.xyz 为实际控制反馈。误差同时给出直接对照和按测量时刻插值两种计算，不做事后平移或旋转配准。用选中 EKF 实例的标志判断是否融合外部位姿。板端 `~/quad-edge/pointlio/<编号>/` 保存原始里程计、IMU、点频统计和一帧 XYZ。
