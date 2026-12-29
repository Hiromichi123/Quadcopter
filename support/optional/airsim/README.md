# QuadAir 2025 · JSON 动力学仿真

在已有的 Linux QuadAir 工作区中使用。目录结构为 ~/quad-sim/workspace/{QuadAir,Quadcopter}，宿主机运行 UE 5.6.1 和 Cosys-AirSim，Docker Compose 的 sim 服务通过 host 网络访问本机 RPC。依赖已构建的 ROS 2 Humble 工作区和 /artifacts/airsim 中的 cosysairsim 客户端。不要把适配器连接到真实设备。

## 控制层依赖

接入 C++ 控制层后，首次部署或更新控制器时，在宿主机 ~/quad-sim 执行以下命令。sim 容器需要安装 pybind11-dev 和 python3-dev。旧容器缺少 quad_flight 时，桥接器会在连接仿真之前退出。

```bash
sudo docker compose exec -T sim /entry bash -c 'colcon build --packages-up-to mission_runner flight_system'
sudo docker compose exec -T sim /entry python3 -c 'from quad_flight import FlightSystem'
```

[控制分层、接口迁移和离线测试](../../../flight_system/README.md)

## 启动

从 ~/quad-sim 启动。保留已有仿真实例时跳过第一条命令。两条命令分别在不同终端运行。

```bash
./workspace/Quadcopter/support/optional/airsim/flight-sim.sh
./workspace/Quadcopter/support/optional/airsim/run.sh tasks/airsim_2025.json
```

部署服务器提供同等入口 ./flight-sim.sh 和 ./mission.sh。任务参数使用容器仓库相对路径。试飞回放位于 http://127.0.0.1:18772/flight，需启动 ./view.sh 并将本目录的 flight.html 放入 artifacts/view。每次运行单独保存 artifacts/flight/<编号>/result.json、C++ 事件日志、trace.jsonl 和 JPG 帧。

任务由 core 校验，mission_runner 逐步执行，在 /quad_sim 命名空间分发 Action。bridge.py 启动独立 scene_analyzer，发布 /quad_sim/down 和 /quad_sim/navigation_pose。下视图旋转到机头朝上后供分析，回放保留原相机方向。示例用红色和圆形筛选起飞点。inspect 报告匹配数量，不要求非零。该任务无需模型决策。

## 坐标与地图

题图左下角为 (0,0)，向右为 X，向上为 Y，高度向上为正，位置用米，偏航用弧度。A 列 B 行的中心为 (0.5 A, 0.5 B)。AirSim 机体出生在 A9B1，局部 NED 位置转换为 (4.5 + x, 0.5 − y, 起飞地面 z − z)。速度动作使用前、左、上。定位来自仿真真值，未模拟定位噪声。例程经 A8B1、A8B2 后返回 A9B1。飞行中检查场地、矩形禁飞区和接触状态，未实现避障绕路。仅验证起飞、航点、检查红圈、降落。

原始 Field_2025 保留静态飞机和印刷线。Field_2025_Grid 移除静态飞机，在原图上增加 12 mm 宽的可视化灰色虚线，保留顶、右两条黑色定位线。原题虚线为 0.5 mm。原点留边 0.25 m，间距 0.5 m。适配 [2025 H 题](https://res.nuedc-training.com.cn/topic/2025/topic_127.html)。

新部署只在缺少 Field_2025_Grid 时执行以下生成命令。使用已含原始关卡的 QuadAir 工程，从 ~/quad-sim 运行。

```bash
~/UE5/UE_5.6/Engine/Binaries/Linux/UnrealEditor "$PWD/workspace/QuadAir/QuadAir.uproject" -run=pythonscript -script="$PWD/workspace/Quadcopter/support/optional/airsim/grid.py" -ddc=NoZenLocalFallback -nullrhi -unattended -NoSound -NoP4
```

## 机载图像驱动的 Agent 试飞

先启动上述动力学场景，确认本机 8080 端口上支持图像和 JSON Schema 的模型已就绪。示例使用 Qwen3-VL-8B-Instruct Q8_0，单并发、16K 上下文。一次只启动一条任务。远端 ~/quad-sim 中的 ./agent-flight.sh 是以下脚本的快捷入口。

```bash
cd ~/quad-sim
./workspace/Quadcopter/support/optional/airsim/agent.sh tasks/airsim_agent/mission.json
./workspace/Quadcopter/support/optional/airsim/agent.sh tasks/airsim_agent/north.json
```

| 任务文件 | 初看位置 | 正确的复核方向 | 复核位置 | 返航 |
| --- | --- | --- | --- | --- |
| mission.json | A7B2，1.5 m | east | A8B2 | A9B1 |
| north.json | A8B3，1.9 m | south | A8B2 | A9B1 |

1. v2 的 sim_view 引用 v1 子任务。首段起飞、移动并检查，后续段移动并检查。每个阶段只能选一个候选，完成后同阶段其他候选失效。仅仿真入口支持这些飞行技能，普通 ROS 入口拒绝执行。模型不能填写任意坐标或速度。
2. C++ scene_analyzer 筛选红色圆形。适配器按 ROS 时间戳查找检查使用的 PNG，计算中心偏移和偏移较大的方向。机头朝上时，画面上方是地图东，右方是地图南。模型收到 PNG、结构化观测和可选动作，在 east 和 south 中选择复核方向。等待下一步期间由适配器保持位置。
3. 模型提交 markers，规划器核对两次观测的 count 及证据编号。提交后才能调用 home，由 C++ 执行返航降落。若任务异常结束且仍取得控制，桥接器尝试就地降落。保护降落不能代替成功的返航回执。
4. 验收需核对上表的方向、两次 count 均为 1、引用 e1 和 e2、最后一帧 landed 为真且位于 A9B1，并检查航迹的 collision。COMPLETED 只证明协议和执行通过，不能单独证明模型选对了方向。此例没有做动物识别、跨格去重或激光遍历。

### 查看及导出

远端观测页 http://127.0.0.1:18772/flight 展示最新试飞。主图是原始相机方向，离线页底部的两张证据图是模型看到的旋转后画面。推理时间线从规划器启动开始，航迹从桥接器启动开始，两者有启动时间差。决策日志位于 artifacts/agent/flight-编号.jsonl。离线导出会校验关联帧时间戳和 PNG 的 SHA-256，可同时传入多个试飞目录。

```bash
cd ~/quad-sim
run=$(python3 -c 'import json; print(json.load(open("artifacts/flight/current.json"))["run"])')
python3 workspace/Quadcopter/support/optional/airsim/export_replay.py replay.html "artifacts/flight/$run"
sudo docker compose exec -T sim /entry python3 -m mission_planner replay "/artifacts/agent/flight-$run.jsonl"
```

在仓库根目录运行离线测试，不会启动仿真或调用模型。

```bash
PYTHONPATH=mission_planner python3 -m unittest discover -s mission_planner/test
```
