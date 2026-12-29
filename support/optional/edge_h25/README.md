# 2025 H 题 · Jetson 与 PX4 SITL 联调

现在默认使用 [MID‑360 与 Point‑LIO 定位](lio/README.md)。首次部署或修改插件后先按该文档构建传感器和板端消息桥。

下方独立启动示例使用 Qwen3‑VL‑8B Q8_0。AGX 可切换至 30B‑A3B Q4_K_M，详见[模型切换与静态对照实验](MODEL_COMPARE.md)。

可从[工作台的 H25 联调页](../jxg_web_server/simulation/workbench/README.md)直接启动静态测试和闭环任务。这个目录也提供独立的仿真入口。它只连接新建的 Gazebo Iris SITL 会话。无需启动 Web 工作台，不读取串口，不连接真实飞控。

| 组件 | 运行端 | 作用 |
|---|---|---|
| `link.py`、`sim.py`、`station.py` | 仿真 PC | 启动私有 Gazebo / PX4，记录位姿、下视图、轨迹和回传结果，独立检查速度和边界 |
| `mission.json`、`field.json`、`edge.py` | AGX | 加载现有 Mission Planner v2，调用行扫或列扫，管理复拍与确认，提交可回查结果 |
| `routes.py`、`vision.py`、`review.py` | AGX | 确定性绕行、地貌配准、旋转模板识别、多目标复核 |
| `quad_flight.FlightSystem` | AGX | 使用仓库已有 C++ 外环，将位姿、速度和目标转换为世界系速度指令 |
| `evaluate.py` | PC，任务结束后 | 使用独立场景标注和轨迹估计分数，不参与决策 |

## H25 按需调度

工作台的「H25 联调」默认选择 **按需复核**。可以切回 **原始 Agent · 对照** 比较模型调用次数。两种策略都使用同一个 Mission Planner、单个已加载模型、任务工具白名单和证据账本。普通 Gazebo、AirSim、其他 JSON 任务和实机监测不受此策略影响。任务运行期间不能通过工作台切换模型或策略。

| 阶段 | 按需复核 `adaptive` | 原始策略 `agent` |
|---|---|---|
| 选路 | 仅在 H25 的两条完整预计算路线中存在唯一短路线时按规则选取 | 模型选择 |
| 单格观测 | 空格单帧通过，飞行中有目标时至少两帧确认，冲突时取第三帧 | 模板定位 |
| 视觉复核 | 对低置信单目标、靠近边界或异类多目标做独立分类计数。相同类别的重复目标在仿真中直接要求第二帧 | 仿真时对前两个多目标格询问模型，静态时不询问单格 |
| 瞄准 | 将配准后的点换回局部坐标，检查连续稳定时间，按低速残差做有界补偿 | 使用原瞄准点与到达条件 |
| 提交 | 先核对覆盖、逐格结果、各类别计数和总数。结果一致且无待核实项时生成引用证据的提交 | 模型提交，Planner 校验 |

`scheduling.py` 只对 `H25Survey` 中的 `rows`、`cols` 和 `total` 启用上述快捷决策。修改自然语言目标但保留相同 ID 和字段时，调度器不会推断新增约束。含有额外要求的任务应使用 `hints` 或选择原始策略。未解决的视觉分歧转交模型，不能据此绕开 `agree_on` 检查强改总数。若汇总本身不一致，规则路径以 `INCONSISTENT_SURVEY` 结束。静态测试没有新视角，无法复拍的地块保留在 `unresolved`，即使任务返回完成也应检查此列表。

### 阈值与时序

[调度配置](scheduling.json) 在 AGX 任务开始时加载。默认视觉复核最多 3 次，合计预算 12 秒，单次超时 6 秒。请求的超时还受本格剩余时间限制。预算只计入单格视觉调用，规划调用沿用任务预算。网络超时是等待上限，无法强制终止已在推理服务中运行的计算。到达预算后不继续请求新复核。

- 置信度低于 0.50 或中心距格线不超过 4 cm 时触发复核。模型接收中心格裁剪图，返回类别列表。模型只能建议复核，不能直接创建目标。飞行中有目标时使用两帧独立图像。若候选不一致，最多再取一帧。静态测试没有独立时序证据，不生成飞行指示回执。
- 工作站与 AGX 各保留单个图像处理线程。PC 将图像与采集时的 Point-LIO 位姿绑定，编码完成后随下一次可用控制消息传输。AGX 检查帧号、时间戳顺序、8 回合延迟上限和发送时帧龄 250 ms，解码、校正、识别、存证和模型复核在后台完成。位姿与图像仍有传感器采样时差。
- `hit` 使用配准后的地图坐标，`local_hit` 使用最近一次观测时的局部定位坐标。瞄准稳定需要连续 120 ms 误差不超过 9 mm、水平速度不超过 5 cm/s。采样中断超过 100 ms 重新计时。低速时按滤波后的残差最多补偿三次，每步不超过 2 cm，总偏移不超过 3.2 cm，修正点限定在当前格内。仍按原目标计算到达误差，3.5 秒未达标则记录超时。
- 调度记录在板端 `events.jsonl` 与 `result.json` 的 `scheduling` 字段中。`rules`、`planner_calls`、`reviews`、`repeats` 分别是规则决策、规划模型调用、单格视觉调用和复拍次数。原有 `decisions` 统计整个 Planner 的决策回合，`calls` 统计任务技能调用。

### 逐目标证据

`evidence.py` 仅在按需复核的仿真飞行中启用。按类别以 6 cm 为关联门槛，先最大化一对一匹配数量，再最小化总距离。单格最多三次采样，目标至少需要两个独立帧号。每个目标拥有一个 ID，跨格重叠候选单独记录，不能重复登记。原始帧号、稳定或超时回执保存在板端本次运行目录的 `targets.json`。地面端 `ground.jsonl` 记录指示所对应的 `target_id`。

离线评分器保留原有 `proxy94`。以下指标仅用于工程诊断。旧记录缺少 ID 时返回空值。

| 新指标 | 条件 |
| --- | --- |
| `indication_sustained` | 把真值和观测按同格同类一一匹配，中心误差不超过 6.5 cm。在对应 ID 的指示阶段，完整光斑进入目标，速度不超过 7.5 cm/s，连续至少 80 ms |
| `indication_settled` | 对应目标的指示阶段只有一条稳定回执，且在该阶段末尾 |
| `indication_verified` | 前两项均成立，且至少有两条按序独立采集的图像记录在先 |

固定场景仍可能漏掉首次观测完全为空的目标。每个候选区最多支持 8 个检测，超量会中止。以上指标未修改比赛分值。

### 复测

同步两端代码后，在工作台选择模型和策略，依次运行静态测试和仿真任务。对照测试应固定场地、模型、定位、相机与任务版本，保留每轮编号。对照策略同样使用新的异步图像链路。与早期版本做耗时比较时应注明这个差别。

独立命令默认保留原始策略。模型服务就绪后，可以在板端使用 `QUAD_H25_POLICY=adaptive ./run.sh static "sample-$(date +%s)"`。板端模型选择由实际启动的服务决定。测试所需的 Python 环境包含仓库的 `mission_planner`、NumPy、OpenCV 和 jsonschema。在仓库根目录运行离线回归，无需启动模型、ROS 或仿真。

```bash
PYTHONPATH="$PWD/mission_planner:$PWD/support/optional/edge_h25" python3 -m pytest -q \
  support/optional/edge_h25/test_scheduling.py support/optional/edge_h25/test_evidence.py \
  support/optional/jxg_web_server/simulation/workbench/test_agx.py mission_planner/test
```

## 已部署机器上复跑

以下命令中的 SSH 主机应配置为本人可登录的 Jetson。启动模型后保持登录会话，用户服务随会话结束可能停止。模型仅监听 AGX 本机。测试编号不可重复。

在 AGX 执行

```bash
cd ~/ros2/quadcopter/support/optional/edge_h25
mkdir -p ~/quad-edge/logs
systemctl --user start quad-h25.service
curl -fsS http://127.0.0.1:18080/health
# 健康检查返回 ok 后，在独立终端采样，测试结束用 Ctrl-C 停止
python3 -Bu monitor.py > ~/quad-edge/logs/bench-next.jsonl
```

在 AGX 另一个终端执行静态任务

```bash
cd ~/ros2/quadcopter/support/optional/edge_h25
./run.sh static bench-next
python3 -B robustness.py
```

在 PC 工作区执行闭环任务。需要已有 `~/quad-sim` 部署、已打包的 PX4 与 Gazebo 插件，以及支持无交互认证的 SSH 别名或现有 SSH ControlMaster。选择其一即可。SSH 会话传输双向 JSON 数据，勿把模型端口对外开放。

```bash
edge=Quadcopter/support/optional/edge_h25
docker start quad-sim-sim-1
export EDGE_SSH=jetson@192.168.1.50
# 如使用已连接的 SSH 复用会话，在当前 shell 设置 EDGE_CONTROL 为其控制套接字路径
python3 "$edge/link.py" run-next
flight="$HOME/quad-sim/artifacts/edge-h25/run-next"
python3 "$edge/evaluate.py" "$flight" agx-test/assets > agx-test/run-next-score.json
```

PC 的 `grid.png` 为动态更新的地面站，`ground.jsonl` 记录逐帧位姿、命令阶段、证据编号和响应时间，`counts.json` 可事后回调。AGX 的 `~/quad-edge/runs/<编号>/` 保存任务日志、证据、格子裁图与结果。原始定位日志在 `~/quad-edge/pointlio/<编号>/`。模型不再需要时，在 AGX 执行 `systemctl --user stop quad-h25.service`。

## 搭建说明

- PC 在工作区运行 `python3 Quadcopter/support/optional/edge_h25/make_refs.py Build/nuedc/raw3 agx-test`。依赖 ImageMagick、OpenCV、NumPy 和原始题目附件。把 `assets` 与静态验证用的 `static` 复制到 AGX 的 `~/quad-edge/`。飞行路径不读 `static` 和标注。
- 固定相机测试可在 PC 将 `calibration.py` 复制到 `~/quad-sim/artifacts/edge-h25/`，执行 `docker exec -e LIBGL_ALWAYS_SOFTWARE=1 quad-sim-sim-1 /entry xvfb-run -a python3 -Bu /artifacts/edge-h25/calibration.py`。把产出的 `calibration` 目录同步到 AGX 的 `~/quad-edge/`。在 AGX 运行 `./run-probes.sh` 会覆盖 `logs/probes.jsonl`，请先保存旧结果。
- 在 AGX 的 `~/ros2/quadcopter` 加载 ROS 2 Humble，执行 `colcon build --packages-up-to flight_system mission_runner mission_planner yolip --executor sequential`。需安装 Python 的 OpenCV、NumPy 与 pybind11 开发包。
- 将 Qwen3VL 8B Instruct Q8_0 和配套 F16 mmproj 放入 `~/quad-edge/models/`，名称见 `model.sh`。本次 llama.cpp 版本为 `8f3abefc738d5bd2a69160ec861281716094ece5`。AGX 的构建及注册命令如下。

```bash
cd ~/quad-edge
export PATH=/usr/local/cuda/bin:$PATH
cmake -S src/llama.cpp -B cuda -DCMAKE_BUILD_TYPE=Release \
  -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 -DGGML_NATIVE=OFF \
  -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF -DLLAMA_OPENSSL=OFF \
  -DLLAMA_BUILD_UI=OFF -DLLAMA_CURL=OFF -DGGML_CUDA_FA_ALL_QUANTS=OFF -DGGML_CCACHE=OFF
cmake --build cuda --target llama-server -j6
mkdir -p ~/.config/systemd/user logs
cp ~/ros2/quadcopter/support/optional/edge_h25/quad-h25.service ~/.config/systemd/user/
systemctl --user daemon-reload
```

## 适用边界

- 9×7 场地按题目比例布置，起点 A9B1。更换禁飞区需要同步场景贴图、`field.json` 和离线标注。每次任务只允许一次整场巡查技能，单格复核次数由策略决定。推理超时默认补拍。复拍结果按类别与距离求交集，弱目标可能被过滤。
- 用 AGX 的 Point‑LIO 和 IMU 传播结果做定位，固定针孔相机模型做俯视校正。配准只平移图像，不能替代真实标定或导航。已知模板覆盖五种动物各一种姿态，结论只适用于此图集。
- 模型不直接发速度。上下文 8192，单并发。systemd 软硬限制作用于服务 cgroup，CUDA 统一内存仍需看整机 MemAvailable 与 Swap。三路 INA3221 读数之和为板载监测值。
- 评分为本地工程估算。明细见 `evaluate.py`，降落角分别报告端点和中段拟合。激光按机体中心垂直投影估计。未实现实体地面站、灯光与激光器验证，不能作为官方评分。

## 复测仿真位姿中断

`EDGE_TEST_POSE_GAP=1 python3 "$edge/link.py" gap-next` 在第五格完成后模拟约 0.52 秒取不到可用位姿，默认不开启。日志在 `simulation.log` 和板端 `events.jsonl` 中分别记录 `pose resumed` 和 `reacquired`。只有在正常的巡查、瞄准、过渡或进场阶段，主机验证连续两帧新鲜位姿后，AGX 才检查飞行状态、位置跳变、速度和高度，并通过 `maintain` 开始新的目标控制。旧 PID 不跨断流继续使用。超过约 1 秒、模式丢失、运动状态不可信或处于起降阶段时，结束仿真任务并请求 PX4 自动降落。持续失去遥测时无法单凭此路径确认落地。

这只测试仿真端读取短时中断。没有测试真实传感器、网络长期断连或重新起飞。

### 首帧报空后的补拍实验

默认关闭。只在仿真用的 AGX 任务进程环境中显式设置 `H25_EMPTY_REVIEW=1` 并选择 `adaptive` 才会启用。将 `vision.py`、`evidence.py`、`edge.py` 一起部署，避免旧检测器缺少质量参数。

首帧没有候选，且局部配准、亮度校正后格内的 7 × 7 前景能量峰值达到检测预筛阈值的两倍时，请求新曝光。每架次最多触发 6 格。第二帧出现候选仍需第三帧支持，不能凭残差创建目标。因预算耗尽跳过的格子单独记录在 `scheduling.empty_review.exhausted`。每格上限仍为三帧。

可先在工作站运行 `python3 shadow_empty.py 模板目录 架次目录A 架次目录B`。输入为原始相机记录、曝光时的 Point-LIO 位姿和板端首帧候选。每次独立隐藏一个阳性格的全部首帧候选，保留原图，统计是否触发补拍。正常回放也统计额外空格。没有实际拍第二帧的记录不能用于计算补拍召回率。此方法无法模拟底图相似、遮挡或相机故障导致的图像信息丢失。

### 用随机印刷地图比较两次飞行

这组脚本只在已配对工作站的私有 Gazebo / PX4 SITL 中运行。仿真容器使用当前版本的 `simulation/flight.py` 和 `survey_print.py`。保留工作台连接，等其他任务和模型释放后再启动。需要 OpenCV、NumPy、ImageMagick 和本地原题图片。以下命令在仓库根目录执行。变量 `raw` 指向原图目录，`refs` 指向含空白地图和五种模板的目录，`socket` 指向已有的配对 AGX 管理连接的 SSH ControlPath。工作台使用单独的受限连接传输激光雷达数据。

```bash
set -euo pipefail
: "${raw:?}" "${refs:?}" "${socket:?}"
edge=support/optional/edge_h25
folder=$(mktemp -d)
python3 "$edge/draw_survey.py" "$raw" "$folder/field" --seed 2026122905
ssh_agent=(ssh -T -F "$HOME/.config/quad-workbench/ssh_config" -S "$socket" quad-agx)
trial=survey$(date +%s%N)
files='edge.py evidence.py vision.py review.py routes.py mission.json field.json monitor.py scheduling.json scheduling.py run.sh workbench_agent.py survey_fault.py aim_control.py'
(
  cd "$edge"
  sha256sum $files > "$folder/build.sha256"
  tar -cf - $files | "${ssh_agent[@]}" "set -e; umask 077; cd ~/quad-edge; mkdir -p trials; mkdir trials/$trial; cd trials/$trial; tar -xf -; test -x run.sh"
  "${ssh_agent[@]}" "cd ~/quad-edge/trials/$trial && sha256sum -c -" < "$folder/build.sha256"
)
python3 -Bu evaluation/campaign/h25_pair.py "$folder/field" "$trial" "$socket" 2>&1 | tee "$folder/clean.log"
python3 -Bu evaluation/campaign/h25_pair.py "$folder/field" "$trial" "$socket" --drop-first 2>&1 | tee "$folder/drop.log"
```

- 每对按 `first`、`review` 顺序串行执行。两者均使用 8B 和自适应策略。基准保留已有的阳性复核，实验组额外允许首帧报空时复核。将空文件 `STOP` 放在 `$folder` 内可阻止下一次起飞。失败保留全部日志并中止后续架次。只补跑缺失的一侧时指定 `--mode first` 或 `--mode review`，仍需保证干预、版本与地图一致。
- 生成器给出 8 个有动物的格子，其中有同类同格、异类同格和跨界相邻目标。预留起点与禁飞格，默认场景不改动。种子和标签只留在工作站。视觉端使用同一空白地形和已知模板。该分布只能测试重排与首帧复核。
- `--drop-first` 在本轮首个单候选格、首个多候选格隐藏全部首帧候选。保留照片、残差与原始候选审计记录。控制侧没有标签输入。此测试不覆盖连续漏检、目标被遮挡和原图损坏。
- 隔离任务把会话临时文件放在容器 `/dev/shm`。导航数据用私有 Unix 数据报跨容器传输，仍校验数据时效和传播时间。丢包与最大到达间隔记入每个架次对应的主机日志。默认工作台继续使用原通道。

从 `finished` 行取出路径并分别评测。没有完成的架次不得当作成功样本。输出的 `same_injection` 为真且 `withheld` 非空时，才可按同格同类别漏检对照。工程估分允许路过目标，评价恢复优先检查逐个身份、独立曝光、指示阶段的持续命中和机载稳定回执。

```bash
bench=evaluation/campaign
for mode in clean drop; do
  mapfile -t ids < <(awk '/^finished /{print $3}' "$folder/$mode.log")
  test "${#ids[@]}" = 2
  runs=()
  for id in "${ids[@]}"; do
    path="$HOME/quad-sim/artifacts/edge-h25/$id"
    runs+=("$path")
    python3 "$edge/evaluate.py" "$path" "$refs" --draw "$folder/field/draw.json" > "$path/score-v2.json"
  done
  python3 "$edge/audit_survey.py" "$folder/field/draw.json" "$refs" "${runs[@]}" > "$folder/$mode.json"
  python3 "$bench/review_h25.py" "$folder/$mode.html" "${runs[@]}"
  python3 "$edge/shadow_gate.py" "$refs" "${runs[@]}" > "$folder/$mode-shadow.json"
done
```

`shadow_gate.py` 仅离线试算一像素配准偏差对复核预算的影响。保留原有两倍峰值门槛，再要求观测超出背景 3 × 3 邻域的颜色范围后仍有一倍检测能量。对有候选的格子逐个和两两屏蔽，按仿真巡查顺序重算六次复核预算。它给出能否请求新图，无法证明新图包含目标。默认控制策略未引入此项。

若出现持续命中但机载回执超时，运行 `python3 aim_audit.py scheduling.json 架次目录A 架次目录B`。使用当次板端同一份配置。按 Point-LIO 时间、原始局部目标位置和水平速度复核，打印最近误差、末端误差、微调序列以及连续满足条件的最长时长。微调不移动验收点。该工具只解释回执，不改写实际结果。

### 定位数据链路诊断

若出现 `stale Point-LIO`，保留 `simulation.log`、板端 `pointlio/架次号/sensor-stats.csv` 和工作站本次会话的 `lio-sent.csv`、`lio-received.csv`。工作站侧的发送与容器接收使用同一内核单调时钟，可按仿真时间和校正时间连接两份 CSV。发送前已出现长时间间隔时，先核查板端及 SSH 回传。发送规律而接收间隔过长时，检查本机套接字队列和调度。两端各保留最近四万条记录，关闭时一次写盘，进程被强制结束可能没有 CSV。该诊断不改变时效检查。脚本会提前在印刷目录上一级保存架次号对应的实验配置，便于找回被中止的架次。

### 定位中断与控制时钟复测

使用上文随机地图的单架次命令。仅在已配对工作站、私有仿真实例、独立 AGX 快照和共享内存模式下允许注入。默认 `--lio-test off` 保留原控制逻辑。测试前核对飞行锁、工作台和设备负载。不要与检测器漏检实验叠加。

| 模式 | 条件 | 预期 |
|---|---|---|
| `guard` | 开启时效检查，不主动屏蔽数据 | 检查等待新帧的频率和任务完成情况 |
| `short` | 第五格以后遇到空格，在仿真接收端屏蔽 360 ms 的定位更新 | 暂停控制更新，取得两帧新观测，AGX 确认后继续 |
| `long` | 同一点屏蔽 1500 ms | 退出任务，PX4 自动降落，收到停桨证据 |

这些时间是注入器的单调时钟目标值。实测时另报第一条至最后一条被屏蔽数据的时差。原始接收记录保留 `withheld` 状态。AGX 的 MID-360 点云计算和 Point-LIO 仍在运行。这个实验无法代表机载硬件断电或真实雷达故障。

```bash
# 复用本节前文的 folder、trial、socket 和 edge。每次只运行一种模式。
probe=short
unit="quad-h25-$probe-$(date +%s)"
log="$folder/$unit.log"
systemd-run --user --unit="$unit" --working-directory="$PWD" \
  -p "StandardOutput=append:$log" -p StandardError=inherit \
  -p RuntimeMaxSec=840s -p TimeoutStopSec=55s -p Restart=no \
  /usr/bin/python3 -Bu evaluation/campaign/h25_pair.py "$folder/field" \
  "$trial" "$socket" --mode first --lio-test "$probe"
systemctl --user show "$unit" -p MainPID -p ActiveState -p SubState -p Result
```

等待期间可用 `journalctl --user -u "$unit"` 和 `tail "$log"` 观察。终端或等待命令退出后先查单元、飞行锁和最后一条遥测，避免重复启动。需要停止当前试验时使用 `systemctl --user stop "$unit"` 并核实仿真和板端退出。单元不自动重试。长中断保护正常时，执行器仍返回未完成，主机命令非零退出，保留失败记录。任务状态和保护检查分开读取。

```bash
# 确认单元结束后在仓库根目录执行
run_id=$(awk '/^begin /{print $3}' "$log" | tail -1)
run="$HOME/quad-sim/artifacts/edge-h25/$run_id"
python3 "$edge/audit_timing.py" "$run" > "$folder/$unit-timing.json"
```

- `audit_timing.py` 按仿真时间和校正时间配对，统计本机进程到容器的投递时延、控制输入年龄、校正传播时间及重复使用的样本。机载和工作站的单调时钟只分别作差。板端 `control_interval_ms` 记录超过 100 ms 的控制间隔。容器 `exchange_ms` 测的是请求响应往返。它们都不能单独定位网络故障。
- 测试模式下，25 Hz 控制遇到同一帧，或观测年龄超过 30 ms，会先等至多一个 50 Hz 发布周期。未取得新帧就制动。时效检查也覆盖控制循环本身，避免间隔过长时把新观测接到旧 PID。过期的速度回执直接拒绝。原始 200 ms 传输门限、300 ms 传播门限和 C++ 的 500 ms 检查未放宽。
- 一秒恢复窗口从最近一次有效控制采样开始。恢复需要新的雷达校正时间、两帧递增且相互一致的观测、有效 Offboard 模式和原飞行边界。机载端再核对阶段、位移、高度和速度，重新执行原目标并重置稳定累计。起降阶段、在途曝光、位姿与定位同时超时、控制失联和数据异常都不会强行续飞。
- `interruption.protection_passed` 为额外的试验检查。严格要求首条至末条被屏蔽消息对应的仿真区间内没有新的任务控制采样。与是否使用过期定位、是否完成任务分别统计。制动期间 PX4 仍在工作。该指标不能解释为飞控没有输出或飞行器完全静止。
- 下降阶段仅处理上一定位时间戳原样重复的情况。等待 20 ms 后立即制动，最多再等一个 100 ms 雷达周期，且距离上次控制不得超过 200 ms。两帧观测均需有更新的校正、位置连续、速度和模式正常。不会在下降中调用重获目标接口。超出边界时交给仿真自动降落。起飞阶段仍按原规则中止。
- `intervals_over_80ms` 对齐同一对相邻接收报文的仿真、发送和接收间隔。两端间隔之差为本机投递用时的变化。另查 `missing_in_window` 判断是否有发出却未收到的数据。即使主机输入间隔偏长，也不能只凭这些观测区分上游计算、网络和调度。用 `extended_waits` 复查下降时是否实际触发了额外等待。
- 在时效试验中，25 Hz 的下个采样周期从上次有效控制采样计时。等待定位不占用下一周期。用 `post_recovery` 独立检查重获后第一帧的序号、仿真时钟前进及主机控制间隔 40 至 200 ms。字段缺失时标记为未知。重获成功、任务完成与恢复后的采样节拍是三个独立指标。

### 地面站写入与控制节拍

上一节的私有 `guard`、`short`、`long` 三种模式使用 [StationWriter](station_io.py)。默认 `off` 模式保持同步输出，普通工作台不注入延迟。命令收到后仍需通过序号、速度、控制时间和 Offboard 状态检查。主机更新速度设定后才交出本帧报告。记录的 `setpoint_ns` 是主机设置返回的时刻，不能用来声称 PX4 已经采纳了该指令。超过 200 ms 的速度回执不应用。若更新调用本身超过时限，立即制动。

后台线程按序写入 `ground.jsonl`，独占格子和轨迹。在积压时只合并显示刷新请求，所有事件都单独写入。地图和计数文件分别用原子重命名更新，两个文件之间仍可能有短暂版本差异。写入失败、缓冲达到 512 条或收尾超时不能报告任务成功。为自动降落留出额外的观测空间，落地后最多等待后台线程 5 秒。异常退出时可能存在未写完的尾部数据，检查 `station.jsonl` 和实际停桨记录。

**离线对照**

从前文的独立试验中选取含有 60 格记录及最后一格后连续 45 帧的归档。用 1.1 秒人工等待模拟慢写，保持 200 ms 速度时效保护。离线探针只调用本地测试对象，不需要配对或仿真。一个回放目录只能生成一次。

```bash
python3 "$edge/station_probe.py" "$archived_run" "$folder/replay-$(date +%s)"
```

**定向仿真**

沿用上一节的工作区、设备空闲检查、配对连接和用户服务。命令中的 `folder` 指向带有 `field` 子目录的独立试验目录。在板端上报第 60 个格子时暂停一次后台写入者，持续 1100 ms。不能同时遮挡候选、主动中断定位或切换到空格复核策略。

```bash
unit="quad-h25-station-$(date +%s)"
log="$folder/$unit.log"
systemd-run --user --unit="$unit" --working-directory="$PWD" \
  -p "StandardOutput=append:$log" -p StandardError=inherit \
  -p RuntimeMaxSec=840s -p TimeoutStopSec=55s -p Restart=no \
  /usr/bin/python3 -Bu evaluation/campaign/h25_pair.py "$folder/field" \
  "$trial" "$socket" --mode first --lio-test guard --slow-station
```

确认服务已结束后复核。主机收到回复的时刻、主机完成速度设定的时刻、地面站记录和渲染时刻来自同一个主机单调时钟。以暂停边界外各一条速度记录为界，统计内部更新次数及跨边界最长间隔。`continuous` 检查有更新、没有重获且间隔及设定年龄最多 200 ms。`within_two_ticks` 另以两个 25 Hz 周期即 80 ms 检查。两者与任务是否完成分开看。缺少暂停前后记录、控制序号断裂或最终计数不一致时不出具通过结论。

```bash
run_id=$(awk '/^begin /{print $3}' "$log" | tail -1)
run="$HOME/quad-sim/artifacts/edge-h25/$run_id"
python3 "$edge/audit_station.py" "$run" > "$folder/$unit-station.json"
python3 "$edge/audit_timing.py" "$run" > "$folder/$unit-timing.json"
```

配有 pyulog 的离线环境还可以核对模拟飞控日志。以下核查使用第一条采样与最后一条设定均在慢写窗口内的观测所对应的仿真时间，不将工作站单调时钟和飞控时钟直接相减。

```bash
python3 "$edge/station_ulog.py" "$run" > "$folder/$unit-px4.json"
```

`vehicle_local_position_groundtruth` 仅用于飞后比对水平相对位移。近邻时间误差超过 12 ms 或相对位移差超过 40 mm 时拒绝合并。不同话题写入 ULog 的采样频率不同。检查 `dropouts`、`logged_modes_ok` 与实际话题样本数，不能由低频日志推算每条 MAVLink 消息的接收时间。

### 末端瞄准与余速

仅在上述私有试验目录和模拟链路使用。新策略只处理已确认目标的水平瞄准，保持原航线、分类、多帧关联和任务完成判据。Web 默认部署及静态模式不启用新策略。

| `--aim-profile` | 视觉落点 | 末端控制 |
|---|---|---|
| `classic`（默认） | 108 像素补丁上的旋转模板 | 原有离散微调 |
| `damped` | 与对照相同 | 从 Point-LIO 位置、速度和上次速度指令估计偏差，连续阻尼 |
| `interior` | 在原始透明模板上寻找离轮廓最远的点，按检测角度旋转，再补局部配准偏移 | 同 `damped` |

识别中心和瞄准点分别存储。关联采用不同曝光的中心中位数，瞄准取最近一次匹配的观测。内点坐标和加配准后的坐标都要在格心每轴 ±245 mm 内，否则保留原候选并标记 `fallback`。新控制器送给 C++ 的临时水平偏移上限 32 mm，变化上限 240 mm/s，单步至多 12 mm。超过 100 ms 的定位间隙清除控制器记忆。机载判定使用未叠加控制补偿的固定瞄准点，半径 9 mm，速度不超过 50 mm/s，连续 120 ms，最长等待 3.5 s。飞后独立复核姿态与位移记录、原始图像、独立帧、目标身份、整斑余量和低速持续时间。

用上文随机地图章节生成场地和私有快照。以下命令每次只选一种策略，笔记中保存运行编号和场地纹理哈希。同图对照需复用同一张图，不叠加首帧屏蔽、定位中断或地面站延迟。双方条件不同或中途失败必须保留并分列说明。

```bash
profile=interior
bench=evaluation/campaign
log="$folder/$profile.log"
test ! -e "$log"
python3 -Bu "$bench/h25_pair.py" "$folder/field" "$trial" "$socket" \
  --mode first --lio-test guard --aim-profile "$profile" 2>&1 | tee "$log"
id=$(awk '/^finished /{print $3}' "$log")
test -n "$id"
run="$HOME/quad-sim/artifacts/edge-h25/$id"
draw="$folder/field/draw.json"
test ! -e "$run/score-v2.json"
python3 "$edge/evaluate.py" "$run" "$refs" --draw "$draw" > "$run/score-v2.json"
python3 "$edge/audit_exposure.py" "$refs" "$run" > "$folder/$profile-camera.json"
python3 "$edge/audit_approach.py" "$run" > "$folder/$profile-control.json"
python3 "$edge/aim_windows.py" "$draw" "$refs" "$run" > "$folder/$profile-windows.json"
python3 "$bench/review_h25.py" "$folder/$profile.html" "$run"
```

`audit_exposure.py` 仅复查自然观测的 first 模式。按采集序号取相机原图和当时的 Point-LIO 位姿，重做透视变换、候选检测和投票。不同平台的 OpenCV 匹配分数允许 0.002 的绝对差，位置、类别、角度、内点和局部目标必须一致。`audit_approach.py` 对连续控制从原始定位和指令历史逐帧复算，排除已切换到下一阶段的最后一条命令。它核对板端输出，不能代替飞控执行反馈。

`aim_windows.py` 的 `--export` 可把同图已完成架次的瞄准区间写入空目录。`aim_response.py` 接受按时间排列的多个窗口文件，估算滞后与速度响应。反事实回放在原记录末端截断，无法回答继续等待是否成功。比较切入速度时同时报告进入半径的分母，最终结论使用真实仿真架次。查看 `review_h25.py` 生成的 HTML，选中任意目标，可回看末段一秒及位置误差、水平速度和图像证据。

### 瞄准段的 PX4 日志复核

将仿真 ULog 放入对应的架次目录后，在装有 pyulog 的离线环境中使用上文的 `run` 变量执行。仅处理已经结束、保存了同一架次的完整 ULog、地面站时序和逐 ID 回执的仿真日志。

```bash
python3 "$edge/station_ulog.py" --aim "$run" > "$run/px4-aim.json"
```

结果为 `passed=false` 时进程返回 2 并保留报告。缺日志、缺采样或编号断裂也会报错。回放页面读取同目录下的 `px4-aim.json`，独立显示辅助核查结果。每段取 PX4 日志中实际可用的 OFFBOARD 模式、速度设定、控制使能和失效保护样本。比较同一瞄准区间在 Gazebo 和 `vehicle_local_position_groundtruth` 中的水平相对位移，近邻时间差最多 12 ms，位移误差最多 40 mm。若绝对坐标的 float32 最小步长已大于 40 mm，即使位移偶然相近也拒绝。先检查 `reference` 和 `max_float32_step_mm`。

低频的 `vehicle_global_position_groundtruth` 仅用作独立诊断。取它的时间戳，在线性插值的 Gazebo 水平轨迹上比较短距离位移，不跨越超过 100 ms 的仿真空档。它不能覆盖本地话题复核失败，不能证明飞控逐帧接收，也不参与飞行和命中评价。

跨平台原图复算时要记录 OpenCV 版本。若重投影后匹配分数不一致，优先对照板上保存的校正图块，区分图像变换差异和模板匹配差异。保留不一致记录和原检测阈值。

### 机载回执的时间边界

机载稳定保持、定位采样间隔和超时的比较使用整数纳秒，避免 `181.795 - 181.675` 这样的浮点差值把 120 ms 判为少一拍。位置和速度判据不变。恰好 100 ms 不触发断流重置，超出 1 ns 会触发。恰好 3.5 s 时先超时。用下面的命令从原始 Point-LIO 数据复核当前实现何时会给出首个终态，依赖仓库中 mission_planner 及其 jsonschema 依赖。

```bash
PYTHONPATH="$PWD/mission_planner" python3 -B "$edge/audit_dwell.py" "$run" > "$folder/receipt-clock.json"
```

记录中的 `recorded_seq` 是原始回执，`replayed_seq` 是固定既有轨迹时新算法的首个回执。出现提前时应复查该时刻为止的低速完整光斑，并做新场地闭环复测。回放不模拟提前切换后的运动，不改写原评分。
