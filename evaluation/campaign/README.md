# 三年赛题与跨场景评测

[PX4 任务库](../../support/optional/fieldkit/README.md) · [H25 板端联调](../../support/optional/edge_h25/README.md)

开发时先做三道电赛题的固定场景回归，再分别测相机和布局变化。视觉策略使用公开的 MissionBench 冒烟样例调试。报告中分开列出执行、到位、答案和评估状态，保留失败。任务全程使用虚拟飞行器。

| 仿真任务 | 复核重点 |
| --- | --- |
| 2024 盘点与二次飞行 | 识别货位和二维码，持久化本轮索引，再用抽签码核验复查位置 |
| 2025 野生动物巡查 | 分别记录覆盖、识别、目标归属、逐个指示和返航，区分路过目标与主动瞄准 |
| 2026 投送与搭乘 | 用轨迹、接触和电机状态分别核对发车、相对位置、完圈和停桨 |
| MissionBench | 区分环境初始化、执行、到位和回答，各配置使用一致的步数预算 |

## 电赛测试

在工作站的仿真容器中从仓库根目录运行下列子命令。先通过控制台选择 AGX 仿真、启动 8B，并确认飞行资源空闲。二维码索引每轮新建，只有盘点通过才进入复查。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
set -e
series=league$(date +%s)
runner=support/optional/fieldkit/run.py
xvfb-run -a python3 -Bu "$runner" inventory --index "$series"
xvfb-run -a python3 -Bu "$runner" lookup --index "$series" --card ticket.png
xvfb-run -a python3 -Bu "$runner" delivery
xvfb-run -a python3 -Bu "$runner" ride
```

2024 需要逐码重排时参见 [随机码面、教师命令与跨架次核验](../../support/optional/fieldkit/README.md#2024-随机码面与二次飞行)。

2025 从工作台选择 H25 按需复核模式。先确认 MID360 仿真插件可用、板端已部署当前代码、使用 Point-LIO。等待降落和评分归档后再启动下一架。每架次都有编号。下面的脚本从板端候选、工作站相机和评测轨迹生成离线回放。

```bash
python3 evaluation/campaign/review_h25.py /tmp/h25.html "$run_a" "$run_b"
python3 support/optional/edge_h25/shadow_empty.py "$assets" "$run_a" "$run_b"
```

`run_a`、`run_b` 为两个包含图像和日志的架次目录，`assets` 为不含当次抽签答案的空地貌和动物模板。2024/26 通过 fieldkit 的独立审计检查任务条件。H25 的 `proxy94` 是原有工程分数。双重确认还要求同一目标 ID 对应多个有效曝光、有效稳定回执和离线轨迹。光斑必须在自身瞄准阶段完整覆盖，低速且连续至少 80 ms。不能用飞越目标代替确认。

2025 换图测试见[随机印刷地图的配对流程](../../support/optional/edge_h25/README.md#用随机印刷地图比较两次飞行)。首帧漏检实验在配对 AGX 的独立快照中执行，默认地图、公共脚本和实机路由不变。
2025 定位链路见[时序审计与受控中断](../../support/optional/edge_h25/README.md#定位中断与控制时钟复测)。区分任务完成、控制采样中断、AGX 重获目标和 PX4 落地停桨。

[地面站慢写对照](../../support/optional/edge_h25/README.md#地面站写入与控制节拍)单独检查主机收到回执、更新速度设定和写入显示记录三个时刻。私有试验启用后台写入后，可在逐目标回放中跳转到显示暂停窗口。

[末端瞄准与余速](../../support/optional/edge_h25/README.md#末端瞄准与余速)可在私有仿真中对照原始微调、连续阻尼、原图内点加阻尼。独立复核实际图像和控制输出，回放按目标显示 9 mm 切入速度和末端一秒。跨架次按同一张图的动物位置与种类配对，目标编号只在一次执行中有效。

## MissionBench 诊断

[项目主页](https://gomtae.github.io/publications/missionbench)和[论文](https://arxiv.org/abs/2607.22014v2)描述完整基准。这里只使用[公开仓库的资源清单](https://github.com/FraunhoferIVI/MissionBench/blob/1a19cd3178df0d9ffa1c80054de456db975052b3/configs/environments.yaml)，固定在该提交。资产按其原许可使用，目录在仓库外。三套环境包分别是 NHEnv、CityEnv、ForestEnv。当前下载的测试包有 32 份配置，默认测试索引实际引用 24 份。其中有 1 份也属于 3 个冒烟任务。隔离三个调试用例后有 23 份独立测试配置。截至第十轮已首次尝试其中 6 份（含初始化中止），剩余 17 份。用 `mb_split.py` 读取当前清单，异常和中止也算已尝试。

将原始压缩包和独立的 Python 3.10 环境放在 `MB_HOME` 下。将 `MB_REPO` 指向上述固定版本的源码目录。Cosys-AirSim 客户端用 3.3.0，还用到 PyYAML、Pillow、NumPy、OpenCV。工作台网关使用回环地址 18773、18771。运行目录须已配置飞行锁。仅仿真时使用，不要连接实机。

```bash
base="${MB_HOME:-$HOME/quad-missionbench}"
upstream="${MB_REPO:-$HOME/MissionBench}"
py=$base/client/bin/python
bench=evaluation/campaign
"$py" "$bench/missionbench.py" "$base/test_dataset.zip"
for scene in NHEnv CityEnv ForestEnv; do
  "$py" "$bench/unpack_scene.py" "$base" "$scene"
done
export VK_DRIVER_FILES=/usr/share/vulkan/icd.d/nvidia_icd.json
export VK_ICD_FILENAMES="$VK_DRIVER_FILES"
"$py" "$bench/mb_run.py" "$upstream" "$base" --unit 0 --steps 0
"$py" "$bench/mb_run.py" "$upstream" "$base" --unit 0 --steps 20 --grounded --confirm-read
```

- `--unit 0/1/2` 分别对应住宅、城市、森林。默认只初始化和采图。非零步数需要已配对的 AGX 8B 模型在线。启动时检查工作台、飞行锁、航向和起点。UE 场景为独立无窗口实例，使用私有配置和本地随机端口。初始化只放置一次，后续由 SimpleFlight 移动。
- 默认策略输出一个受约束的相对动作。`--grounded` 让模型框选可见细节或物体，再通过图像误差选择相对移动。小图用于定位，原始画面用于局部复核。`--full` 可对照全分辨率。`--confirm-read` 只供读字任务使用，同一答案需在不同帧复现，最终框须接近中心。跟踪丢失会清空用于比对的历史。不要在只要求观察的任务上强求读字。
- 模型只能收到任务文本、第一人称图像和相对动作相关信息。位姿仅供仿真驱动和事后复核。推理期间物理暂停，墙钟耗时与仿真时间不同。光流三角测距模块仅供诊断。相对动作量化、暂停、图像缩放和自主停机策略均为本地实验设置。
- 启动场景时用有内存限制的用户级临时服务，下面以森林为例。停止服务时会回收该次进程组。禁止并行占用同一工作站和模型。

```bash
unit_name=quad-mb-$(date +%s)
systemd-run --user --collect --unit="$unit_name" --working-directory="$PWD" \
  --property=MemoryHigh=2350M --property=MemoryMax=2770M \
  --property=RuntimeMaxSec=16min --setenv="VK_DRIVER_FILES=$VK_DRIVER_FILES" \
  --setenv="VK_ICD_FILENAMES=$VK_ICD_FILENAMES" \
  "$py" -u "$bench/mb_run.py" "$upstream" "$base" --unit 2 --steps 20 --grounded
journalctl --user -u "$unit_name" -n 30
```

首行日志输出独立试验目录。待结果文件落盘后执行以下命令，其中 `trial` 是该目录。可在末尾追加多个目录进行对照。

```bash
"$py" "$bench/mb_audit.py" "$upstream" "$base/test_dataset.zip" "$trial"
"$py" "$bench/review_mb.py" /tmp/flight.html "$base/test_dataset.zip" "$trial"
```

[上游几何评测函数](https://github.com/FraunhoferIVI/MissionBench/blob/1a19cd3178df0d9ffa1c80054de456db975052b3/experiment_automation/recalculate_metrics.py)在任务结束后读取参考点。最近距离来自初始点和各步结束点，终点按各轴与航向容差判定。答案本地逐字比较，仅忽略大小写和首尾空白。没有标答的任务为 null。未接入外部模型裁判，`reported` 仅表示提交了答案，`official_score` 始终为空。不要用这些运行对外宣称正式排名。

### 串行调度

`batch.py` 默认仅借用已启动的 AGX 仿真 8B，会在批次内逐个运行不重复的样例。需要从空闲本机模式自动启停时，显式添加 `--manage-model`。本机模式下已连接的监控会保留，只有设备空闲、两种模型均停用且可用内存超过 13500 MiB 才能启动。自动重连尚未完成时，等待工作台恢复遥测后再执行。结束时核对设备、作业编号和占用状态，只释放本轮启动的模型，保留原有连接。原先就在 AGX 仿真模式运行的 8B 可借用，结束后继续运行。管理模式在连接未建立或清理失败时需要检查工作台，避免重复启动。

```bash
"$py" "$bench/batch.py" "$upstream" "$base" 0 1 --confirm-read
```

在资源目录放置 `STOP` 可请求批次和独立场景退出。批次、动作和资源监控都会检查此文件。保留中止记录。用 `"$py" "$bench/mb_split.py" "$base"` 离线查看未尝试清单。把批处理的样例编号替换为 `--held-out` 后接未尝试的视觉巡检 ID 可选择配置，策略按指令自动决定，固定 20 步，不能同时传入 `--confirm-read`。

主机与 AGX 的内存分别检查。主机预留至少 8704 MiB，环境变量 `MB_RESERVE_MIB` 只可上调。住宅、森林、城市另加 2400、2600、4352 MiB。启动前检查其他负载、内存压力和飞行锁。场景运行中每约 200 ms 检查主机内存和压力，每约 1 秒检查 Blender。触发保护只回收私有场景，记录在 `resources.jsonl`。所有飞行示例都应在独立、限制内存的用户服务中执行，城市批次单独设置 MemoryHigh=4096M、MemoryMax=4352M，并传入 MB_RESERVE_MIB=9216，启动前至少需要 13568 MiB 可用。主机出现并发重负载时推迟飞行，只做轻量离线复算。城市批次已实际触发过内存压力保护。服务退出时检查工作台模型、锁和进程组，确认恢复正常。

### 首测与诊断的区别

- 只用 `--held-out` 记录首次尝试。即使加载场景时被保护中止，原始试验也保留在清单中。严禁删除记录后冒充初次运行。
- `--retry-init RUN` 按原运行编号重试一次，只处理资源保护在第一帧前中止的情况。已有任何图像、状态、动作、决策或先前重试时拒绝。保留 `split=retry` 与 `retry_of`。用户的 STOP 禁止重试。
- `--compare-approach RUN` 为已提交过答案且明确要求接近目标的视觉巡检提供一次对照。仅接受非读字任务，需按首测同样的预算和资源限制运行。新记录带有 `split=comparison` 和 `comparison_of`。两类诊断都可以替换批处理中原有的选项及编号，不能和首次尝试混用。
- `mb_approach.py` 仅用于上述对照。相邻观测的名称和区域面积不一致时，重新定位一次。连续两帧出现居中的接近证据，才触发局部复核。目标面积是视觉启发式判断，物体姿态变化、框抖动、遮挡均可能误导它。最终是否到位仍按上游几何判据独立核验。
- `mb_trace.py` 复算前检查执行代码与保护模块哈希，重放相对动作、核对每步落点和裁图请求。复核不同执行版本须分别传入相应的冻结目录。报告中的模型请求数来自已完成的定位、重定位与复核记录。首测和对照分开复算，再合并到回放中。

### 离线诊断

`mb_budget.py` 只在已中止且存在一条未回执指令的旧记录上分析剩余步数。使用参考点、容差和允许残差构造乐观上界。通过该检查不代表任务可完成。不能将该模块接入在线控制。

`mb_search.py` 对首帧未发现目标的旧记录给出首次分歧动作。最多三次转向，未观测到的新视角不补造结果。只做离线建议，未接入首测策略。

`flow_replay.py` 从上一帧的物体框出发，只允许跨一帧，用双向光流、局部仿射内点、覆盖范围与尺度变化过滤提议。不能提交答案，也不跨越细节核验。输出中的耗时来自原策略，不能直接视为节省的时间。输入可以是多个已归档试验目录。

`part_probe.py` 从已有帧直接定位指定部件。只把任务文本和当前 RGB 图给已连接的 8B 模型，不使用原来的判断或动作。输出新文件，不会覆盖同名试验。需要当前没有飞行任务。

```bash
"$py" "$bench/flow_replay.py" "$base/test_dataset.zip" "$base/runs/1798419245063953750"
"$py" "$bench/part_probe.py" "$base" "$base/runs/1798418907053368812" "/tmp/parts-$(date +%s).jsonl" 2 5 8
"$py" "$bench/mb_audit.py" "$upstream" "$base/test_dataset.zip" "$trial" > /tmp/metrics.json
"$py" "$bench/review_mb.py" --audit /tmp/metrics.json /tmp/flight.html "$base/test_dataset.zip" "$trial"
```

### 相机姿态和远段动作预算

`mb_geometry_replay.py` 只分析已结束的试验。新版 `mb_run.py` 把从已有位姿查询得到的机体角度保存在每帧状态的 `body` 字段中。复核器能并列计算固定安装角与叠加机体姿态时的极线误差，旧记录不补造姿态。角度和位移不进入模型输入。极线误差用于检验假设，不等同于距离误差。

`mb_settle_probe.py` 是独立的短时住宅采样工具，只用于开发样例 0。需要有内存上限的独立用户服务，限制 MemoryHigh=2304M、MemoryMax=2600M，使用 MB_RESERVE_MIB=9728。执行前核对空闲、STOP 和锁。它只记录预设相对移动后的图像与姿态，不调用模型。诊断输出应保存在正式 runs 目录外。

`mb_budget.py --timing` 对已中止的 read-v4 录像分析动作余量，比较仅预留提交、另留读字复核、再考虑设定速度和单条超时三种假设。负数说明在对应假设下步数不足。该脚本会读取参考位置，严禁在控制器中导入。
