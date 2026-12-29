# 电赛工具库与教师示范

这个目录只连接**内置 Gazebo Classic 场地和 PX4 SITL**。2024、2026 使用 `field` 适配器。2025 保留原有 JSON 和 Agent 路径。三者共用工作台、模型路由、任务锁与执行日志。这里没有把新技能接入实机控制器或 UE5。

## 从工作台执行

1. 打开 [工作台](http://127.0.0.1:18771/?workbench)，在「大脑」选择本机或 AGX 推理并等待模型就绪，选择 Gazebo。
2. 选择场地和任务，点「加载世界」。可留空使用默认任务，也可用一句话改述当前目标。选定的任务同时约束可接受结果。切换任务会清空改述。
3. 点击「执行任务」。2024 先遍历，再重置世界并定向复查。右侧可以查货号、查看航线、指示灯和复查结果。默认抽签图是 `ticket.png`，可以把自己的数字二维码图放到工作台宿主机的 `~/quad-sim/artifacts/fieldkit/ticket.png`。更换货架标签后需重新盘点。
4. 2026 伴飞投送和动态起降各跑一圈。两次任务之间重置世界。橙色方块表示车，青色箭头表示飞机。监测切换到实机时，Web 仿真执行入口会锁定。

## 自然语言组合

在 **2024 或 2026 → Agent · 自然语言组合** 输入一句话，选择组合方式，点「仅规划」或直接「执行任务」。预览显示工具顺序、货位和各阶段时长。预览成功或起飞前拒绝后允许原地修改重试。执行时如果场地会话、输入、模型、配置摘要和模式与上次成功预览都相同，会重新验证该计划并复用，不会再请求模型。更换输入后将重新推理。

- **按目标自动组合**　把目标拆成有验收条件的作业、阶段和参数。用前置条件、状态增删和有界广度优先搜索推导最少步骤的顺序。每个工具至多一次，上限 4096 个搜索状态。这里只优化操作数，不优化路径长度或电量。
- **仅复用已验收组合**　只允许 `compositions.json` 收录的阶段组合。库中保存阶段、工具序列和示范编号。每次都从当前输入绑定参数，重新校验工具前提。不同的货位列表、时长和码面可以共享一条示范。未命中时直接拒绝，不会自动尝试其他模式。
- **参数边界**　明确说出起点、终点或伴飞阶段，按执行顺序给出 1 到 10 的整数秒。赛道起点悬停至多 4 秒，投递起点按 3 至 4 秒，搭乘为至少 5 秒，连续伴飞为 2 至 10 秒。仓库抽查输入 1 至 8 个互异的 A1 至 D6 货位，按输入顺序逐一复核。不支持条件、重复、临时航点或任意工具调用。
- **示例**　「起飞后先悬停 3 秒，依次抽查 C1、B4、A6，到终点悬停 2 秒再降落。」或「起飞后悬停 2 秒，和小车伴飞 4 秒，不接触车顶，直接回 H 降落等完圈。」后一句的阶段组合没有被收录，可用来比较两种模式。

语义约束先按实参、场地和明确的冲突排除无效候选，模型从可行候选和“不支持”中选一项。明确任务可能只剩一个可行候选。中文匹配和阶段绑定有局限，建议对陌生措辞先看计划。控制器在起飞后不接受模型直接改变坐标。本功能只连仿真环境。

### 新目标的教师试飞和入库

在已加载工作区的仿真容器项目根目录执行。三个示例只有原始要求与目标参数，均未给动作顺序。教师用场地参数和目标描述新的组合，编译器生成动作。每条命令打印的 RUN 编号可用于下方验收。

```bash
kit=support/optional/fieldkit
export LIBGL_ALWAYS_SOFTWARE=1
xvfb-run -a python3 "$kit/run.py" warehouse --recipe "$kit/examples/inspection.json"
xvfb-run -a python3 "$kit/run.py" circuit --recipe "$kit/examples/escort.json"
xvfb-run -a python3 "$kit/run.py" circuit --recipe "$kit/examples/hover_ride.json"
```

把三次正式试飞的编号分别赋给 T1、T2 和 T3。生成新文件时应传入全部希望保留的示范。工具重新执行独立验收，比对起始任务、决策日志、搜索推导和最终回执。预览、失败、学生运行和不一致的证据都不能入库。下例先导出候选库，在比对后可替换本目录的 `compositions.json`。

```bash
base=/artifacts/flight
python3 "$kit/promote.py" /artifacts/fieldkit/candidate.json "$base/$T1" "$base/$T2" "$base/$T3"
diff -u "$kit/compositions.json" /artifacts/fieldkit/candidate.json
```

### 学生验证

工作台切到 AGX 仿真，等 8B 就绪。CLI 的 `--preview` 只生成计划，不会创建仿真实例。Web 的「仅规划」使用当前已加载的仿真世界，不会向飞机发送动作。无 `--reuse` 时可生成新的动作组合。每次运行一个任务。

```bash
export QUAD_SIM_MODEL=8b
python3 "$kit/run.py" circuit --intent '起飞后悬停2秒，伴飞4秒，不接触平台，返回H降落等完圈。' --preview
xvfb-run -a python3 "$kit/run.py" warehouse --reuse --swap --intent '先在起飞点悬停三秒，依次查C1、B4、A6，在黑圆上空悬停两秒再降落。'
python3 "$kit/compare_composition.py" "/artifacts/fieldkit/goal-$(date +%s).jsonl" search reuse
```

最后一条可加 `--unfiltered` 复测早期提示。测试集前 6 条来自可复用的阶段组合，7 和 8 是新组合，最后 4 条是反例。对 7 和 8，复用模式按设计拒绝。请分开计算目标覆盖率、拒绝率和实际仿真成功率。每次保存 `goal.json`、`derivation.json`、工具回执及飞后验收。Web 执行沿用预览时，`preview_run` 指向对应推理记录。

## 各层职责

| 层 | 文件 | 输入和输出 |
|---|---|---|
| 场地、目标 | [任务目录](../../../tasks/simulation/) | 几何、时限、可用资源和成功条件。未写每步飞行命令 |
| 模型 | `policy.py`、`experience.json` | 默认 `named` 把四个名称、教师意图和用户要求交给模型，受限输出一个技能名或 NONE。没有目标货号、实测轨迹或答案表 |
| 约束 | `tools.json`、`policy.validate` | 19 个原子操作。检查技能所属资源和结果，展开示范，按顺序验证每步的前置条件、增删状态、一次性动作和最终落地。显式冲突可以触发拒绝 |
| 观测、调度 | `run.py`、`rack_tools.py`、`circuit.py` | 复用上下文，解码实拍渲染帧，地面站存表，读取平台当前广播，判断对准、接触、停留、复飞及投递 |
| 执行 | `vehicle.py`、`session.py` | 复用 C++ FlightSystem 和实验室 MAVLink 端点。速度、姿态控制和时限都留在本机。无模型生成的坐标、油门或电机指令 |
| 验收 | `audit.py`、`distill.py` | 飞行退出后读世界、传感器帧、状态序列和工具日志。独立检查通过才更新货位表，教师示范另需核对身份和实际执行顺序 |

**适用范围**　已测量的货架几何和赛道已知。逐码读取前视画面，0.5 秒指示由机体射线与码面相交计算，1 秒识码灯由遥测展示，验收考虑采样间隔。定向复查从图片读取抽签码。2026 使用运动学小车、带接触的甲板和释放后受重力的 25 g 刚体，车位来自仿真广播。投送的第一段速度较低，过 B 后提速。机体在甲板停稳、上锁并等待足够时间后，等待直道再申请解锁。飞控的起飞检查始终开启。

这些场次用仿真位姿反馈。工作台可以同时显示 MID-360 数据，定位没有改为 Point-LIO 闭环。AGX 在此只承担起飞前的语义决策。工具不支持无限组合，也没有普适的自然语言矛盾检测。没有相应传感器、动作、验证条件时，需要先扩展工具和测例。

## 复现教师到学生的流程

先通过工作台构建并启动含 Gazebo、PX4、`quad_flight` 与插件的仿真容器。以下命令在容器项目根目录、已加载工作区的 shell 中串行运行。教师模式显式给出工具序列，不访问模型。每次运行第一行输出编号。

```bash
kit=support/optional/fieldkit
export LIBGL_ALWAYS_SOFTWARE=1
xvfb-run -a python3 "$kit/run.py" inventory --teach plan_all launch scan land
xvfb-run -a python3 "$kit/run.py" lookup --teach read_ticket lookup plan_one launch scan land
xvfb-run -a python3 "$kit/run.py" delivery --teach start_platform launch hover intercept deliver return land await_lap
xvfb-run -a python3 "$kit/run.py" ride --teach start_platform launch intercept dock ride relaunch return land await_lap
```

将下面四个变量设为自己刚才记录的编号。重复的同名同序示范只保留一条。不同顺序的同名技能需要先人工审查。

```bash
base=/artifacts/flight
python3 "$kit/audit.py" "$base/$inventory" "$base/$lookup" "$base/$delivery" "$base/$ride"
python3 "$kit/distill.py" /artifacts/experience "$base/$inventory" "$base/$lookup" "$base/$delivery" "$base/$ride"
```

导出的 `experience.json` 存教师意图、输入与完成状态、操作顺序、来源编号。模型提示中不包含编号。核对后用其更新本目录同名文件。另有两个监督样例集，`training.jsonl` 训练工具编排，`router.jsonl` 训练技能选择。当前系统检索并展开经验，未微调模型权重。四条正样本不足以训练可靠的拒绝能力。

将工作台切到 AGX 仿真并启动 8B。基准结果文件要求不存在。模型评估与飞行独占同一任务锁，请等待前一项结束。

```bash
export QUAD_SIM_MODEL=8b
python3 "$kit/benchmark.py" "/artifacts/fieldkit/retest-$(date +%s).jsonl" named --probes
xvfb-run -a python3 "$kit/run.py" inventory --holdout --swap
xvfb-run -a python3 "$kit/run.py" lookup --holdout --swap --card other.png
xvfb-run -a python3 "$kit/run.py" delivery --holdout --speed .15
xvfb-run -a python3 "$kit/run.py" ride --holdout --speed .13
```

`--swap` 交换两架货架的码面并隔离地面站索引。`--holdout` 使用另一个句式。有新测试时用 `--intent '一句话'`，不要与教师或改述参数同时使用。复现自由编排加示范用 `--policy distilled`。比较策略还包括原始编排 baseline、补充先决条件 guided、精简工具 optimized、编号技能 skills 和强化边界说明 bounded。后两种用于实验，线上使用 named。负例的 passed 专指模型明确返回 NONE，blocked 还包括执行器拒绝。网络失败不计入正确拒绝。

每次记录在 `/artifacts/flight/<编号>/` 和 `/artifacts/agent/flight-<编号>.jsonl`。先对照 `request.json`、`decision-*.json` 和 `plan.json` 定位规划问题，再查看 `states.jsonl`、扫码图、`result.json` 和 `audit.json`。判断能力迁移时应把**已见原句、不同描述、不同场地参数、全新任务族**分开统计。

参考 [2024 D 题更新版](https://nuedc-sh.sjtu.edu.cn/storage/seiee/project/nuedc/article/2024/07/8ea7780beec1bafcff6a7481b0bddb96.pdf) 与 [2026 D 题](https://res.nuedc-training.com.cn/topic/2026/topic_136.html)。自动验收覆盖可记录条款，不能替代完整裁判评分。

## 飞行中决策

对已启动的仿真自动生效，无需在任务 JSON 中列出异常。起飞前组合计划与飞行中的模型调用分别计数。工作台场地图上方显示当前等待、最近事件、模型调用和本地复核次数。任务开始后仍然使用同一模型路由。

| 触发条件 | 本地处理 | 模型可选动作与恢复要求 |
| --- | --- | --- |
| 2024 读到单个新编号 | 检查指向、抽签编号和去重，持续指示后登记 | 正常不调用 |
| 同一帧有多个候选 | 按已登记记录、抽签和上次选择过滤 | 在当帧可用编号中选一个，必须用更新的唯一读数复核。也可重扫 |
| 目标丢失、重复读数或不匹配 | 先用新帧复核两次 | 连续三次异常时可选侧移 8 厘米，随后回到原货位复测 |
| 2026 非接触伴飞失去平台广播 | 不沿用旧位姿，悬停等候 0.48 秒 | 持续失联时可选重新截获。恢复后检查两条连续更新，重新对准，再从零计时 |

每轮均可选择中止。只开放上表动作，不接收坐标和速度。等待期间飞行线程继续采样并执行位置控制，单次等待预算为 6 秒，单目标最多 2 次决策，单架次最多 4 次，剩余任务时间不足 9 秒不发起决策。模型超时或无效输出会关闭本架次后续模型请求，转入有预算的本地重扫或重截获。教师模式只走本地恢复。恢复耗尽会结束任务并尝试自动降落，验收另查落地和解除武装。机身位姿失效不会交给模型处理。动态着车、搭乘和投递阶段不启用这套伴飞恢复。

### 重现故障

在工作台选择 AGX 仿真并启动 8B。以下命令在仿真容器内的仓库根目录运行，每次启动独立的虚拟场地。去掉 `--scenario` 即为正常对照。故障模式仅允许独立 CLI 运行，禁止用于工作台、预览和教师示范。

```bash
export QUAD_SIM_MODEL=8b
kit=support/optional/fieldkit
rack='依次抽查A2、A5、A1、C3，最后到黑圆降落。'
xvfb-run -a python3 "$kit/run.py" warehouse --intent "$rack" --scenario mixed
xvfb-run -a python3 "$kit/run.py" warehouse --intent "$rack" --scenario mixed --swap
xvfb-run -a python3 "$kit/run.py" warehouse --intent '依次抽查A2、A5，最后到黑圆降落。' --scenario misleading
xvfb-run -a python3 "$kit/run.py" circuit --intent '车动就升空，追上它保持伴飞6秒，不要落在车上，回H点上空悬停3秒后降落，等车跑完。' --scenario deck-loss
# 持续漏检的预期结果是未完成任务，退出码 1
xvfb-run -a python3 "$kit/run.py" warehouse --intent "$rack" --scenario blackout
```

`mixed` 在四个货位依次安排正常观测、增加干扰候选、回放已登记编号、抑制前三次读数。`misleading` 让假候选更靠近中心。`blackout` 持续清空检测结果。三者都在识别之后注入，保留相机原帧。`deck-loss` 在伴飞稳定一秒后向控制器屏蔽一秒广播，平台继续运动。

每架次目录为 `/artifacts/flight/<run>`。查 `runtime.jsonl` 获取帧序号、候选、复核、决策和提交记录，`runtime-N.json` 保存当轮提示、动作约束、响应、耗时和实际采用的动作。`states.jsonl` 保留完整遥测。用 `audit.py` 重新读取记录核对悬停、确认、位移和任务完成条件。推理耗时为墙钟时间，飞行阶段使用仿真时间。判断恢复成功应同时检查触发事件、重获证据及最终验收。

## 生成离线回放

从项目根目录运行。支持多个「显示名称=记录目录」参数，支持包含遥测的失败记录和正常架次对比。生成的单个文件包含扫码原图和降采样遥测，不依赖联网地图。

```bash
python3 support/optional/fieldkit/replay.py review.html "教师盘点=$base/$inventory" "教师搭乘=$base/$ride"
```

## 2026 高速搭乘与复飞

在仿真容器内加载 ROS 和当前工作区环境，使用固定教师动作测试速度上限。

```bash
xvfb-run -a python3 -Bu support/optional/fieldkit/run.py ride --speed 0.22 \
  --teach start_platform launch intercept dock ride relaunch return land await_lap
```

在同一采样周期读取机体位姿和平台广播，检查轨迹里两者的时间差。搭乘计时期间仍严格检查接触和停桨。完成搭乘后，若平台急停，飞机在地面、停桨且位置与高度合格时，允许等待最多 0.16 秒消除水平余速。相对速度达到 0.26 m/s 或出现脱离，立即退出。复飞前相对速度须重新低于 0.065 m/s，平台角速度绝对值低于 0.015 rad/s，连续稳定至少 0.65 秒。超过 0.12 秒的采样间隙会重置稳定计时。PX4 的解锁检查保持不变。

复核时分别标出首次完圈、再次解锁和返航时间。等待完圈的回执可能晚于平台实际停车。若平台在复飞前已停下，应单列为停车后复飞，另外验证行驶中复飞。教师指定动作，仅检验执行器和当前仿真条件。

### 记录复飞前的接触和加速度

仅限独立 `ride` 仿真。按 `tools/gazebo_web.sh` 的编译命令更新 `circuit.so`，再在上面的搭乘命令中加入 `--trace-deck stock`。对照运行用 `--trace-deck pad`，各跑一次。8B 对照沿用相同速度和模型路由，用 `--holdout` 替换 `--teach` 及其动作列表。默认场地不启用诊断。

- `stock` 保持原台面。`pad` 仅对 0.60 m × 0.60 m × 0.026 m 的台面碰撞体设置 ODE 接触刚度 100000 N/m 和阻尼 400 N·s/m。这是仿真参数对照，尚无实物材料标定。两组都保留原有质量、摩擦、运动轨迹、传感器和 PX4 解锁检查。
- 每个物理步记录 Iris 与平台之间的接触点、最大穿透深度、垂直合力、机体高度与速度。诊断在临时 SITL 目录中使用连续 ULog 和专用话题表，覆盖处于停桨状态的时段，单独采集三路 `sensor_accel`。这些数据只供事后分析。旧版日志的加速度计约每秒记录一次，不能据此判断是否持续越界。
- 在有 NumPy 和 pyulog 的环境中用 `python3 deck_trace.py 架次目录1 架次目录2 > 对照.json`。需要保留各架次的 `*.ulg`、`deck-contact.csv`、`px4.log`、`request.json`、`result.json`、`audit.json`。输出按首次停车对齐，分别看停车前、制动、停车后和首次解锁或停桨指令回执前的样本。检查 `complete`、`disarmed`、实际解锁转换和告警，不能用一个窗口的越界数代替预检结果。未观测到停车的中止架次须另查原始日志。

## 2024 随机码面与二次飞行

独立仿真可用 `--draw-seed` 重排货架上的全部 24 张印刷码。种子是 0 至 4294967295 的整数，不能和 `--swap` 同用。场地生成器在单次仿真目录内按原版尺寸和位置排版，保留原来的货架标签。仿真器启动后才生成码面，任务和模型提示中都没有种子或分布表。试验使用独立的地面站索引，盘点通过后才写入。

下面命令在容器的仓库根目录用 Bash 运行，复现本轮教师路径。每次实验换一个索引名。抽签卡来自已准备的文件。命令完成后从两份日志提取架次号并独立核验。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
set -eo pipefail
kit=support/optional/fieldkit
seed=719773820
name="rack$(date +%s%N)"
dir="/artifacts/fieldkit/$name"
mkdir -p "$dir"
xvfb-run -a python3 -Bu "$kit/run.py" inventory --index "$name" --draw-seed "$seed" --teach plan_all launch scan land | tee "$dir/inventory.log"
xvfb-run -a python3 -Bu "$kit/run.py" lookup --index "$name" --draw-seed "$seed" --card other.png --teach read_ticket lookup plan_one launch scan land | tee "$dir/lookup.log"
a=$(awk '/^RUN /{print $2;exit}' "$dir/inventory.log")
b=$(awk '/^RUN /{print $2;exit}' "$dir/lookup.log")
python3 "$kit/audit_pair.py" "/artifacts/flight/$a" "/artifacts/flight/$b" "/artifacts/fieldkit/${name}_draw_${seed}.json"
```

学生复测时启动仿真用 8B 模型，设置 `QUAD_SIM_MODEL=8b`，把两处 `--teach` 及其后面的工具名替换为 `--holdout`。教师与学生用不同索引。失败架次仍需归档。仅有两条正确的教师工具序列不能证明学生能力。

取证时保留两个架次目录中的 `draw/`、`scene.world`、原始扫码图、动作与状态日志，并单独保留通过验收的地面站索引。评测器用实际贴图的 24 个图块还原分布，校验材质摘要、每个码的唯一性、相机结果和整份索引。联合核验再比较两次场地和抽签复扫结果。可加 `--reference` 及旧场地架次目录查看变化。脚本不需要重新生成种子布局。
