# 从中文指令到视觉任务：Quad C++ 实现指南

这版在 ROS 2 Humble 的 C++ 任务链上加入了视觉决策。可以先读一个例子，再按源码路径回到各个模块。以下命令都从 Quadcopter 仓库根目录运行。

## 1. 用一个例子理解整条链路

> 在画面里最右侧的黄色圆形上方降落。

假设画面里有两个黄色圆形、一个更靠右的黄色矩形和一个红色圆形。程序先按颜色和形状筛掉矩形和红色圆形，再比较剩余两个掩膜的质心横坐标。第一次选中右边那个圆后，后续每一帧都会根据上次的位置和面积关联目标。飞机移动后，画面里新出现的最右目标可能是另一个物体。

| 阶段 | 本例中的输出 | 代码入口 |
| --- | --- | --- |
| 中文指令提取 | `land_on`、`yellow`、`circle`、`rightmost` | `support/yolip/yolip/scripts/visual_plan.py` |
| 任务加载 | 带类型的 `VisualStep` | `core/src/task_sequence_parser.cpp` |
| 单帧感知 | 图像时间、坐标系、尺寸及每个实例的像素掩膜 | `support/yolip/yolip/scripts/scene_node.py` |
| 目标选择 | 掩膜质心、外接框、面积、主点是否在掩膜内 | `core/src/visual_task.cpp` |
| 闭环对准 | 每次一条短时 `TrackVelocity`，完成后重新取图 | `mission_runner/src/ros_action_step_executor.cpp` |
| 结束动作 | 连续稳定并检查掩膜后派发一次 `Land` | 同上，`execute_visual()` |

这就是本项目当前的“伪 VLA”。语言模块把意图写成可检查的 JSON。视觉模块提供可复算的实例掩膜。C++ 决定分支、计算误差和航点。设备端实现飞行动作，负责坐标系转换、速度限制、避障及降落期间的控制。当前没有训练端到端的视觉动作模型。

## 2. 先离线生成和检查任务

需要 ROS 2 Humble、C++17、JsonCpp、OpenCV、NumPy、cv_bridge 和 colcon。Humble 二进制 cv_bridge 使用 NumPy 1.x。基础颜色分割可以使用 Ubuntu 的 python3-opencv 和 python3-numpy。若用户目录里的 NumPy 2.x 干扰 cv_bridge，可在基础测试终端先设置 `export PYTHONNOUSERSITE=1`。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to mission_runner yolip
source install/setup.bash

ros2 run yolip visual_plan '在画面里最右侧的黄色圆形上方降落' > /tmp/quad_plan.json
ros2 run mission_runner mission_runner --validate /tmp/quad_plan.json
```

第一条工具命令只写标准输出。第二条只检查 JSON、平台、字段、分支和参数，运行时的标定、相机、定位和 Action 服务可用性由执行时预检及实际观测检查。生成后可直接阅读 JSON，确认目标与动作，再把文件放入 `tasks/`。

```json
{
  "version": 1,
  "task_id": "visual_instruction",
  "platform": "aircraft",
  "steps": [
    {
      "action": "vision",
      "operation": "land_on",
      "target": {"color": "yellow", "shape": "circle", "select": "rightmost"},
      "timeout_sec": 20
    }
  ]
}
```

每条中文指令提取一个高层操作。规则入口支持下列写法。复杂任务可以在 `steps` 数组中组合普通飞行动作与多个视觉步骤。示例只包含视觉部分，执行对准或绕行时需要平台已经处于合适的飞行状态。

| 中文输入 | 仓库任务 | 行为 |
| --- | --- | --- |
| 统计画面里黄色圆形的数量和分布 | `tasks/vision_inspect.json` | 打印单帧数量、中心、面积、包围框和左中右分布 |
| 看到黄色圆形就悬停 | `tasks/vision_branch.json` | 命中后下发 1 秒零速度请求，未命中则继续 |
| 找到黄色圆形并悬停 | [tasks/vision_find_hold.json](../../tasks/vision_find_hold.json) | 选择、对准、确认悬停，可选[歧义决策和丢失重规划](MISSION_AGENT.md) |
| 对准最右侧的黄色圆形 | `tasks/vision_align.json` | 反复取新帧做水平 PID 对准，稳定后结束 |
| 从黄色物体的右边绕行 | `tasks/vision_bypass.json` | 从地面标记右侧经过，再回到原前进轴线 |
| 在画面里最右侧的黄色圆形上方降落 | `tasks/vision_land.json` | 对准确认后请求降落 |

绕行距离由操作者指定。语义标签用中文引号标出，例如 `统计「停车标志」的数量和分布`，需要配置能识别该对象的模型。

```bash
ros2 run yolip visual_plan '从黄色物体的右边绕行' --clearance 0.4
ros2 run yolip visual_plan '看到「停车标志」就悬停'
```

## 3. 分割掩膜怎样传给 C++

相机继续发布 `sensor_msgs/Image`。运行 `scene_analyzer` 后，相机回调只替换最新帧。每次 `analyze_scene` Action 请求等待一张源时间晚于 `after_stamp` 的图像，保存该帧引用后进行推理。2 秒没有新帧返回 `NO_FRAME`。同一节点一次只接受一个推理请求。原有 `detect_region` 可以独立运行。

```bash
ros2 run yolip scene_analyzer --ros-args -p image_topic:=/camera/camera/color/image_raw
```

另一个加载了相同工作区的终端可以先运行只读统计。

```bash
ros2 run mission_runner mission_runner tasks/vision_inspect.json
```

`support/messages/action/AnalyzeScene.action` 的请求含 `label/color/shape/after_stamp`，返回 `image_stamp/frame_id/width/height/segments`。每个 `support/messages/msg/Segment.msg` 实例携带类别、颜色、形状、匹配分和掩膜游程 `runs`。接入自己的分割网络时，可直接实现这个 Action，或在 Python 中替换候选掩膜生成器。

掩膜按行编码，每对数表示连续前景的起始像素下标和长度。例如宽度为 10 的图像中，`[11,3,21,3]` 表示第 1、2 行各自从第 1 列到第 3 列，共 6 个像素，质心为 `(2,1.5)`，坐标从 0 开始。每段只覆盖同一行，按下标递增且互不重叠。游程能保留空洞和不规则边缘。C++ 的 `measure_mask()` 直接累加面积和坐标和，同时检查主点覆盖。格式错误会使任务失败。

`SceneContext` 记录一帧的测量结果，`VisualServo` 只在当前步骤内保留上帧目标、积分和时间。外层仍由 `MissionContext` 管理任务游标。控制更新频率取决于相机、推理耗时与上一条 Action 完成时间，不能从相机标称帧率直接推算。

### 分割与语义模型的分工

| 配置 | 候选掩膜的来源 | 适合的情况 |
| --- | --- | --- |
| 默认 | HSV 色域和连通域，轮廓几何判形 | 黄、红、绿、蓝标记，圆形和矩形 |
| `segmentation_weights` | Ultralytics 实例分割权重，使用原图分辨率掩膜 | 物体外形复杂或需要区分相邻实例 |
| `semantic_head:=clip` | 在已有掩膜上做中文 CLIP 匹配 | 用指定的语义标签筛实例 |
| `semantic_head:=qwen` | 给已有实例编号，向视觉服务发送带编号的图像，取回 ID 和分数 | 需要整帧上下文的类别判断 |

默认分割只覆盖四种预设色域，连在一起的同色物体可能被合并。只指定形状时也只会分析这些颜色。开启 YOLO 分割时，候选取决于权重覆盖的类别。仅配置 CLIP 或 Qwen 时仍需候选掩膜。语义头仅在目标包含 `label` 时运行，纯颜色和形状匹配走几何路径。

颜色分割的基础分为 1，表示通过确定性规则。YOLO 使用检测分，CLIP 使用目标词与“背景”“其他物体”的相对分数，Qwen 使用服务返回的分数。组合时取候选分和语义分的较小值。不同模型的分数没有统一的概率标定。

### 中文 CLIP

在和 ROS 节点相同的 Python 环境准备 torch、torchvision、Pillow、cn-clip、PyYAML、NumPy 1.x 和 OpenCV。新节点默认用 RN50，原有区域检测节点仍用 ViT-L-14。在缓存目录放置官方 RN50 文件 `clip_cn_rn50.pt`。若使用 cn-clip 自动下载，需准备 huggingface_hub 和相应网络访问。

```bash
ros2 run yolip scene_analyzer --ros-args \
  -p image_topic:=/camera/camera/color/image_raw \
  -p semantic_head:=clip -p clip_backbone:=RN50 \
  -p clip_cache_directory:="$HOME/.cache/yolip"
```

如需用 YOLO 产生通用实例掩膜，安装 ultralytics 并在同一命令追加 `-p segmentation_weights:=/absolute/path/to/your-seg.pt`。仅含检测框的权重无法提供这里需要的像素掩膜。

### Qwen3-VL 和 INT8

模型服务负责加载权重、量化和推理。这里使用兼容 Chat Completions 的 HTTP 接口。用服务实际暴露的模型名替换示例名。URL 指向完整的请求路径。文本提取只发送指令，视觉匹配会发送带候选编号的相机图像。本例指向本机服务。

```bash
vlm_url=http://127.0.0.1:8000/v1/chat/completions
model_name=your-served-qwen3-vl-int8
ros2 run yolip visual_plan '在最右侧的黄色圆形上方降落' \
  --vlm-url "$vlm_url" --model "$model_name" > /tmp/quad_qwen.json
ros2 run mission_runner mission_runner --validate /tmp/quad_qwen.json

ros2 run yolip scene_analyzer --ros-args \
  -p semantic_head:=qwen -p vlm_url:="$vlm_url" -p vlm_model:="$model_name"
```

语言接口只接受一个意图对象，例如 `{"operation":"land_on","select":"rightmost","color":"yellow","shape":"circle"}`。额外的速度、航点或未知字段会被拒绝。视觉接口只接受形如 `{"matches":[{"id":1,"score":0.93}]}` 的结果，ID 必须来自这一帧，重复、越界或格式错误会中止推理。最终选中的是该 ID 对应的原始掩膜。数量和位置由 C++ 统计。慢速模型适合单帧检查和事前指令提取，连续闭环必须满足图像时效约束。

## 4. 分支和目标选择

`target` 必须至少提供 `label`、`color`、`shape` 中的一项。多项同时提供时必须全部符合。可用颜色为 `yellow/red/green/blue`，形状为 `circle/rectangle`。`min_area_px` 默认 100，`min_confidence` 默认 0.8。统计和分支使用通过筛选的全部候选。对准、降落和绕行使用下面的选择器。

| `select` | 规则 |
| --- | --- |
| `unique` | 默认，要求恰好一个目标 |
| `rightmost`、`leftmost` | 按掩膜质心的横坐标选取 |
| `largest` | 按前景像素数选取 |
| `nearest_center` | 选质心距离画面几何中心最近的目标 |

选择器第一名并列会报错。后续对准按相邻图像的位置、面积关联，最多允许归一化距离 `max_jump`，面积比须在 0.5 至 2 之间。目标消失或门限内同时出现多个候选会结束步骤。这种短时关联不能保证遮挡、交叉后的物体身份。

`if_seen` 检查一次有效观测。下面的步骤可以嵌入 v1 飞机任务的 `steps`。

```json
{
  "action": "vision",
  "operation": "if_seen",
  "target": {"color": "yellow", "shape": "circle", "min_area_px": 300},
  "then": [
    {"action": "track_velocity", "vx": 0, "vy": 0, "vz": 0, "yaw_rate": 0, "duration_sec": 1}
  ],
  "else": [
    {"action": "track_velocity", "vx": 0, "vy": 0, "vz": 0, "yaw_rate": 0, "duration_sec": 2}
  ]
}
```

`then` 必填。`else` 省略时有效空结果会直接继续主任务。两边只能包含已有的四种飞行动作，均会在第一步派发前校验和预检。无图、图像过期、推理失败、非法掩膜和 Action 异常会停止任务。旧版 `mission_id` 格式仍只支持原来的四种动作。

## 5. 对准、绕行和降落的计算

### PID 对准

假设使用校正过畸变的正下视相机，画面上方对应机头，右方对应机体右侧。机体速度采用 FLU，x 向前、y 向左、z 向上。设掩膜质心为 `(u,v)`，相机主点为 `(cx,cy)`，焦距以像素表示。

```text
前向误差 = (cy - v) / fy
左向误差 = (cx - u) / fx
每轴输出 = kp × 误差 + ki × 积分 + kd × 误差变化率
```

例如质心位于 `(200,120)`，主点为 `(160,120)`，焦距为 200。首次前向误差为 0，左向误差为 −0.2，默认比例增益 0.45，首次请求约为 `vy = -0.09 m/s`。两轴合速度受限，积分带饱和抑制。每次用源图像时间计算 dt，发送短时速度请求，完成后再等一帧。这里要求飞控在每个速度请求结束后停止该段运动并保持位置。

进入误差容差后发送零速度并继续确认。默认连续 3 张独立图像满足条件才算对准。`land_on` 还要求主点落在掩膜内、目标边界未截断。随后调用一次原有的 `Land`。下降中的引导、着陆面可用性和失效处置由设备侧负责。单帧掩膜无法证明地面平整或足够承载飞机。

### 从地标右边绕行

`bypass` 用于平整地面上的静态标记。要求近似水平的机身、下视相机近似位于机体参考点，图像和 `navigation_pose` 共用时间基准。取缓存中与图像时间相差最小且不超过 150 ms 的有效定位。地面标高和设备航点坐标必须在同一局部坐标系。

以 `h = pose.z - ground_z` 估计离地高度。每个边界点按 `前向距离 = (cy - v) × h / fy` 和 `左向距离 = (cx - u) × h / fx` 投影到地面。右侧绕行使用掩膜右边缘再向右留出 `clearance_m`。将横移、越过远边缘、回到原前进轴线三个点按当前航向旋转到局部世界坐标，沿用当前位置高度和航向，依次发送 `GoToTarget`。标记已被裁切、位于机体下方或前方余量不足时拒绝规划。若已经在所选一侧且满足间距，横移量可为零。

这个方法只知道标记在地面的投影。立体障碍物、坡面、倾斜相机和动态物体需要深度、外参及独立的路径碰撞检查。这里生成的三个点没有接入三维避障规划。

### 参数与时间约束

对准、寻找并悬停、降落和绕行要求显式配置相机参数。以下是模拟测试使用的数值，实际设备应填入对应分辨率的标定结果。将 YAML 保存为参数文件并通过 `--ros-args --params-file` 加载。

```yaml
mission_runner:
  ros__parameters:
    vision:
      frame: down
      width: 320
      height: 240
      fx: 200.0
      fy: 200.0
      cx: 160.0
      cy: 120.0
      pose_frame: startup_navigation
      ground_z: 0.0
      kp: 0.45
      ki: 0.02
      kd: 0.04
      max_speed: 0.25
      tolerance: 0.025
      pulse_sec: 0.1
      stable_frames: 3
      max_jump: 0.18
      max_age_sec: 0.5
```

`frame` 必须匹配图像头。绕行还需 `ground_z`，`pose_frame` 默认使用 `startup_navigation`。平移速度单位为 m/s，时间单位为秒。相机帧须使用与执行器一致的 ROS 时钟。图像重复、来自未来或过期都会导致步骤失败。运动相关观测默认允许 0.5 秒帧龄。相邻跟踪帧间隔上限为 `max_age_sec + pulse_sec`。

视觉步骤的 `timeout_sec` 默认为 10 秒，最大 300 秒。它约束感知和对准循环。单帧 `inspect` 使用该时间作为帧龄上限。绕行的每个航点也将此值作为各自的超时参数。分支内动作按照各自参数执行，降落使用独立的 `land_timeout_sec`，默认 30 秒。飞行动作依赖服务端兑现完成和超时约定。

## 6. 验证方法与范围

从构建后的工作区运行以下测试。集成脚本在独立 ROS 命名空间中创建测试相机、定位和模拟飞控，调用实际的 Python 场景节点和 C++ 执行器。脚本需要两个进程能够互相发现。

```bash
ctest --test-dir build/core --output-on-failure
python3 -m unittest discover -s support/yolip/test -v
python3 mission_runner/test/visual_integration.py
```

- C++ 测试覆盖任务格式、非法分支、游程边界、同帧重复、目标丢失、稳定确认、掩膜覆盖和左右绕行。
- Python 测试覆盖像素级掩膜还原、中文意图和模型返回 ID 的校验。
- 跨进程测试使用 320 × 240 合成图像。8 个场景覆盖统计、命中、空结果、对准、稳定后降落、中途丢失、右绕和断帧。本次 WSL 默认 Fast DDS 未发现服务，使用回环接口上的 Cyclone DDS 验证通过。
- 中文 CLIP RN50 在 CPU 上实际运行。两枚合成黄圆对“黄色圆形”的得分约为 0.998。仅用“蓝色正方形”作文本查询时，一个黄圆也得到约 0.66。默认 0.8 阈值在这组测试中保留两个正确匹配、排除错误匹配。真实场地仍需用现场样本校准。颜色和形状已知时应直接填写相应字段。
- Qwen 的文本请求、带图请求和候选 ID 映射使用本地模拟 HTTP 服务验证。真实 Qwen3-VL INT8、用户自有 YOLO 分割权重和实机飞行尚未验证。

建议按 `visual_plan.py → task_sequence_parser.cpp → scene.py → visual_task.cpp → ros_action_step_executor.cpp` 阅读。更换模型时关注掩膜和标签约定，修改控制逻辑时可先运行独立的 C++ 测试。
