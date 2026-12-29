# JXG Web 控制台

这里是从 2026-12-02 设备源码导出移植的 Web 控制台，包含桌面和移动页面、设备侧 C++ HTTP/WebSocket 服务，以及任务、遥测、相机和设备管理的桥接代码。模块位于工作区的可选目录，普通 ROS 2 构建会跳过。

| 使用方式 | 入口 |
| --- | --- |
| 单独录制和回放模拟架次 | [飞行日志与三维复现](simulation/workbench/flightlog/README.md) · 本机端口 `18774` |
| 选择 Gazebo、AirSim、模型与任务 | [飞行工作台](simulation/workbench/README.md) · 已部署环境的端口 `18771` |
| 浏览桌面和移动页面 | [静态预览](#本地查看静态页面) · 端口 `8080` |

## 本地查看静态页面

从仓库根目录准备浏览器依赖并启动静态服务：

```bash
python3 support/optional/jxg_web_server/tools/prepare_vendor.py
python3 -m http.server 8080 --bind 127.0.0.1 --directory support/optional/jxg_web_server/web
```

桌面页为 `http://127.0.0.1:8080/`，移动页为 `http://127.0.0.1:8080/mobile.html`。依赖脚本下载固定版本的 Three.js、xterm、ml-matrix 和 CodeMirror，校验归档的 SHA-512，并生成本地 `web/vendor/`，浏览器可离线加载这些文件。静态预览提供页面及资源访问，设备状态、任务下发和遥测依赖后端。

## Gazebo 仿真页签

![仓库仿真控制台与环境光照设置](../../doc/images/gazebo/console.png)

在安装 Gazebo Classic 11 的 WSL 发行版中，从仓库根目录启动。

```bash
cd ~/ros2/Quadcopter
./support/optional/jxg_web_server/tools/gazebo_web.sh
```

在 Windows 浏览器打开 [Gazebo 仿真](http://127.0.0.1:18771/?gazebo)。首次启动会准备缺失的前端依赖，在仓库的 `build/gazebo-web` 下编译桥接程序。需要 Python 3.10+、g++、pkg-config、Gazebo Classic 11 及开发头文件、libjsoncpp-dev 和 libjpeg-dev。传感器渲染需要 WSLg 的 DISPLAY。WSL 下默认给 Gazebo 设置 `LIBGL_ALWAYS_SOFTWARE=1`，浏览器独立使用 WebGL。网页服务仅监听回环地址。设备端和普通静态 HTTP 预览不会启动 Gazebo，可通过页签中的链接打开本机服务。

1. 选择 `iris_lab.world`，点击“加载世界”。该示例需要本机有 PX4 的 `iris`、Gazebo 的 `sun` 和 `ground_plane`。选择 `overview/mount/camera/image` 查看概览相机。需要机载画面时可添加本地的 `iris_fpv_cam` 并切换话题。
2. 用鼠标旋转、平移、缩放，单击场景对象选中。可切换俯视、聚焦、跟随和全屏。分别开关外观与碰撞体，检查障碍物。左下角帧率来自浏览器，相机帧率按新渲染的光照图像或新收到的 JPEG 统计，仿真时间旁的倍速为仿真时间与实际时间的增量比。
3. 从模型库选择 `block/model.sdf`，在地面选点后添加方块。选点使用 Z=0 平面，只写入 X、Y。位置用米，横滚、俯仰、偏航用度。可读回选中模型的位姿、移动、移除。建议暂停后编辑，单步检查，再继续运行。修改仅存在于当前会话，重新加载世界会丢弃修改。
4. “连接外部 Gazebo”读取启动脚本继承的 `GAZEBO_MASTER_URI`。填写实际世界名，通常为 `default`。外部会话只读，断开不会结束外部进程。页签切走会停止浏览器绘制和相机订阅，物理仿真仍会运行。“关闭仿真”结束托管会话，终端 Ctrl+C 退出整个服务。

### 电赛场地

在世界地图中搜索 nuedc，可选择 2024 年立体货架、2025 年动物巡查和 2026 年陆空协同。三架飞机均静置在各自起点。参见[场地尺寸、附件与 UE 关卡](simulation/nuedc/README.md)。

### 拱顶仓库

| 仓库外观 | 俯视剖面 |
| --- | --- |
| ![仓库外立面和卷帘门](../../doc/images/gazebo/exterior.png) | ![货架和灯具布局](../../doc/images/gazebo/layout.png) |

在“世界地图”中搜索 `warehouse`，选择 **warehouse.world · 拱顶仓库 / 4 × 20 m**。项目内文件位于 `simulation/worlds/warehouse.world`，PX4 的同名文件单独列出。货架依赖本机 `model://shelves_high2` 中的外观和碰撞网格。直接用 Gazebo Classic 加载时也要把该模型的父目录加入 `GAZEBO_MODEL_PATH`。

- 仓库长 32 m，宽 24 m，直墙高 10 m，圆弧屋脊约 14 m。四排货架沿 X 轴布置在 Y = −8.1、−2.7、2.7、8.1 m，各从 X = −10 m 延伸到 10 m。每排由四段 5 m 单元组成，高约 6.04 m。部分货位有货箱，层架和货箱都有碰撞体。
- 两侧各 6 扇高窗。玻璃透光并参与碰撞。正 X 端是 6 × 6 m 的关闭式卷帘门，含门轨、卷筒、门帘及防撞柱，没有开合驱动。七盏吊灯分布在三条纵向通道上方。
- 默认从中央过道观察。点击“外观”查看建筑，点击“俯视剖面”临时隐藏屋顶，点击“室内”返回过道。剖面仅影响观察视图，传感器和物理引擎仍保留屋顶。
- 初次载入使用“仓库侧窗与吊灯”预设。吊灯滑块范围为 0–200%，设为 0 可单独查看侧窗入射光。太阳方位角、高度角与雾浓度等仍可独立调节。仓库会单独记住上次光照设置。静止的仓库视图与 Three.js 相机可复用上一次画面，显示“静态画面”时物理仿真仍按原状态运行。选择 `Three.js · warehouse_overview::frame::aisle` 获取 960 × 540 的光照测试画面。Gazebo 原生相机使用世界文件中的静态灯光。
- 若需修改结构，编辑 `simulation/warehouse.py`，在 Web 模块目录运行 `python3 simulation/warehouse.py` 重新生成项目内世界文件，再点击“加载世界”。生成器会覆盖该文件的手工修改。

### 光照与视觉测试

![过道相机实测图，窗框投影落在货架与地面上](../../doc/images/gazebo/aisle.png)

加载 `iris_lab.world` 后，在“观察相机”中选择 **Three.js · overview::mount::camera**。在“环境光照”里切换晴天侧光、正午强光、落日逆光、阴天漫射、浓雾低对比、蓝调弱光、室内局部照明。观察门架、圆柱和地面投影的变化。选择 **Three.js · 选中模型机头** 可以在没有原生相机的模型上测试前视视角。

| 画面 | 来源和用途 |
|---|---|
| 自由观察视角 | Three.js 主视图，显示所选光照和可选辅助图层 |
| Three.js 场景相机 | 按当前场景中相机相对机体的位姿、水平视场角、裁剪面和图像比例建立透视视角，输出按比例限制在 1920 × 1080 以内 |
| Three.js 机头 | 跟随选中的顶层模型，640 × 360。机体坐标为 X 向前、Y 向左、Z 向上，正俯角朝下，正偏航角朝左 |
| Gazebo 原生话题 | 直接查看 OGRE 传感器图像，Three.js 灯光不会改变这些像素，也不会改写 Gazebo 原生话题 |

完整桌面工作台支持将 2024、2025、2026 年电赛场地的光照应用到任务机载帧。在 **视图 → 环境光照 → 任务相机** 单独启用，默认保留原生图源。操作步骤、输入范围与时延限制见[场馆光照与任务相机](simulation/workbench/README.md#场馆光照与任务相机)。

太阳方位角从世界 +X 向 +Y 旋转，高度角从地平线起算。调节直射光和天空光的相对强度、地面反射、云量、雾浓度、环境遮蔽、阴影精度与柔度。局部补光灯使用世界坐标，色温与主光源共用。镜头使用固定曝光，+1 EV 表示色调映射前的线性亮度翻倍。可调眩光和暗角。光照测试采用实时阴影、程序化天空、屏幕空间环境遮蔽和 ACES 色调映射。支持浮点材质缓冲时启用 HDR。以上效果用于相对变化测试，未做真实照度或相机响应标定，未模拟镜头畸变、自动曝光和传感器噪声。

**重复对比的方法**

1. 在“太阳、天空与镜头”中修改参数，填入名字并保存。内置预设只读。“还原”恢复当前命名预设。浏览器记住当前调节、相机安装参数、勾选项和自定义预设。可通过 JSON 导入导出。导入会替换本机光照配置，不加载地图或改变仿真状态。
2. 在“多场景测试与配置文件”勾选已保存的预设，按 1 至 600 秒间隔轮播。切走页签会停止轮播。要在运动中逐帧比较，使用“同帧批量采集”。
3. “保存 PNG”采集当前光照，包括未保存的修改。“同帧批量采集”按勾选的已保存预设，在同一份浏览器场景位姿上依次渲染，自动隐藏网格、选框、碰撞体。每次最多 12 组，输出 `.tar` 内含 PNG 和 `manifest.json`。文件记录光照参数、世界、相机投影参数和列主序的 Three.js 相机到世界矩阵。时间是最近一次 Gazebo 状态报告值，不代表传感器精确时间戳。
4. 核显负载较高时，可降低主视图画质、阴影分辨率或光照相机的帧率。0.75× 档会关闭主视图多重采样。场景渲染和批量采集在浏览器内完成，不改模型文件、物理碰撞或 Gazebo 原生渲染设置。

### 地图、模型和传感器

默认扫描本模块的 `simulation/worlds` 和 `simulation/models`、`$PX4_DIR/Tools/sitl_gazebo`（默认 `~/PX4-Autopilot`）、本机 AIC 工程、`~/.gazebo`、Gazebo 11 系统目录及 `GAZEBO_MODEL_PATH`。地图目录放 `.world` 或世界 `.sdf`，模型目录按 `模型名/model.config` 和 SDF 组织，也可放独立模型 SDF。添加文件后点“刷新文件”。额外的目录选项可重复使用。

```bash
./support/optional/jxg_web_server/tools/gazebo_web.sh \
  --world-dir "$HOME/my_sim/worlds" --model-dir "$HOME/my_sim/models" --port 18771
```

- 本地会话通过 `gz sdf -p` 展开引用，移除插件后交给独立的 `gzserver`，不修改源文件。请只加载可信的本地资源。仿真不启动 PX4、ROS 控制插件或实机网关。不会自动下载缺失的模型，加载后检查“场景警告”。
- 三维视图取自 Gazebo 的 `scene_info`、`pose/info` 和 `world_stats`。支持基础几何、挤出多边形、网格三角面、地形和嵌套模型。网格与地形使用 Gazebo 自身读取器。浏览器使用独立的 Three.js 光照和原有简化材质，未复现 OGRE 的纹理和全部特殊图元。局部外观与碰撞体可以不同，实际碰撞由 Gazebo 计算。
- 原生相机来自 Gazebo Transport 的 `ImageStamped` 或 `ImagesStamped`（取第一张），支持 8 位灰度和 RGB/BGR/RGBA/BGRA，暂不解码浮点深度图。一个本地服务共享一个世界和一路相机。帧率上限与 JPEG 质量控制传输负载，实际速度也取决于原传感器频率和渲染负载。暂停会保留最后一帧。持续无新帧时可切换话题或重新加载世界。

## 构建设备服务端

在 Linux 上准备 ROS 2 环境和生成好的 `ros2_tools` 接口包。设备目标还使用开发版 **libsystemd、libjpeg、libzstd、ALSA、GStreamer 含 WebRTC**，以及 **libvosk**。Rockchip MPP 会在库与头文件均可用时启用。需要构建完整设备目标时执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
cmake -S support/optional/jxg_web_server -B build/jxg-web-server -DVOSK_DIR=/path/to/vosk
cmake --build build/jxg-web-server -j2
```

上面的 `install/setup.bash` 应来自可找到 `ros2_tools` 的 ROS 工作区。可执行文件位于 `build/jxg-web-server/bin/web_server`。若只需要构建 HTTP/WebSocket 库，配置时传入 `-DJXG_BUILD_DEVICE_SERVER=OFF`。

设备导出未包含专用机器人三维网格、策略与语音模型、部署配置和部分辅助进程。对应页面和接口依赖目标设备补齐这些资源。后端任务入口保留旧设备的 ROS Topic 协议，与 `TaskSequence` 和 `mission_runner` 的接线留给后续网关适配。
