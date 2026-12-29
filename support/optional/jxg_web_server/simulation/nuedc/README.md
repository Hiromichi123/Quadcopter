# 电赛仿真场地 · 2024–2026

三个场景共用一份几何描述。直接打开原始世界时，带护圈的飞机用于标示起点。Gazebo 工作台在加载时用 PX4 Iris 替换它，2026 另接入移动平台和投送物插件。加载场地不会启动任务。场地原点在题图左下角，向右为 X，向上为 Y，Z 为距地高度，单位米。UE 坐标为 (100X, −100Y, 100Z)，单位厘米。

| 关卡 | 尺寸 | 飞机起点 | 布局 |
|---|---|---|---|
| Field_2024 | 5 × 4 | (0.75, 0.75) | 黑方块边长 0.5，黑圆心 (4.25, 3.25)。双面货架在 X=1.5、3.5，立柱高 1.9，码中心高 1.4、1.0 |
| Field_2025 | 5 × 4 | (4.5, 0.5) | 9 × 7 个 0.5 米格，25 厘米留边。红圈在 A9B1，禁飞区 A3B3 至 A5B3。五类动物各两个 |
| Field_2026 | 4 × 5 | (1.125, 1.125) | H 点双环，A 点 (1.5, 2)，小车平台中心 (1.5, 1.7)，前沿对齐 A 线。平台边长 0.6，双环直径 0.3 和 0.5 |

## 场馆与五面防护网

- 保留题图尺寸与起降位置。四周每侧在地垫外 40 mm 处，顶面高 2.61 m。五面采用约 80 mm 网眼的双面透明贴图和独立的刚性碰撞薄板。底面仍是原有地面。网眼、网高和立柱是仿真建模参数，未模拟网绳变形。
- 场馆包含顶板、梁、立柱、器材柜、墙板和工作台。2026 场馆随纵向地垫交换长短轴，赛道坐标不变。Web 观察视角自动剖开近处墙柱。「防护网」可切换五面、四周或隐藏，碰撞和原生相机不受影响。
- 2024 货架四面有独立面标，每面两行三列。前视识别的图像仍使用旧的 `down` 传输通道。2026 平台保留 0.6 m 方形落区，车头白灯、车尾红灯和侧边标记随车运动。MID-360 可观测货架板、车体和平台，防护网按透射处理。
- UE5 的 NUEDC 和 QuadAir 使用同一组网面、场馆与场地模型。工作台 AirSim 的 2024、2026 入口为静态观察。2025 动力学入口使用原有的 `Field_2025_Grid`，该关卡保留 630 段网格标线，不添加静态飞机。

## 打开场景

- **Unreal Editor 5.6**　打开生成好的 NUEDC.uproject。默认载入 Field_2025。在内容浏览器的 Content → NUEDC 双击 Field_2024 或 Field_2026 即可换场。若视口起初在场外，选中 floor 中的地板并按 F，或在大纲中右击 Overview 进入相机视角。无需点击运行。未绑定 Cosys-AirSim、PX4 或 MissionBench 控制接口。
- **WSL Web**　按仓库内 support/optional/jxg_web_server/README.md 启动本地仿真控制台，刷新世界列表，搜索 nuedc。三个 .world 已放在内置 worlds 目录，贴图从相邻的 models/nuedc 加载。
- **Gazebo Classic**　需要单独打开静态世界时可用以下命令。默认暂停，切换年份只需改文件名。

```bash
cd ~/ros2/Quadcopter/support/optional/jxg_web_server/simulation
export GAZEBO_MODEL_PATH="$PWD/models:${GAZEBO_MODEL_PATH:-}"
gazebo -u worlds/nuedc_2025.world
```

## 抽签与资产

2024 年使用[更新题面与附件](https://nuedc-sh.sjtu.edu.cn/post_detail.php?id=30)的 24 张原码，固定一次随机排列。每个面从正面看按先上后下、从左到右编号。2025 年使用[全国赛 H 题及动物和地貌附件](https://res.nuedc-training.com.cn/topic/2025/topic_127.html)，原始地貌 11811 × 9449，成图 4000 × 3200。动物与禁飞区作为纸面贴图的一部分。灰虚线按 0.5 毫米绘制，缩小后较淡。2026 年依据[题面与打印附件](https://res.nuedc-training.com.cn/topic/2026/topic_136.html)按尺寸重绘轨迹、地标和同心环。车高、飞机外形、机头朝向和随机摆法为建模选择。五面网的可见编织纹理由 nets.py 生成，碰撞面独立于显示。

在仓库 simulation/nuedc 下，draw.json 是本轮二维码、动物位置与禁飞格真值，fields.json 为场景布局。静态预览采用同一布局离线渲染，光照与编辑器视图有差异。

## 重新生成

仓库已包含贴图和世界文件。只重做货架面标可运行 `python3 -c "import prints; prints.face_tabs()"`。修改几何后在 simulation/nuedc 运行 `python3 build.py` 即可生成 fields.json、三个 .world 和材质脚本。需要换抽签时调整 prints.py，运行 `python3 prints.py <二维码目录> <地貌及动物目录>`，再运行 build.py。制图依赖 ImageMagick、GraphicsMagick 和 DejaVu Serif。

仓库 unreal 为重建模板。复制至新的 Windows 目录，将 fields.json 以及 ../models/nuedc/materials/textures 下的 PNG 文件放入新工程的 SourceData 目录。用 UE 5.6 的 UnrealEditor-Cmd.exe 指定该工程和参数 `-run=pythonscript -script="<工程绝对路径>/Content/Python/BuildFields.py" -unattended -nullrhi -nosound` 生成三个关卡。默认遇到已存在的同名关卡会停止。迁移旧版项目时，可显式设置环境变量 `QUAD_UPGRADE_FIELDS=1` 后运行同一脚本。它按已有标签补齐防护网、场馆、货架与小车外观，调整网面碰撞高度，同时更新已有的网格版关卡。保存时保留原有相机、灯光和飞行起点。
