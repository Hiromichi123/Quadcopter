# 电赛静态场地 · 2024–2026

三个场景共用一份几何描述。每场一架静态带护圈的示意四旋翼，红色护圈朝题图上方。不带动力插件、任务节点或自动飞行。场地原点在题图左下角，向右为 X，向上为 Y，Z 为距地高度，单位米。UE 坐标为 (100X, −100Y, 100Z)，单位厘米。

| 关卡 | 尺寸 | 飞机起点 | 布局 |
|---|---|---|---|
| Field_2024 | 5 × 4 | (0.75, 0.75) | 黑方块边长 0.5，黑圆心 (4.25, 3.25)。双面货架在 X=1.5、3.5，立柱高 1.9，码中心高 1.4、1.0 |
| Field_2025 | 5 × 4 | (4.5, 0.5) | 9 × 7 个 0.5 米格，25 厘米留边。红圈在 A9B1，禁飞区 A3B3 至 A5B3。五类动物各两个 |
| Field_2026 | 4 × 5 | (1.125, 1.125) | H 点双环，A 点 (1.5, 2)，小车平台中心 (1.5, 1.7)，前沿对齐 A 线。平台边长 0.6，双环直径 0.3 和 0.5 |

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

2024 年使用[更新题面与附件](https://nuedc-sh.sjtu.edu.cn/post_detail.php?id=30)的 24 张原码，固定一次随机排列。每个面从正面看按先上后下、从左到右编号。2025 年使用[全国赛 H 题及动物和地貌附件](https://res.nuedc-training.com.cn/topic/2025/topic_127.html)，原始地貌 11811 × 9449，成图 4000 × 3200。动物与禁飞区作为纸面贴图的一部分。灰虚线按 0.5 毫米绘制，缩小后较淡。2026 年依据[题面与打印附件](https://res.nuedc-training.com.cn/topic/2026/topic_136.html)按尺寸重绘轨迹、地标和同心环。车高、飞机外形、机头朝向和随机摆法为建模选择。场边用支架和隐形碰撞面简化安全网，不渲染网丝。

在仓库 simulation/nuedc 下，draw.json 是本轮二维码、动物位置与禁飞格真值，fields.json 为场景布局。静态预览采用同一布局离线渲染，光照与编辑器视图有差异。

## 重新生成

仓库已包含贴图和世界文件。修改几何后在 simulation/nuedc 运行 `python3 build.py` 即可生成 fields.json、三个 .world 和材质脚本。需要换抽签时调整 prints.py，运行 `python3 prints.py <二维码目录> <地貌及动物目录>`，再运行 build.py。制图依赖 ImageMagick、GraphicsMagick 和 DejaVu Serif。

仓库 unreal 为重建模板。复制至新的 Windows 目录，将 fields.json 以及 ../models/nuedc/materials/textures 下的 PNG 文件放入新工程的 SourceData 目录。用 UE 5.6 的 UnrealEditor-Cmd.exe 指定该工程和参数 `-run=pythonscript -script="<工程绝对路径>/Content/Python/BuildFields.py" -unattended -nullrhi -nosound` 生成三个关卡。脚本遇到已存在的同名关卡将停止。
