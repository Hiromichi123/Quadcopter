# Jetson 上切换 8B 与 30B 模型

部署复用 `~/quad-edge/cuda/bin/llama-server` 和本机 `127.0.0.1:18080`。模型别名仍为 `local`。Agent 不需要修改任务或端口。8B 仍是 `./model.sh` 和 `quad-h25.service` 的默认模型。30B 使用独立的用户服务，关闭额外的历史提示缓存，保留 8192 上下文与单并发。服务都没有开机自启项。

## 权重与部署

1. 按 [原环境说明](README.md) 部署 8B 和带 CUDA 的 llama.cpp，确认 `llama-server --help` 支持 `LLAMA_ARG_CACHE_RAM`。
2. 将 [Qwen3-VL-30B-A3B-Instruct-GGUF](https://huggingface.co/Qwen/Qwen3-VL-30B-A3B-Instruct-GGUF/tree/f54435e6cc31258f04b0969105c3f6badb197931) 的 `Qwen3VL-30B-A3B-Instruct-Q4_K_M.gguf` 和 `mmproj-Qwen3VL-30B-A3B-Instruct-F16.gguf` 放到 AGX 的 `~/quad-edge/models`。两个文件共约 19.64 GB。校验值见同目录下的版本清单。
3. 首次在另一块板上部署时执行以下步骤。现有板上保留 8B 的原始校验文件。

```bash
edge="$HOME/ros2/quadcopter/support/optional/edge_h25"
cd ~/quad-edge/models
sha256sum -c "$edge/SHA256SUMS.30B"
mkdir -p ~/.config/systemd/user ~/quad-edge/logs
cp "$edge"/quad-h25{,-30b}.service ~/.config/systemd/user/
systemctl --user daemon-reload
```

## 手动使用

仅在任务空闲且没有其他客户端占用时切换。两个模型共用同一端口，应单独运行。不要在执行飞行任务时切换服务。

```bash
systemctl --user stop quad-h25.service
systemctl --user start quad-h25-30b.service
curl -fsS http://127.0.0.1:18080/health
curl -fsS http://127.0.0.1:18080/props | python3 -c 'import json,sys; print(json.load(sys.stdin)["model_path"])'
```

加载时健康检查可能暂时失败。等待 `status` 为 `ok` 且路径包含 `30B-A3B` 后再运行。诊断日志在 `~/quad-edge/logs/model-30b.log`。

```bash
cd ~/ros2/quadcopter/support/optional/edge_h25
./run.sh static "static30-$(date +%s)"
systemctl --user stop quad-h25-30b.service
# 后续需要切回原 8B 时
systemctl --user start quad-h25.service
```

30B 用户服务的 MemoryHigh / MemoryMax 为 23 / 25 GiB。统一内存不能只看服务的 RSS 和 cgroup，需同时观察整机 MemAvailable、温度和 Swap。

## 复跑离线对照

需要已准备好的 `~/quad-edge/{assets,static,calibration}` 以及 `~/quad-edge/runs/lio-flight1/` 的 60 张首帧和 `cells.json`。两项服务都需事先停止。脚本会启动和停止自己使用的模型。8B 使用临时用户服务覆盖提示缓存设置，不改常规服务。运行测试期间若连续约四秒 MemAvailable 低于 2 GiB，脚本会停止模型。此保护仅在测试脚本中生效。

```bash
cd ~/ros2/quadcopter/support/optional/edge_h25
id="comparison-$(date +%s)"
QUAD_BENCH_LIO=1 ./benchmark_model.sh 8b "$id"
QUAD_BENCH_LIO=1 ./benchmark_model.sh 30b "$id"
```

`QUAD_BENCH_LIO=1` 需要已经构建的 [台架入口](../airframe_bench/README.md)。只运行合成静止房间自测，未启动任何串口、实体雷达或仿真飞行。省略变量可跳过共载阶段。整组耗时为数分钟，原始记录在 `~/quad-edge/trials/<id>/{8b,30b}/`。通过以下命令在采集后评分，输入目录可复制到 PC，或直接在 AGX 运行。

```bash
python3 score_model.py "$HOME/quad-edge/trials/$id/8b"
python3 score_model.py "$HOME/quad-edge/trials/$id/30b"
```

默认标注为仓库里的 2025 场景 draw.json。替换数据要用 `--draw` 指定对应文件。基于同一张地图的复跑不能推断陌生场地上的成功率。

| 测试 | 内容 |
|---|---|
| static1 到 static3 | 每次由 Agent 选行扫或列扫，OpenCV 负责识别，模型引用证据提交总数 |
| probes | 原有 7 张已校正的 Gazebo 单格图像，只问动物个数 |
| review | 读取历史检测候选，复核同格多目标。重复种类只允许复拍 |
| grid | 60 张完整的 0.9 米正射图，直接输出中央格动物类别列表，允许重复 |
| roi | 同样 60 张仅保留中央 132 × 132 区域。两组均缩放至 448 × 448 |
| lio | 30 秒合成传感器驱动 Point-LIO，期间发起 7 次单格计数。查看 lio.log 和 with-lio.jsonl |
