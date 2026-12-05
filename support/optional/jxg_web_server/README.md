# JXG Web 控制台

这里是从 2026-12-02 设备源码导出移植的 Web 控制台，包含桌面和移动页面、设备侧 C++ HTTP/WebSocket 服务，以及任务、遥测、相机和设备管理的桥接代码。模块位于工作区的可选目录，普通 ROS 2 构建会跳过。

## 本地查看静态页面

从仓库根目录准备浏览器依赖并启动静态服务：

```bash
python3 support/optional/jxg_web_server/tools/prepare_vendor.py
python3 -m http.server 8080 --bind 127.0.0.1 --directory support/optional/jxg_web_server/web
```

桌面页为 `http://127.0.0.1:8080/`，移动页为 `http://127.0.0.1:8080/mobile.html`。依赖脚本下载固定版本的 Three.js、xterm、ml-matrix 和 CodeMirror，校验归档的 SHA-512，并生成本地 `web/vendor/`，浏览器可离线加载这些文件。静态预览提供页面及资源访问，设备状态、任务下发和遥测依赖后端。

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
