# 区域视觉识别与实例分割

`ros2 run yolip scene_analyzer` 启动独立的 `analyze_scene` Action，返回每个实例的掩膜和语义属性。`ros2 run yolip visual_plan '统计黄色圆形的数量和分布'` 将受限中文指令编译成任务 JSON。模型配置、消息和集成测试见 [视觉任务实现指南](../doc/VISUAL_TASKS.md)。

## 旧区域识别接口

`yolip` 提供 `detect_region` ROS 2 Action。Goal 的 `region_id` 是非零区域编号，用于关联识别结果。识别使用收到任务时缓存的最新相机帧，区域编号无需对应图像裁剪区域。

Result 返回区域编号、图像时间戳和所有超过阈值的识别结果，包括标签、类别编号、置信度和图像中心坐标。处理成功但没有目标时，结果列表为空。无图像和推理异常分别以错误码结束。Feedback 报告已处理和总候选框数。节点每次处理一个请求。

在已加载 ROS 2 Humble 的工作区根目录构建：

```bash
colcon build --packages-up-to yolip
source install/setup.bash
```

准备本地 YOLO 权重和 `cn-clip` 依赖后启动节点。ROS 2 Humble 的二进制 `cv_bridge` 需要与 NumPy 1.x 一起使用。Python 包元数据已约束 NumPy 和 OpenCV 的兼容版本。相机默认使用 `/camera/camera/color/image_raw`，可以通过 `image_topic` 参数指定。CLIP 缓存默认在 `~/.cache/yolip`，可以通过 `clip_cache_directory` 参数指定。

```bash
ros2 run yolip yolip --ros-args -p yolo_weights:=/absolute/path/to/yolo_cut.pt
ros2 action send_goal detect_region messages/action/DetectRegion '{region_id: 20}' --feedback
```

`yolip` 的旧触发、区域结果和就绪话题已由 Action 接口替代。其他视觉节点的连续图像和感知数据仍通过原话题传输。

## 视觉上下文

`scripts/data/camera_frame_context.py` 定义相机快照，包含图像和源时间戳，由订阅回调更新。`scripts/data/region_detection_context.py` 定义一次区域检测的上下文，包含请求的区域编号和该次执行选定的相机快照。推理过程持有同一帧，即使订阅回调同时收到新图像。
