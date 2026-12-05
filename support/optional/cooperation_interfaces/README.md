# 可选协同接口

此包定义平台无关的协同请求和参与者状态。后续协调器可通过 `ExecuteCooperativeActivity` 接收活动标识及参与平台列表，并通过 Feedback 与 Result 报告各参与者状态。活动标识由部署方的协调器解释。本包只生成消息和 Action 类型。

默认工作区扫描会跳过 `support/optional/`。需要协同时可以在工作区根目录显式构建：

```bash
colcon build --base-paths support/optional/cooperation_interfaces --packages-select cooperation_interfaces
```

标准飞行任务和 JSON 执行器使用 `messages` 中的飞行动作。小车专用控制、遥测和服务定义已从公共消息包移除。未来若接入小车，由该平台的适配器负责底层控制和遥测。
