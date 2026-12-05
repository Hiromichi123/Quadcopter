#pragma once
#include <functional>
#include <string>

// 外设状态聚合（扬声器 / 麦克风 / 雷达 / 摄像头）。
// 与其它 bridge 一致：本头文件不 include rclcpp，具体采集由 web_server_main.cpp
// 注入，web_bridge.cpp 只做路由。
namespace peripheral_bridge {

// GET /api/peripherals/state ->
// {"ok":true,"ts":...,"speaker":{...},"microphone":{...},"lidar":{...},"camera":{...}}
inline std::function<std::string()> get_state;

inline void Reset()
{
    get_state = nullptr;
}

}  // namespace peripheral_bridge
