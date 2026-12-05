#pragma once
#include <functional>
#include <string>

// 相机采集由 web_server 进程内完成 (CameraBuffer)，不再有独立采集进程。
// 与 mission_bridge.hpp 同一套路: 本头文件不 include rclcpp,
// 由 web_server_main.cpp 注入具体实现, web_bridge.cpp 只调回调。
namespace camera_bridge {

// GET /api/camera/frame 的返回 (jpg 字节)
struct FrameResult {
    std::string jpeg;            // ok=true 时非空
    std::string generation;      // X-Camera-Generation
    unsigned long long frame_id = 0;  // X-Camera-Frame
    bool ok = false;
    int status = 409;            // ok=false 时回给前端的 HTTP 状态
    std::string error;           // ok=false 时的完整 JSON
};

// cam: 0=彩色, 1/2=红外
inline std::function<FrameResult(int)> get_frame;

// GET /api/camera/state / /api/camera/ir/state -> 完整 JSON 文本
inline std::function<std::string(int)> get_state;

// 非大脑角色 (小脑) 启动时置空, /api/camera/* 维持原来转发 8080 的行为
inline void Ready()
{
    get_frame = {};
    get_state = {};
}

}  // namespace camera_bridge
