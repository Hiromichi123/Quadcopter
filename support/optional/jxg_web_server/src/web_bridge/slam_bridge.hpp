#pragma once
#include <functional>
#include <string>

// SLAM 生命周期并入 web_server（Point-LIO 仍跑独立进程）。
// 与 mission_bridge 同一套路: 头文件不 include rclcpp，
// 由 web_server_main.cpp 注入实现, web_bridge.cpp 只调回调。
namespace slam_bridge {

struct OpResult {
    int status = 500;      // HTTP 状态码
    std::string body;      // 完整 JSON
};

// GET /api/debug/state: 取 8080 的 ros/dog 状态, 用本地 slam 状态替换后返回。
// 失败返回空串, web_bridge 回退到 8080 代理。
inline std::function<std::string()> get_debug_state;

// POST /api/debug/start {"target":"slam", "reconstruction":?, "slam_mapping":?}
inline std::function<OpResult(bool reconstruction, bool slam_mapping)> start_slam;

// POST /api/debug/stop {"target":"slam"}
inline std::function<OpResult()> stop_slam;

// POST /api/debug/slam/restart
inline std::function<OpResult()> restart_slam;

// GET /api/debug/log?target=slam&offset=N -> {"ok":true,"text":...,"offset":..,"size":..}
inline std::function<std::string(size_t offset)> get_slam_log;

// 非大脑角色启动时置空, /api/debug/* 保持原 8080 代理行为
inline void Ready()
{
    get_debug_state = {};
    start_slam = {};
    stop_slam = {};
    restart_slam = {};
    get_slam_log = {};
}

}  // namespace slam_bridge
