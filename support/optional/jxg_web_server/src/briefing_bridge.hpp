#pragma once
#include <functional>
#include <string>

// 作业交底语音播报 (/rl_briefing/play + /rl_briefing/status)。
// 与 mission_bridge 同一套路: 本头文件不 include rclcpp,
// 由 web_server_main.cpp 注入具体实现, web_bridge.cpp 只调回调。
namespace briefing_bridge {

// GET /api/briefing/state -> {"ok":true,"running":bool,"status":"...","ts":...}
inline std::function<std::string()> get_state;

// POST /api/briefing/play (body=场景 id / 逗号多选 / "stop" / "list") -> JSON
inline std::function<std::string(const std::string &)> play;

inline void Reset()
{
    get_state = nullptr;
    play = nullptr;
}

}  // namespace briefing_bridge
