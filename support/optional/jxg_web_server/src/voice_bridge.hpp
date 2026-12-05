#pragma once
#include <functional>
#include <string>

// 语音生成（TTS 语音库）：列表/增删改/生成/播放。
// 与 mission_bridge 同一套路：本头文件不 include rclcpp，
// 由 web_server_main.cpp 注入实现，web_bridge.cpp 只做 HTTP 路由与 JSON 取值。
namespace voice_bridge {

// GET /api/voice/list -> {"ok":true,"items":[...]}
inline std::function<std::string()> list;

// POST /api/voice/save {id?, name, text} -> 新建/更新（文本变了就回到“待生成”）
inline std::function<std::string(const std::string &id, const std::string &name,
                                 const std::string &text)> save;

// POST /api/voice/delete {id}
inline std::function<std::string(const std::string &id)> remove;

// POST /api/voice/generate {id}
inline std::function<std::string(const std::string &id)> generate;

// POST /api/voice/play {id} -> 播到板端喇叭
inline std::function<std::string(const std::string &id)> play;

// POST /api/voice/stop
inline std::function<std::string()> stop;

// 内部：ROS /voice/play 播报任意文案（id=文案 md5，语音库已有同一条目直接复用）
inline std::function<std::string(const std::string &id, const std::string &text)> speak;

inline void Reset()
{
    list = nullptr;
    save = nullptr;
    remove = nullptr;
    generate = nullptr;
    play = nullptr;
    stop = nullptr;
    speak = nullptr;
}

}  // namespace voice_bridge
