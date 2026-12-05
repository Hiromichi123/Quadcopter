#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// WebRTC 低延迟视频输出(GStreamer webrtcbin)，按通道隔离的多会话实现：
//   color / ir1 / ir2 各自一条独立管道(appsrc -> h264parse -> rtph264pay -> webrtcbin)，
//   独立编码器、独立 ICE、独立会话生命周期，互不影响。
// 信令不走本模块的 HTTP: 平台经数据面(webrtc_offer, 带 stream)下发 SDP offer，这里同步返回 answer。
namespace webrtc_stream
{

struct Answer
{
    std::string sdp;
    std::string type = "answer";
    std::vector<std::string> candidates;   // trickle: 浏览器逐个 addIceCandidate
};

// 初始化 GStreamer 与主循环(只做一次)
bool Start(std::string *error);
void Stop();

// 通道编码参数(必须在 Negotiate 之前设置; 未设置时按 color 默认值)
void SetVideoConfig(const std::string &stream, int width, int height, int fps);

// 有新会话起播时请求对应编码器立刻产出一个 IDR(浏览器可立即解码)
void SetKeyframeHook(const std::string &stream, std::function<void()> fn);

// 编码器线程调用: 推一个 H.264 访问单元(Annex-B, 一帧一个 AU)
void Push(const std::string &stream, const uint8_t *data, size_t len, bool keyframe);

// 处理某个通道的 SDP offer, 阻塞至 answer 生成且 ICE 收集完成(最多 timeout_ms)
// token: 客户端会话标识; CloseSession 只有 token 匹配才真正关闭, 避免旧页面卸载时
//        迟到的 close 把新页面刚建立的会话拆掉。
bool Negotiate(const std::string &stream, const std::string &offer_sdp,
               const std::string &offer_type, const std::string &token,
               Answer *out, std::string *error, int timeout_ms = 6000);

// 关闭某个通道的会话; stream 为空表示关闭全部; token 非空时只关闭匹配的会话
void CloseSession(const std::string &stream, const std::string &token = "");
void CloseAll();
bool Active(const std::string &stream);
bool Wanted(const std::string &stream);

}  // namespace webrtc_stream
