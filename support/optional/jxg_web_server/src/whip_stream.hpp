#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

// WHIP 推流输出（跨网段预览）：appsrc(H.264 Annex-B) -> h264parse -> rtph264pay
//   -> webrtcbin(sendonly) --WHIP/HTTP--> 平台 MediaMTX
//
// 与 webrtc_stream 的区别：webrtc_stream 是 answerer（浏览器发 offer、直连大脑），
// 本模块是 offerer（大脑主动向平台 MediaMTX 推流），媒体经平台 SFU 分发给浏览器。
// 三路通道(color/ir1/ir2)各自独立会话，互不影响；推流失败自动退避重连。
//
// 依赖 webrtc_stream::Start() 已创建 GStreamer 主循环（同一进程，共用默认上下文）。
namespace whip_stream
{

// 初始化(幂等)；会确保 webrtc_stream 的 GStreamer 主循环已启动
bool Start(std::string *error);
void Stop();

// 通道编码参数（必须在 Open 之前设置）
void SetVideoConfig(const std::string &stream, int width, int height, int fps);

// 起播/重连时请求编码器立刻产出一个 IDR
void SetKeyframeHook(const std::string &stream, std::function<void()> fn);

// 打开指定通道的 WHIP 推流（异步：起后台线程，立即返回）
// url 形如 http://<平台地址>/api/robot/camera/whip/<stream>
// token 为 X-Robot-Token；重复调用相同 url 时幂等
bool Open(const std::string &stream, const std::string &url,
          const std::string &token, std::string *error);

// 关闭通道推流（会尽力向平台 DELETE 会话，然后等后台线程退出）
void Close(const std::string &stream);
void CloseAll();

// 新观看者加入时请求一个关键帧（平台经桥下发 whip_keyframe）
void RequestKeyframe(const std::string &stream);

// 编码器线程调用：推一个 H.264 访问单元(Annex-B, 一帧一个 AU)
void Push(const std::string &stream, const uint8_t *data, size_t len, bool keyframe);

bool Active(const std::string &stream);
// 有观看需求(推流中/正在协商)时返回 true，用于决定是否解码/编码
bool Wanted(const std::string &stream);

}  // namespace whip_stream
