#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

// H.265 硬编推流模块(RK3576 MPP, 见 h265-video-plan.md):
//   JPEG 帧(相机 compressed 话题) -> MPP MJPEG 硬解(NV12 零拷贝)
//   -> MPP HEVC 硬编 -> Annex-B NALU 回调
// 本类不依赖 rclcpp: 由 web_server_main 把 ROS 消息经 feedJpeg 转发进来,
// 编码输出经 PacketCb 转给 WebBridge 广播。
class H265Encoder
{
public:
    struct Config
    {
        int width = 1088;
        int height = 1920;
        int fps = 30;
        int bps = 4 * 1000 * 1000;   // CBR 目标码率
        int gop = 60;                // IDR 间隔(帧)
        bool avc = false;            // true=H.264(WebRTC 路), false=H.265
        // 编码输出尺寸(0=与输入相同)。当前实现只支持"输入的一半"(2x2 平均),
        // 用于彩色 1088x1920 -> 544x960: 帧/IDR 减半, 显著降低 Wi-Fi 丢包与绿屏。
        int out_width = 0;
        int out_height = 0;
    };

    // data: Annex-B 访问单元; is_idr=true 表示该包内含 IDR(EACH_IDR 模式下同包含 VPS/SPS/PPS)
    using PacketCb =
        std::function<void(const uint8_t *data, size_t len, uint32_t pts_ms, bool is_idr)>;

    H265Encoder();
    ~H265Encoder();

    // 初始化 MPP 解码/编码并启动工作线程; 失败(无 MPP 支持/初始化错误)返回 false
    bool start(const Config &cfg, PacketCb cb);
    void stop();

    // 已产出首个 IDR, 可接受客户端(新客户端靠 latestIdr 立即起播)
    bool ready() const;

    // 请求下一帧强制编为 IDR(新客户端接入时调用, 让其快速获得可解码锚点)
    void forceIdr();

    // ROS 回调线程调用: 喂入一帧 JPEG。只保留最新一帧, 编码跟不上时丢旧帧。
    void feedJpeg(const uint8_t *data, size_t len);

    // 最近一个 IDR 访问单元(Annex-B, 含 VPS/SPS/PPS); 无则空串
    std::string latestIdr() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
