// H.265 硬编推流模块实现(RK3576 MPP)
// 链路: JPEG -> MPP MJPEG 硬解(non-simple 模式, 预分配输出帧经 packet meta 传入)
//       -> NV12 帧(buffer 引用计数直通) -> MPP HEVC 硬编 -> Annex-B 回调
// 关键约束(探针 h265-verify/mpp_dec_probe.c 验证):
//   1) 解码输入 packet 必须由 MppBuffer 承载(mpp_packet_init_with_buffer)
//   2) 输出帧须预分配大 buffer 并经 KEY_OUTPUT_FRAME meta 传入
//   3) decode_put_packet 后轮询 decode_get_frame 直到取到帧
#include "h265_encoder.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <thread>
#include <unistd.h>
#include <vector>

#ifndef MPP_ALIGN
#define MPP_ALIGN(x, a) (((x) + (a)-1) & ~((a)-1))
#endif

#ifdef JXG_HAVE_MPP
#include <rockchip/rk_mpi.h>
#include <rockchip/rk_venc_cmd.h>
#include <rockchip/mpp_frame.h>
#include <rockchip/mpp_meta.h>

// 扫描 Annex-B 起始码, 判断访问单元是否含 IDR(NAL type 19/20)
static bool AnnexBHasIdr(const uint8_t *p, size_t n, bool avc = false)
{
    for (size_t i = 0; i + 5 < n; ++i) {
        if (p[i] == 0 && p[i + 1] == 0 && p[i + 2] == 1) {
            if (avc) {
                if ((p[i + 3] & 0x1F) == 5) return true;   // H.264 IDR
            } else {
                int nal_type = (p[i + 3] >> 1) & 0x3F;
                if (nal_type == 19 || nal_type == 20) return true;
            }
            i += 3;
        }
    }
    return false;
}

// NV12 整数 2x 降采样(2x2 盒式平均)。
// 1088x1920 -> 544x960 恰好整除, 不需要 RGA/插值, 单帧约 1~3ms(小核)。
// MPP 的 NV12 布局: Y 平面 hor_stride*ver_stride, UV 交织平面紧随其后,
// 两者都用同一个 hor_stride。
static void Downscale2xNv12(const uint8_t *src, RK_U32 src_hstride, RK_U32 src_vstride,
                            uint8_t *dst, RK_U32 dst_hstride, RK_U32 dst_vstride,
                            RK_U32 dst_w, RK_U32 dst_h)
{
    for (RK_U32 y = 0; y < dst_h; ++y) {
        const uint8_t *s0 = src + size_t(2 * y) * src_hstride;
        const uint8_t *s1 = s0 + src_hstride;
        uint8_t *d = dst + size_t(y) * dst_hstride;
        for (RK_U32 x = 0; x < dst_w; ++x) {
            d[x] = uint8_t((s0[2 * x] + s0[2 * x + 1] + s1[2 * x] + s1[2 * x + 1] + 2) >> 2);
        }
    }
    const uint8_t *suv = src + size_t(src_hstride) * src_vstride;
    uint8_t *duv = dst + size_t(dst_hstride) * dst_vstride;
    const RK_U32 cw = dst_w / 2;
    for (RK_U32 y = 0; y < dst_h / 2; ++y) {
        const uint8_t *s0 = suv + size_t(2 * y) * src_hstride;
        const uint8_t *s1 = s0 + src_hstride;
        uint8_t *d = duv + size_t(y) * dst_hstride;
        for (RK_U32 x = 0; x < cw; ++x) {
            const int u = (s0[4 * x] + s0[4 * x + 2] + s1[4 * x] + s1[4 * x + 2] + 2) >> 2;
            const int v = (s0[4 * x + 1] + s0[4 * x + 3] + s1[4 * x + 1] + s1[4 * x + 3] + 2) >> 2;
            d[2 * x] = uint8_t(u);
            d[2 * x + 1] = uint8_t(v);
        }
    }
}

struct H265Encoder::Impl
{
    Config cfg;
    PacketCb cb;

    std::atomic<bool> run{false};
    std::atomic<bool> idr_ready{false};
    std::atomic<unsigned> idr_out{0};   // 最近统计窗口内产出的 IDR 数量
    std::thread worker;

    // 输入队列: 只保留最新 1 帧(编码慢于采集时丢旧帧, 保证低延迟)
    std::mutex q_mtx;
    std::condition_variable q_cv;
    std::deque<std::vector<uint8_t>> q;

    // IDR 缓存(新 WS 客户端立即下发)
    std::mutex idr_mtx;
    std::string idr_cache;
    std::string hdr_cache;  // VPS/SPS/PPS(MPP_ENC_GET_HDR_SYNC), 随每个 IDR 前置拼发

    MppCtx dec_ctx = nullptr;
    MppApi *dec_mpi = nullptr;
    MppCtx enc_ctx = nullptr;
    MppApi *enc_mpi = nullptr;
    MppBufferGroup grp = nullptr;
    RK_U32 hor_stride = 0, ver_stride = 0;      // 解码(输入)尺寸
    RK_U32 enc_width = 0, enc_height = 0;       // 编码(输出)尺寸
    RK_U32 enc_hor_stride = 0, enc_ver_stride = 0;
    bool scale_half = false;                    // 启用 2x 降采样
    // 降采样中转缓冲: MPP 的 ION 帧缓冲是 uncached 的, 直接逐字节读 1088x1920
    // 要 ~500ms/帧; 先用 mpp_buffer_read 整块拷到普通内存再缩放(~10ms)。
    std::vector<uint8_t> scl_src;
    std::vector<uint8_t> scl_dst;


    uint32_t pts_base_ms = 0;
    bool pts_base_set = false;

    static uint32_t NowMs()
    {
        return uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count());
    }

    bool Init()
    {
        hor_stride = MPP_ALIGN(RK_U32(cfg.width), 16);
        ver_stride = MPP_ALIGN(RK_U32(cfg.height), 16);

        // 编码尺寸: 默认与输入一致; 配置了 out_* 时只接受"正好一半"(2x 盒式缩放)。
        enc_width = RK_U32(cfg.out_width > 0 ? cfg.out_width : cfg.width);
        enc_height = RK_U32(cfg.out_height > 0 ? cfg.out_height : cfg.height);
        scale_half = enc_width * 2 == RK_U32(cfg.width) && enc_height * 2 == RK_U32(cfg.height);
        if ((cfg.out_width > 0 || cfg.out_height > 0) && !scale_half) {
            std::cerr << "[h265] out " << cfg.out_width << "x" << cfg.out_height
                      << " 不是输入 " << cfg.width << "x" << cfg.height
                      << " 的一半, 忽略缩放" << std::endl;
            enc_width = RK_U32(cfg.width);
            enc_height = RK_U32(cfg.height);
        }
        if (scale_half) {
            std::cout << "[h265] downscale " << cfg.width << "x" << cfg.height
                      << " -> " << enc_width << "x" << enc_height << " (2x2 box, CPU)" << std::endl;
        }
        enc_hor_stride = MPP_ALIGN(enc_width, 16);
        enc_ver_stride = MPP_ALIGN(enc_height, 16);
        if (scale_half) {
            scl_src.resize(size_t(hor_stride) * ver_stride * 3 / 2);
            scl_dst.resize(size_t(enc_hor_stride) * enc_ver_stride * 3 / 2);
        }

        // ---- MJPEG 解码器 ----
        if (mpp_create(&dec_ctx, &dec_mpi) ||
            mpp_init(dec_ctx, MPP_CTX_DEC, MPP_VIDEO_CodingMJPEG)) {
            std::cerr << "[h265] mpp dec init failed" << std::endl;
            return false;
        }
        MppDecCfg dcfg = nullptr;
        mpp_dec_cfg_init(&dcfg);
        dec_mpi->control(dec_ctx, MPP_DEC_GET_CFG, dcfg);
        mpp_dec_cfg_set_u32(dcfg, "base:split_parse", 1);
        dec_mpi->control(dec_ctx, MPP_DEC_SET_CFG, dcfg);

        // ---- H.265 编码器 ----
        if (mpp_create(&enc_ctx, &enc_mpi) ||
            mpp_init(enc_ctx, MPP_CTX_ENC,
                     cfg.avc ? MPP_VIDEO_CodingAVC : MPP_VIDEO_CodingHEVC)) {
            std::cerr << "[h265] mpp enc init failed" << std::endl;
            return false;
        }
        MppEncCfg ecfg = nullptr;
        mpp_enc_cfg_init(&ecfg);
        mpp_enc_cfg_set_s32(ecfg, "prep:width", RK_S32(enc_width));
        mpp_enc_cfg_set_s32(ecfg, "prep:height", RK_S32(enc_height));
        mpp_enc_cfg_set_s32(ecfg, "prep:hor_stride", RK_S32(enc_hor_stride));
        mpp_enc_cfg_set_s32(ecfg, "prep:ver_stride", RK_S32(enc_ver_stride));
        mpp_enc_cfg_set_s32(ecfg, "prep:format", MPP_FMT_YUV420SP);
        mpp_enc_cfg_set_s32(ecfg, "rc:mode", MPP_ENC_RC_MODE_CBR);
        mpp_enc_cfg_set_s32(ecfg, "rc:bps_target", cfg.bps);
        mpp_enc_cfg_set_s32(ecfg, "rc:bps_min", cfg.bps * 17 / 20);
        mpp_enc_cfg_set_s32(ecfg, "rc:bps_max", cfg.bps * 17 / 16);
        mpp_enc_cfg_set_s32(ecfg, "rc:fps_in_flex", 0);
        mpp_enc_cfg_set_s32(ecfg, "rc:fps_in_num", cfg.fps);
        mpp_enc_cfg_set_s32(ecfg, "rc:fps_in_denom", 1);
        mpp_enc_cfg_set_s32(ecfg, "rc:fps_out_flex", 0);
        mpp_enc_cfg_set_s32(ecfg, "rc:fps_out_num", cfg.fps);
        mpp_enc_cfg_set_s32(ecfg, "rc:fps_out_denom", 1);
        mpp_enc_cfg_set_s32(ecfg, "rc:gop", cfg.gop);
        if (enc_mpi->control(enc_ctx, MPP_ENC_SET_CFG, ecfg)) {
            std::cerr << "[h265] enc SET_CFG failed" << std::endl;
            return false;
        }
        {   // 回读配置, 确认驱动真的接受了 GOP/帧率(排查彩色 H.264 不产 IDR)
            MppEncCfg chk = nullptr;
            mpp_enc_cfg_init(&chk);
            if (enc_mpi->control(enc_ctx, MPP_ENC_GET_CFG, chk) == 0) {
                RK_S32 gop_v = -1, fps_v = -1;
                mpp_enc_cfg_get_s32(chk, "rc:gop", &gop_v);
                mpp_enc_cfg_get_s32(chk, "rc:fps_in_num", &fps_v);
                std::cout << "[h265] enc cfg " << (cfg.avc ? "h264" : "h265")
                          << " " << enc_width << "x" << enc_height
                          << " gop_set=" << cfg.gop << " gop_read=" << gop_v
                          << " fps_set=" << cfg.fps << " fps_read=" << fps_v
                          << std::endl;
            }
            mpp_enc_cfg_deinit(chk);
        }

        // 取码流头(VPS/SPS/PPS), 应用层把它拼到每个 IDR 前下发。
        // 注意 MPP_ENC_GET_HDR_SYNC 语义: 传入的是"调用方已带 buffer 的 MppPacket"
        // (直接传 MppPacket 句柄, 不是指针的指针), MPP 把码流头拷进该 buffer。
        {
            uint8_t hdr_buf[2048];
            MppPacket hdr_pkt = nullptr;
            mpp_packet_init(&hdr_pkt, hdr_buf, sizeof(hdr_buf));
            if (enc_mpi->control(enc_ctx, MPP_ENC_GET_HDR_SYNC, hdr_pkt) == 0 && hdr_pkt) {
                const uint8_t *d = (const uint8_t *)mpp_packet_get_data(hdr_pkt);
                size_t n = mpp_packet_get_length(hdr_pkt);
                if (d && n) hdr_cache.assign((const char *)d, n);
            }
            mpp_packet_deinit(&hdr_pkt);
        }
        if (hdr_cache.empty()) {
            std::cerr << "[h265] enc header(VPS/SPS/PPS) empty" << std::endl;
            return false;
        }
        {   // 打印码流头前 24 字节: H.264 的 profile_idc / level_idc 直接体现在这
            std::cout << "[h265] hdr " << (cfg.avc ? "h264" : "h265") << " "
                      << enc_width << "x" << enc_height << " len=" << hdr_cache.size() << " hex=";
            const size_t dump = hdr_cache.size() < 24 ? hdr_cache.size() : 24;
            const char *hexd = "0123456789abcdef";
            for (size_t i = 0; i < dump; ++i) {
                unsigned char b = (unsigned char)hdr_cache[i];
                std::cout << hexd[b >> 4] << hexd[b & 0xF];
            }
            std::cout << std::endl;
        }

        // 解码/编码共用的 buffer 组(buffer 经引用计数在两模块间流转)
        if (mpp_buffer_group_get_internal(&grp, MPP_BUFFER_TYPE_ION)) {
            std::cerr << "[h265] buffer group alloc failed" << std::endl;
            return false;
        }
        return true;
    }

    void Destroy()
    {
        if (dec_ctx) { dec_mpi->reset(dec_ctx); mpp_destroy(dec_ctx); dec_ctx = nullptr; }
        if (enc_ctx) { enc_mpi->reset(enc_ctx); mpp_destroy(enc_ctx); enc_ctx = nullptr; }
        if (grp) { mpp_buffer_group_put(grp); grp = nullptr; }
    }

    // 处理一帧 JPEG: 解码 -> 编码 -> 回调。返回编码输出字节数。
    size_t Process(const std::vector<uint8_t> &jpg)
    {
        uint32_t pts_ms = NowMs();

        // 1) 输入 packet(MppBuffer 承载)
        MppBuffer pkt_buf = nullptr;
        if (mpp_buffer_get(grp, &pkt_buf, jpg.size()) || !pkt_buf) return 0;
        memcpy(mpp_buffer_get_ptr(pkt_buf), jpg.data(), jpg.size());
        MppPacket pkt = nullptr;
        mpp_packet_init_with_buffer(&pkt, pkt_buf);
        mpp_packet_set_length(pkt, jpg.size());
        mpp_buffer_put(pkt_buf);  // packet 已持有引用

        // 2) 预分配输出帧(NV12 需 1.5x, 留 2x 余量防 422)
        MppBuffer frm_buf = nullptr;
        if (mpp_buffer_get(grp, &frm_buf, hor_stride * ver_stride * 2) || !frm_buf) {
            mpp_packet_deinit(&pkt);
            return 0;
        }
        MppFrame out_frame = nullptr;
        mpp_frame_init(&out_frame);
        mpp_frame_set_buffer(out_frame, frm_buf);
        mpp_buffer_put(frm_buf);  // frame 已持有引用

        MppMeta meta = mpp_packet_get_meta(pkt);
        if (meta) mpp_meta_set_frame(meta, KEY_OUTPUT_FRAME, out_frame);

        // 3) 解码
        MppFrame frame = nullptr;
        if (dec_mpi->decode_put_packet(dec_ctx, pkt) == 0) {
            for (int i = 0; i < 100 && !frame; ++i) {  // 最长 ~100ms
                if (dec_mpi->decode_get_frame(dec_ctx, &frame) == 0 && frame) break;
                usleep(1000);
            }
        }
        mpp_packet_deinit(&pkt);
        if (!frame) {  // 解码超时: 回收输出帧
            mpp_frame_deinit(&out_frame);
            return 0;
        }
        if (mpp_frame_get_errinfo(frame) || mpp_frame_get_discard(frame)) {
            mpp_frame_deinit(&frame);
            return 0;
        }

        // 4) 编码: 默认 buffer 引用计数直通编码器(零拷贝); 开启半分辨率时
        //    先在 CPU 上做 2x2 平均缩放, 再用缩放帧编码(彩色 1088x1920 -> 544x960)。
        mpp_frame_set_pts(frame, pts_ms);
        MppFrame enc_frame = frame;
        MppFrame scl_frame = nullptr;
        if (scale_half) {
            const RK_U32 sw = mpp_frame_get_width(frame);
            const RK_U32 sh = mpp_frame_get_height(frame);
            MppBuffer scl_buf = nullptr;
            if (sw != enc_width * 2 || sh != enc_height * 2) {
                static bool warned = false;
                if (!warned) {
                    warned = true;
                    std::cerr << "[h265] downscale skip: src " << sw << "x" << sh
                              << " != " << enc_width * 2 << "x" << enc_height * 2 << std::endl;
                }
                mpp_frame_deinit(&frame);
                return 0;
            }
            if (mpp_buffer_get(grp, &scl_buf, size_t(enc_hor_stride) * enc_ver_stride * 2) ||
                !scl_buf) {
                mpp_frame_deinit(&frame);
                return 0;
            }
            MppBuffer src_buf = mpp_frame_get_buffer(frame);
            if (!src_buf) {
                mpp_buffer_put(scl_buf);
                mpp_frame_deinit(&frame);
                return 0;
            }
            mpp_frame_init(&scl_frame);
            mpp_frame_set_buffer(scl_frame, scl_buf);
            mpp_frame_set_width(scl_frame, enc_width);
            mpp_frame_set_height(scl_frame, enc_height);
            mpp_frame_set_hor_stride(scl_frame, enc_hor_stride);
            mpp_frame_set_ver_stride(scl_frame, enc_ver_stride);
            mpp_frame_set_fmt(scl_frame, MPP_FMT_YUV420SP);
            mpp_frame_set_pts(scl_frame, pts_ms);
            // ION 缓冲 uncached: 整块拷到普通内存后再做 2x2 平均(逐字节直读要 500ms)
            const RK_U32 shs = mpp_frame_get_hor_stride(frame);
            const RK_U32 svs = mpp_frame_get_ver_stride(frame);
            size_t src_need = size_t(shs) * svs * 3 / 2;
            const size_t src_cap = mpp_buffer_get_size(src_buf);
            if (src_need > src_cap) src_need = src_cap;   // 防御: 不越过源 buffer
            if (src_need > scl_src.size()) scl_src.resize(src_need);
            if (mpp_buffer_read(src_buf, 0, scl_src.data(), src_need) != MPP_OK) {
                mpp_buffer_put(scl_buf);  // frame 已持有引用, 这里只归还本地引用
                mpp_frame_deinit(&scl_frame);
                mpp_frame_deinit(&frame);
                return 0;
            }
            Downscale2xNv12(scl_src.data(), shs, svs, scl_dst.data(),
                            enc_hor_stride, enc_ver_stride, enc_width, enc_height);
            mpp_buffer_write(scl_buf, 0, scl_dst.data(), scl_dst.size());
            mpp_buffer_put(scl_buf);  // frame 已持有引用
            enc_frame = scl_frame;
        }
        if (enc_mpi->encode_put_frame(enc_ctx, enc_frame) != 0) {
            mpp_frame_deinit(&frame);
            if (scl_frame) mpp_frame_deinit(&scl_frame);
            return 0;
        }
        mpp_frame_deinit(&frame);  // 编码器内部仍持有 buffer 引用, 用完自动归还组
        if (scl_frame) mpp_frame_deinit(&scl_frame);  // 编码器已持有缩放 buffer 引用

        // 5) 取码流包并回调(IDR 前拼码流头, 保证客户端随时可起播)
        size_t out_bytes = 0;
        std::vector<uint8_t> au;  // 仅 IDR 用: hdr + packet
        MppPacket out = nullptr;
        while (enc_mpi->encode_get_packet(enc_ctx, &out) == 0 && out) {
            const uint8_t *data = (const uint8_t *)mpp_packet_get_data(out);
            size_t len = mpp_packet_get_length(out);
            if (data && len) {
                bool is_idr = AnnexBHasIdr(data, len, cfg.avc);
                if (is_idr) {
                    au.assign(hdr_cache.begin(), hdr_cache.end());
                    au.insert(au.end(), data, data + len);
                    data = au.data();
                    len = au.size();
                    std::lock_guard<std::mutex> lk(idr_mtx);
                    idr_cache.assign((const char *)data, len);
                    idr_ready.store(true);
                    idr_out.fetch_add(1);
                }
                if (cb) cb(data, len, pts_ms, is_idr);
                out_bytes += len;
            }
            mpp_packet_deinit(&out);
            out = nullptr;
        }
        return out_bytes;
    }

    void Loop()
    {
        uint64_t in_cnt = 0, out_cnt = 0, out_bytes = 0;
        double proc_sum = 0, proc_max = 0;
        double stat_t0 = std::chrono::duration<double>(
                             std::chrono::steady_clock::now().time_since_epoch()).count();
        while (run.load()) {
            std::vector<uint8_t> jpg;
            {
                std::unique_lock<std::mutex> lk(q_mtx);
                q_cv.wait(lk, [&] { return !q.empty() || !run.load(); });
                if (!run.load()) break;
                jpg = std::move(q.front());
                q.pop_front();
            }
            ++in_cnt;
            const auto proc_t0 = std::chrono::steady_clock::now();
            size_t nb = Process(jpg);
            if (nb) { ++out_cnt; out_bytes += nb; }
            double proc_ms = std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - proc_t0).count();
            proc_sum += proc_ms;
            if (proc_ms > proc_max) proc_max = proc_ms;

            double now = std::chrono::duration<double>(
                             std::chrono::steady_clock::now().time_since_epoch()).count();
            double dt = now - stat_t0;
            if (dt >= 5.0) {
                std::cout << "[h265] [" << (cfg.avc ? "h264" : "h265") << " "
                          << enc_width << "x" << enc_height << "] in "
                          << in_cnt / dt << " fps, enc "
                          << out_cnt / dt << " fps, "
                          << (out_bytes * 8.0 / dt / 1e6) << " Mbps"
                          << ", idr " << idr_out.exchange(0) << "/5s"
                          << ", proc " << (in_cnt ? proc_sum / in_cnt : 0) << "ms avg/"
                          << proc_max << "ms max" << std::endl;
                in_cnt = 0; out_cnt = 0; out_bytes = 0;
                proc_sum = 0; proc_max = 0;
                stat_t0 = now;
            }
        }
        // 排空编码器(EOS)
        MppFrame eos = nullptr;
        mpp_frame_init(&eos);
        mpp_frame_set_eos(eos, 1);
        enc_mpi->encode_put_frame(enc_ctx, eos);
        mpp_frame_deinit(&eos);
        MppPacket out = nullptr;
        while (enc_mpi->encode_get_packet(enc_ctx, &out) == 0 && out) {
            const uint8_t *data = (const uint8_t *)mpp_packet_get_data(out);
            size_t len = mpp_packet_get_length(out);
            if (cb && data && len) cb(data, len, NowMs(), AnnexBHasIdr(data, len, cfg.avc));
            mpp_packet_deinit(&out);
            out = nullptr;
        }
    }
};
#else
struct H265Encoder::Impl {};
#endif  // JXG_HAVE_MPP

H265Encoder::H265Encoder() = default;
H265Encoder::~H265Encoder() { stop(); }

bool H265Encoder::start(const Config &cfg, PacketCb cb)
{
#ifdef JXG_HAVE_MPP
    impl_.reset(new Impl);
    impl_->cfg = cfg;
    impl_->cb = std::move(cb);
    if (!impl_->Init()) {
        impl_->Destroy();
        impl_.reset();
        return false;
    }
    impl_->run.store(true);
    impl_->worker = std::thread([this] { impl_->Loop(); });
    const int out_w = impl_->scale_half ? int(impl_->enc_width) : cfg.width;
    const int out_h = impl_->scale_half ? int(impl_->enc_height) : cfg.height;
    std::cout << "[h265] encoder started: " << out_w << "x" << out_h
              << "@" << cfg.fps << " CBR " << cfg.bps / 1000 << " kbps gop " << cfg.gop
              << (impl_->scale_half ? " (src " + std::to_string(cfg.width) + "x"
                                      + std::to_string(cfg.height) + ")" : std::string())
              << std::endl;
    return true;
#else
    (void)cfg; (void)cb;
    std::cerr << "[h265] built without MPP support (JXG_HAVE_MPP undefined), disabled"
              << std::endl;
    return false;
#endif
}

void H265Encoder::stop()
{
#ifdef JXG_HAVE_MPP
    if (!impl_) return;
    impl_->run.store(false);
    impl_->q_cv.notify_all();
    if (impl_->worker.joinable()) impl_->worker.join();
    impl_->Destroy();
    impl_.reset();
#endif
}

bool H265Encoder::ready() const
{
#ifdef JXG_HAVE_MPP
    return impl_ && impl_->idr_ready.load();
#else
    return false;
#endif
}

void H265Encoder::forceIdr()
{
#ifdef JXG_HAVE_MPP
    if (impl_ && impl_->enc_ctx && impl_->run.load())
    {
        // 关键帧请求的返回码要打出来: 彩色 H.264 长时间 idr 0/5s 时靠它判断
        // 是"驱动拒绝"(rc!=0) 还是"请求成功但没产出 IDR"。
        const int rc = impl_->enc_mpi->control(impl_->enc_ctx, MPP_ENC_SET_IDR_FRAME, nullptr);
        static int64_t last_log_ms = 0;
        const int64_t now_ms = int64_t(Impl::NowMs());
        if (rc != 0 || now_ms - last_log_ms > 10000)
        {
            last_log_ms = now_ms;
            std::cout << "[h265] forceIdr " << (impl_->cfg.avc ? "h264" : "h265")
                      << " " << impl_->cfg.width << "x" << impl_->cfg.height
                      << " rc=" << rc << std::endl;
        }
    }
#endif
}

void H265Encoder::feedJpeg(const uint8_t *data, size_t len)
{
#ifdef JXG_HAVE_MPP
    if (!impl_ || !impl_->run.load()) return;
    std::lock_guard<std::mutex> lk(impl_->q_mtx);
    if (!impl_->q.empty()) impl_->q.pop_front();  // 只留最新帧
    impl_->q.emplace_back(data, data + len);
    impl_->q_cv.notify_one();
#else
    (void)data; (void)len;
#endif
}

std::string H265Encoder::latestIdr() const
{
#ifdef JXG_HAVE_MPP
    if (!impl_) return "";
    std::lock_guard<std::mutex> lk(impl_->idr_mtx);
    return impl_->idr_cache;
#else
    return "";
#endif
}
