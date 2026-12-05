// WebRTC 低延迟输出: H.264 Annex-B -> appsrc -> h264parse -> rtph264pay -> webrtcbin
//
// 多路会话(20261108):
//   color / ir1 / ir2 各自一套独立的 pipeline、appsrc、webrtcbin、ICE 候选与会话代号。
//   互相之间不共享任何可变状态，任何一路协商失败/关闭都不影响另外两路。
//
// 稳定性要点:
//   1) 会话串行化: 同一路只允许一个 Negotiate; 不同路可并行协商。
//   2) 状态切换不持锁: gst_element_set_state(NULL) 会等流水线线程退出,
//      持锁做会和 Push() 互等。
//   3) 会话代号: 每次协商/关闭递增 gen, 旧会话迟到的 promise 回调直接丢弃。
//   4) 关键帧看门狗: 起播后长时间没发 IDR 时主动请求关键帧, 浏览器丢参考链可自愈。
#include "webrtc_stream.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>

#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/sdp/sdp.h>
#include <gst/webrtc/webrtc.h>

namespace webrtc_stream
{
namespace
{

constexpr int kMaxStreams = 3;
const char *kStreamIds[kMaxStreams] = {"color", "ir1", "ir2"};

int64_t NowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct Session
{
    const char *id = "color";
    int idx = 0;

    std::mutex mu;                 // 保护 pipeline/appsrc/webrtc/candidates
    std::timed_mutex sess_mu;      // 串行化本通道的会话生命周期
    std::atomic<uint64_t> gen{0};  // 会话代号: 旧回调据此作废

    GstElement *pipeline = nullptr;
    GstElement *appsrc = nullptr;
    GstElement *webrtc = nullptr;
    std::vector<std::string> candidates;
    std::string offer_text;
    std::string token;             // 当前会话的客户端标识(旧 close 据此作废)

    std::atomic<bool> playing{false};
    std::atomic<bool> sent_key{false};
    std::atomic<bool> negotiating{false};
    std::atomic<bool> gathering_done{false};

    std::mutex neg_mu;
    std::condition_variable neg_cv;
    std::atomic<bool> negotiated{false};
    std::atomic<bool> negotiate_ok{false};
    std::string answer_sdp;
    std::string neg_error;

    std::function<void()> key_hook;
    int w = 1088;
    int h = 1920;
    int fps = 20;

    std::atomic<int64_t> last_push_ms{0};
    std::atomic<int64_t> last_idr_ms{0};
    std::atomic<int> push_cnt{0};
    std::atomic<int> idr_cnt{0};
};

Session g_sessions[kMaxStreams];
// 串行化跨会话的 GStreamer 管道创建/状态切换:
// 三路同时拆/建管道时并发调用 gst_element_set_state 容易触发段错误。
std::mutex g_gst_mu;
GMainLoop *g_loop = nullptr;
std::thread g_loop_thread;
std::thread g_watch_thread;
std::atomic<bool> g_watch_run{false};
bool g_started = false;

// 回调携带的 data 打包成: [gen << 8 | idx]。据此既能定位通道, 又能识别过期回调。
gpointer PackGen(const Session &s)
{
    return GSIZE_TO_POINTER(static_cast<gsize>((s.gen.load() << 8) | gsize(s.idx)));
}

Session *SessionFromGen(gpointer data)
{
    const gsize v = GPOINTER_TO_SIZE(data);
    const int idx = static_cast<int>(v & 0xFF);
    if (idx < 0 || idx >= kMaxStreams) return nullptr;
    Session &s = g_sessions[idx];
    if ((v >> 8) != s.gen.load()) return nullptr;
    return &s;
}

Session *FindSession(const std::string &id)
{
    for (int i = 0; i < kMaxStreams; ++i)
        if (id == kStreamIds[i]) return &g_sessions[i];
    return nullptr;
}

// 从 offer 里找浏览器给的 H.264 payload type(96..127), 保证 answer 用同一个 PT
int FindH264Payload(const std::string &sdp)
{
    size_t pos = 0;
    while ((pos = sdp.find("a=rtpmap:", pos)) != std::string::npos)
    {
        size_t end = sdp.find_first_of("\r\n", pos);
        std::string line = sdp.substr(pos + 9, end == std::string::npos ? std::string::npos
                                                                        : end - pos - 9);
        int pt = 0;
        char name[32] = {0};
        if (std::sscanf(line.c_str(), "%d %31[^/]", &pt, name) == 2
            && std::strncmp(name, "H264", 4) == 0)
            return pt;
        if (end == std::string::npos) break;
        pos = end;
    }
    return 0;
}

// 只做指针交换, 状态切换放到 Teardown() 的锁外做
GstElement *DetachLocked(Session &s, GstElement **out_appsrc, GstElement **out_webrtc)
{
    s.playing.store(false);
    s.sent_key.store(false);
    GstElement *p = s.pipeline;
    s.pipeline = nullptr;
    // gst_bin_get_by_name 返回的是"新增引用", 必须在拆除时归还;
    // 否则管道永远无法 finalize, webrtcbin/libnice 的 ICE 监听 socket 会一直泄漏
    // (长时间推流后 fd 耗尽, 进程以 SIGTRAP/EMFILE 退出)。
    if (out_appsrc) *out_appsrc = s.appsrc;
    if (out_webrtc) *out_webrtc = s.webrtc;
    s.appsrc = nullptr;
    s.webrtc = nullptr;
    s.candidates.clear();
    s.gathering_done.store(false);
    return p;
}

void Teardown(Session &s)
{
    GstElement *p = nullptr;
    GstElement *appsrc = nullptr;
    GstElement *webrtc = nullptr;
    {
        std::lock_guard<std::mutex> lk(s.mu);
        p = DetachLocked(s, &appsrc, &webrtc);
    }
    if (p)
    {
        std::lock_guard<std::mutex> g(g_gst_mu);
        gst_element_set_state(p, GST_STATE_NULL);
    }
    if (appsrc) gst_object_unref(appsrc);
    if (webrtc) gst_object_unref(webrtc);
    if (p) gst_object_unref(p);
}

void FinishNegotiation(Session &s, bool ok, const std::string &err)
{
    s.negotiating.store(false);
    {
        std::lock_guard<std::mutex> lk(s.neg_mu);
        s.negotiate_ok.store(ok);
        s.neg_error = err;
    }
    s.negotiated.store(true);
    s.neg_cv.notify_all();
}

// 候选过滤: 只保留"平台可达网段的 IPv4 UDP 主机候选"。
// 大脑板有多个网口(有线、树莓派 USB 网卡 169.254、docker 172.17、多个 IPv6 隧道),
// 不过滤时 answer 会被三十多条不可达候选塞满, 浏览器逐个试探会拖慢甚至选错路径。
// 注意: 早期实现用"连续找 5 个空格"取地址, 实际会多跳一个字段取到端口号,
// 过滤形同虚设 —— 这里改用 sscanf 严格按字段解析。
bool UsefulCandidate(const char *cand)
{
    if (!cand) return false;
    // candidate:<foundation> <component> <transport> <priority> <address> <port> typ ...
    unsigned comp = 0, prio = 0;
    char transport[16] = {0};
    char addr[64] = {0};
    int port = 0;
    if (std::sscanf(cand, "candidate:%*s %u %15s %u %63s %d",
                    &comp, transport, &prio, addr, &port) != 5)
        return false;
    if (std::strcmp(transport, "UDP") != 0 && std::strcmp(transport, "udp") != 0)
        return false;                                                // 局域网不需要 ICE-TCP
    if (!addr[0] || std::strchr(addr, ':')) return false;            // IPv6
    if (std::strncmp(addr, "127.", 4) == 0) return false;            // loopback
    if (std::strncmp(addr, "169.254.", 8) == 0) return false;        // USB 网卡链路本地
    if (std::strncmp(addr, "172.17.", 7) == 0
        || std::strncmp(addr, "172.18.", 7) == 0
        || std::strncmp(addr, "172.19.", 7) == 0) return false;      // docker 网桥
    for (const char *q = addr; *q; ++q)
        if (!((*q >= '0' && *q <= '9') || *q == '.')) return false;   // 只留 IPv4 字面量
    return true;
}

void OnIceCandidate(GstElement *, guint, gchar *cand, gpointer data)
{
    Session *s = SessionFromGen(data);
    if (!s || !cand) return;
    if (!UsefulCandidate(cand)) return;
    std::lock_guard<std::mutex> lk(s->mu);
    if (s->candidates.size() < 8) s->candidates.emplace_back(cand);
}

void OnGatheringState(GObject *obj, GParamSpec *, gpointer data)
{
    Session *s = SessionFromGen(data);
    if (!s) return;
    gint state = GST_WEBRTC_ICE_GATHERING_STATE_NEW;
    g_object_get(obj, "ice-gathering-state", &state, nullptr);
    if (state == GST_WEBRTC_ICE_GATHERING_STATE_COMPLETE)
        s->gathering_done.store(true);
}

void OnLocalSet(GstPromise *promise, gpointer data)
{
    gst_promise_wait(promise);
    gst_promise_unref(promise);
    Session *s = SessionFromGen(data);
    if (!s) return;                        // 旧会话迟到的回调, 直接丢弃
    GstElement *pipeline = nullptr;
    bool current = false;
    {
        std::lock_guard<std::mutex> lk(s->mu);
        pipeline = s->pipeline;
        current = (pipeline != nullptr && pipeline == s->pipeline);
        if (pipeline) gst_object_ref(pipeline);   // 防止并发 Teardown 把对象销毁
    }
    if (!pipeline)
    {
        FinishNegotiation(*s, false, "会话已关闭");
        return;
    }
    // 本地描述就绪后开播: 之后编码器来的帧才会真正发出去。
    // 编码器一直在跑, 此刻手上大概率是 P 帧, 直接发浏览器要等下一个 IDR,
    // 所以重新请求关键帧并丢弃到 IDR 之前的帧。
    s->sent_key.store(false);
    s->last_push_ms.store(NowMs());
    s->last_idr_ms.store(0);
    if (s->key_hook) s->key_hook();
    if (current)
    {
        std::lock_guard<std::mutex> gst(g_gst_mu);
        gst_element_set_state(pipeline, GST_STATE_PLAYING);
    }
    gst_object_unref(pipeline);
    s->playing.store(true);
    FinishNegotiation(*s, true, std::string());
}

void OnAnswerCreated(GstPromise *promise, gpointer data)
{
    const GstPromiseResult res = gst_promise_wait(promise);
    const GstStructure *reply = gst_promise_get_reply(promise);
    GstWebRTCSessionDescription *answer = nullptr;
    if (res == GST_PROMISE_RESULT_REPLIED && reply)
        gst_structure_get(reply, "answer", GST_TYPE_WEBRTC_SESSION_DESCRIPTION, &answer, nullptr);
    gst_promise_unref(promise);
    Session *s = SessionFromGen(data);
    if (!s)
    {
        if (answer) gst_webrtc_session_description_free(answer);
        return;
    }
    if (!answer)
    {
        std::fprintf(stderr, "[webrtc:%s] create-answer 失败 res=%d\n", s->id, int(res));
        FinishNegotiation(*s, false, "create-answer 失败");
        return;
    }
    {
        std::lock_guard<std::mutex> lk(s->mu);
        gchar *text = gst_sdp_message_as_text(answer->sdp);
        s->answer_sdp = text ? text : "";
        if (text) g_free(text);
        if (!s->webrtc)
        {
            gst_webrtc_session_description_free(answer);
            FinishNegotiation(*s, false, "会话已关闭");
            return;
        }
        GstPromise *p = gst_promise_new_with_change_func(OnLocalSet, data, nullptr);
        g_signal_emit_by_name(s->webrtc, "set-local-description", answer, p);
    }
    gst_webrtc_session_description_free(answer);
}

void OnRemoteSet(GstPromise *promise, gpointer data)
{
    gst_promise_wait(promise);
    gst_promise_unref(promise);
    Session *s = SessionFromGen(data);
    if (!s) return;
    std::lock_guard<std::mutex> lk(s->mu);
    if (!s->webrtc)
    {
        FinishNegotiation(*s, false, "会话已关闭");
        return;
    }
    GstPromise *p = gst_promise_new_with_change_func(OnAnswerCreated, data, nullptr);
    g_signal_emit_by_name(s->webrtc, "create-answer", nullptr, p);
}

gboolean StartNegotiate(gpointer data)
{
    Session *s = SessionFromGen(data);
    if (!s) return G_SOURCE_REMOVE;
    GstElement *webrtc = nullptr;
    std::string sdp;
    {
        std::lock_guard<std::mutex> lk(s->mu);
        webrtc = s->webrtc;
        sdp = s->offer_text;
    }
    if (!webrtc) return G_SOURCE_REMOVE;
    GstSDPMessage *msg = nullptr;
    if (gst_sdp_message_new_from_text(sdp.c_str(), &msg) != GST_SDP_OK || !msg)
    {
        FinishNegotiation(*s, false, "offer SDP 解析失败");
        return G_SOURCE_REMOVE;
    }
    GstWebRTCSessionDescription *offer =
        gst_webrtc_session_description_new(GST_WEBRTC_SDP_TYPE_OFFER, msg);
    GstPromise *p = gst_promise_new_with_change_func(OnRemoteSet, data, nullptr);
    g_signal_emit_by_name(webrtc, "set-remote-description", offer, p);
    gst_webrtc_session_description_free(offer);
    return G_SOURCE_REMOVE;
}

// 看门狗: 起播后 8 秒没有 IDR 就向对应编码器要一个关键帧;
// 每 5 秒打一行每路推送统计, 下次出问题能看出是编码器停了还是只有 P 帧。
void WatchdogLoop()
{
    int64_t last_req[kMaxStreams] = {0};
    int64_t last_log[kMaxStreams] = {0};
    while (g_watch_run.load())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        if (!g_watch_run.load()) break;
        const int64_t now = NowMs();
        for (int i = 0; i < kMaxStreams; ++i)
        {
            Session &s = g_sessions[i];
            if (!s.playing.load()) continue;
            const int64_t idr = s.last_idr_ms.load();
            if (now - idr > 8000 && now - last_req[i] > 5000)
            {
                last_req[i] = now;
                if (s.key_hook) s.key_hook();
                std::fprintf(stderr, "[webrtc:%s] 看门狗: 8s 无 IDR, 请求关键帧\n", s.id);
                std::fflush(stderr);
            }
            if (now - last_log[i] > 5000)
            {
                last_log[i] = now;
                const int pushes = s.push_cnt.exchange(0);
                const int idrs = s.idr_cnt.exchange(0);
                std::fprintf(stderr, "[webrtc:%s] push %d fps, idr %d/5s, playing=%d\n",
                             s.id, pushes / 5, idrs, s.playing.load() ? 1 : 0);
                std::fflush(stderr);
            }
        }
    }
}

}  // namespace

bool Start(std::string *error)
{
    if (g_started) return true;
    if (!gst_init_check(nullptr, nullptr, nullptr))
    {
        if (error) *error = "gst_init 失败";
        return false;
    }
    for (int i = 0; i < kMaxStreams; ++i)
    {
        g_sessions[i].idx = i;
        g_sessions[i].id = kStreamIds[i];
    }
    g_loop = g_main_loop_new(nullptr, FALSE);
    if (!g_loop)
    {
        if (error) *error = "GMainLoop 创建失败";
        return false;
    }
    g_loop_thread = std::thread([] {
        g_main_loop_run(g_loop);
    });
    g_watch_run.store(true);
    g_watch_thread = std::thread(WatchdogLoop);
    g_started = true;
    // 进程退出时主程序不会调用 Stop(), std::thread 静态对象析构会直接 abort
    // (systemd 里表现为 status=134); 这里注册 atexit 先把线程 join 掉。
    std::atexit([] { Stop(); });
    std::printf("[webrtc] gstreamer ready (multi-session: color/ir1/ir2)\n");
    std::fflush(stdout);
    return true;
}

void Stop()
{
    g_watch_run.store(false);
    for (int i = 0; i < kMaxStreams; ++i)
    {
        Session &s = g_sessions[i];
        s.gen.fetch_add(1);               // 作废在途协商的回调
        s.playing.store(false);
        std::unique_lock<std::timed_mutex> lk(s.sess_mu, std::defer_lock);
        if (lk.try_lock()) Teardown(s);
    }
    if (g_watch_thread.joinable()) g_watch_thread.join();
    if (g_loop)
    {
        g_main_loop_quit(g_loop);
        if (g_loop_thread.joinable()) g_loop_thread.join();
        g_main_loop_unref(g_loop);
        g_loop = nullptr;
    }
    g_started = false;
}

void SetVideoConfig(const std::string &stream, int width, int height, int fps)
{
    Session *s = FindSession(stream);
    if (!s) return;
    s->w = width > 0 ? width : s->w;
    s->h = height > 0 ? height : s->h;
    s->fps = fps > 0 ? fps : s->fps;
}

void SetKeyframeHook(const std::string &stream, std::function<void()> fn)
{
    Session *s = FindSession(stream);
    if (!s) return;
    s->key_hook = std::move(fn);
}

void Push(const std::string &stream, const uint8_t *data, size_t len, bool keyframe)
{
    Session *s = FindSession(stream);
    if (!s) return;
    if (!s->playing.load(std::memory_order_relaxed)) return;
    if (!data || len == 0) return;
    if (!s->sent_key.load(std::memory_order_relaxed))
    {
        if (!keyframe) return;                      // 首个关键帧之前的 P 帧丢弃
        s->sent_key.store(true, std::memory_order_relaxed);
    }
    std::lock_guard<std::mutex> lk(s->mu);
    if (!s->appsrc || !s->playing.load(std::memory_order_relaxed)) return;
    GstBuffer *buf = gst_buffer_new_allocate(nullptr, len, nullptr);
    if (!buf) return;
    gst_buffer_fill(buf, 0, data, len);
    GstFlowReturn ret = GST_FLOW_OK;
    g_signal_emit_by_name(s->appsrc, "push-buffer", buf, &ret);
    gst_buffer_unref(buf);
    if (ret != GST_FLOW_OK)
    {
        // 拆除期间会返回 FLUSHING, 本帧丢掉即可; 新会话会重新等 IDR
        static int64_t last_err = 0;
        const int64_t now = NowMs();
        if (now - last_err > 2000)
        {
            last_err = now;
            std::fprintf(stderr, "[webrtc:%s] push-buffer 返回 %d\n", s->id, int(ret));
            std::fflush(stderr);
        }
        return;
    }
    s->last_push_ms.store(NowMs());
    s->push_cnt.fetch_add(1);
    if (keyframe)
    {
        s->last_idr_ms.store(NowMs());
        s->idr_cnt.fetch_add(1);
    }
}

bool Negotiate(const std::string &stream, const std::string &offer_sdp,
               const std::string &offer_type, const std::string &token,
               Answer *out, std::string *error, int timeout_ms)
{
    if (!g_started)
    {
        if (error) *error = "WebRTC 未初始化";
        return false;
    }
    Session *s = FindSession(stream);
    if (!s)
    {
        if (error) *error = "未知视频通道: " + stream;
        return false;
    }
    if (out) *out = Answer();
    if (offer_sdp.empty())
    {
        if (error) *error = "offer 为空";
        return false;
    }
    int pt = FindH264Payload(offer_sdp);
    if (pt < 96 || pt > 127) pt = 102;

    // 同一路会话串行化; 不同通道互不阻塞(三路可并行协商)。
    std::unique_lock<std::timed_mutex> session(s->sess_mu, std::defer_lock);
    if (!session.try_lock_for(std::chrono::milliseconds(timeout_ms)))
    {
        if (error) *error = stream + " 上一路 webrtc 会话尚未结束";
        return false;
    }
    const uint64_t gen = s->gen.fetch_add(1) + 1;
    const gpointer cb = GSIZE_TO_POINTER(static_cast<gsize>((gen << 8) | gsize(s->idx)));
    s->negotiating.store(true);

    Teardown(*s);                          // 先拆旧管道(状态切换在锁外做)

    char desc[768];
    std::snprintf(desc, sizeof desc,
                  "appsrc name=src is-live=true format=time do-timestamp=true "
                  "caps=video/x-h264,stream-format=byte-stream,alignment=au,width=%d,height=%d,"
                  "framerate=%d/1 "
                  "! h264parse config-interval=-1 "
                  "! rtph264pay config-interval=-1 pt=%d mtu=1200 "
                  "! application/x-rtp,media=video,encoding-name=H264,payload=%d,clock-rate=90000 "
                  "! webrtcbin name=webrtc bundle-policy=max-bundle latency=0",
                  s->w, s->h, s->fps, pt, pt);

    {
        std::lock_guard<std::mutex> lk(s->mu);
        std::lock_guard<std::mutex> gst(g_gst_mu);
        GError *gerr = nullptr;
        GstElement *pipeline = gst_parse_launch(desc, &gerr);
        if (!pipeline)
        {
            if (error) *error = gerr ? gerr->message : "GStreamer 管道创建失败";
            if (gerr) g_error_free(gerr);
            s->negotiating.store(false);
            return false;
        }
        GstElement *appsrc = gst_bin_get_by_name(GST_BIN(pipeline), "src");
        GstElement *webrtc = gst_bin_get_by_name(GST_BIN(pipeline), "webrtc");
        if (!appsrc || !webrtc)
        {
            if (appsrc) gst_object_unref(appsrc);
            if (webrtc) gst_object_unref(webrtc);
            gst_object_unref(pipeline);
            if (error) *error = "GStreamer 元素缺失(appsrc/webrtcbin)";
            s->negotiating.store(false);
            return false;
        }
        g_object_set(appsrc, "stream-type", 0, "format", GST_FORMAT_TIME,
                     "is-live", TRUE, "block", FALSE, "leaky-type", 1,
                     "max-bytes", guint64(8) * 1024 * 1024, nullptr);
        g_object_set(webrtc, "latency", 0, nullptr);
        // 丢包重传: 大分辨率 IDR 分片多, 缺一片整帧就废; 属性存在才开
        // (不同 GStreamer 版本命名为 do-nack / do-retransmission, 缺失时不能写进管道描述,
        //  否则 gst_parse_launch 直接失败)。
        GObjectClass *wcls = G_OBJECT_GET_CLASS(webrtc);
        if (g_object_class_find_property(wcls, "do-nack"))
            g_object_set(webrtc, "do-nack", TRUE, nullptr);
        else if (g_object_class_find_property(wcls, "do-retransmission"))
            g_object_set(webrtc, "do-retransmission", TRUE, nullptr);
        g_signal_connect(webrtc, "on-ice-candidate", G_CALLBACK(OnIceCandidate), cb);
        g_signal_connect(webrtc, "notify::ice-gathering-state",
                         G_CALLBACK(OnGatheringState), cb);
        s->pipeline = pipeline;
        gst_element_set_state(pipeline, GST_STATE_PLAYING);   // webrtcbin 需媒体运行才能出 answer
        s->appsrc = appsrc;
        s->webrtc = webrtc;
        s->offer_text = offer_sdp;
        s->token = token;
        s->answer_sdp.clear();
        s->neg_error.clear();
        s->negotiated.store(false);
        s->negotiate_ok.store(false);
        s->gathering_done.store(false);
    }

    s->sent_key.store(false);
    s->last_push_ms.store(NowMs());
    s->last_idr_ms.store(0);
    if (s->key_hook) s->key_hook();        // 立刻让编码器产出一个 IDR
    g_main_context_invoke(nullptr, StartNegotiate, cb);

    {
        std::unique_lock<std::mutex> lk(s->neg_mu);
        s->neg_cv.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                           [s] { return s->negotiated.load(); });
    }
    if (!s->negotiated.load())
    {
        s->negotiating.store(false);
        if (error) *error = stream + " WebRTC 协商超时";
        Teardown(*s);                      // 释放半成品管道, 免得拖死下一次协商
        return false;
    }
    if (!s->negotiate_ok.load())
    {
        s->negotiating.store(false);
        if (error) *error = s->neg_error.empty() ? "WebRTC 协商失败" : s->neg_error;
        Teardown(*s);
        return false;
    }
    // 局域网只需要 host 候选: 拿到 2 个候选且已过 300ms 就返回, 不必死等 2s 超时
    int waited = 0;
    while (waited < 1500)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        waited += 20;
        if (s->gathering_done.load()) break;
        size_t have = 0;
        {
            std::lock_guard<std::mutex> lk(s->mu);
            have = s->candidates.size();
        }
        if (have >= 2 && waited >= 300) break;
    }
    s->negotiating.store(false);

    if (out)
    {
        std::lock_guard<std::mutex> lk(s->mu);
        out->sdp = s->answer_sdp;
        out->type = "answer";
        out->candidates = s->candidates;
    }
    (void)offer_type;
    std::printf("[webrtc:%s] answer ready, candidates=%zu\n",
                s->id, out ? out->candidates.size() : 0);
    std::fflush(stdout);
    return true;
}

void CloseSession(const std::string &stream, const std::string &token)
{
    Session *s = FindSession(stream);
    if (!s) return;
    {
        // 旧页面卸载时发来的 close 不能拆掉新页面刚建立的会话
        std::lock_guard<std::mutex> lk(s->mu);
        if (!token.empty() && token != s->token) return;
    }
    s->gen.fetch_add(1);                   // 让在途协商的回调作废
    s->playing.store(false);
    std::unique_lock<std::timed_mutex> session(s->sess_mu, std::defer_lock);
    // 有协商在跑时不阻塞调用方(平台侧 6 秒就超时):
    // gen 已经让它的回调失效, 协商超时后会自行拆除管道。
    if (session.try_lock()) Teardown(*s);
}

void CloseAll()
{
    for (int i = 0; i < kMaxStreams; ++i)
        CloseSession(kStreamIds[i]);
}

bool Active(const std::string &stream)
{
    Session *s = FindSession(stream);
    return s ? s->playing.load() : false;
}

bool Wanted(const std::string &stream)
{
    Session *s = FindSession(stream);
    if (!s) return false;
    return s->playing.load() || s->negotiating.load();
}

}  // namespace webrtc_stream
