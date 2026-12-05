// WHIP 推流输出(跨网段预览): H.264 Annex-B -> appsrc -> h264parse -> rtph264pay
//   -> webrtcbin(sendonly) --WHIP/HTTP--> 平台 MediaMTX
//
// 与 webrtc_stream 的 answerer 模式相反: 本模块主动 create-offer, 把候选内联在
// SDP 里一次 POST 给平台(非 trickle), 收到 answer 后即可发流。失败按 2/5/10 秒
// 退避重连, ICE 断开也会自动重建。
//
// 依赖 webrtc_stream::Start() 的 GStreamer 主循环(同进程, 共用默认主上下文)。
#include "whip_stream.hpp"

#include "webrtc_stream.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <gst/sdp/sdp.h>
#include <gst/webrtc/webrtc.h>

namespace whip_stream
{
namespace
{

constexpr int kMaxStreams = 3;
const char *kStreamIds[kMaxStreams] = {"color", "ir1", "ir2"};
constexpr int kPayloadType = 96;

int64_t NowMs()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// ------------------------------------------------------------------ HTTP
struct Url
{
    std::string host;
    std::string port = "80";
    std::string path = "/";
};

struct HttpResponse
{
    int status = 0;
    std::map<std::string, std::string> headers;   // 小写键
    std::string body;
};

std::string Trim(const std::string &text)
{
    size_t b = text.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return std::string();
    size_t e = text.find_last_not_of(" \t\r\n");
    return text.substr(b, e - b + 1);
}

bool ParseHttpUrl(const std::string &raw, Url *out, std::string *error)
{
    const std::string prefix = "http://";
    if (raw.size() <= prefix.size() || raw.compare(0, prefix.size(), prefix) != 0)
    {
        if (error) *error = "WHIP 地址必须是 http:// 地址";
        return false;
    }
    const std::string rest = raw.substr(prefix.size());
    const size_t slash = rest.find('/');
    const std::string authority = slash == std::string::npos ? rest : rest.substr(0, slash);
    out->path = slash == std::string::npos ? "/" : rest.substr(slash);
    const size_t colon = authority.find(':');
    if (colon == std::string::npos)
    {
        out->host = authority;
        out->port = "80";
    }
    else
    {
        out->host = authority.substr(0, colon);
        out->port = authority.substr(colon + 1);
    }
    if (out->host.empty() || out->port.empty())
    {
        if (error) *error = "WHIP 地址不完整";
        return false;
    }
    return true;
}

std::string BaseOf(const std::string &raw)
{
    const size_t pos = raw.find('/', 7);   // 跳过 http://
    return pos == std::string::npos ? raw : raw.substr(0, pos);
}

std::string ResolveLocation(const std::string &base, const std::string &location)
{
    if (location.empty()) return std::string();
    if (location.compare(0, 7, "http://") == 0) return location;
    if (location[0] == '/') return base + location;
    return base + "/" + location;
}

bool SendAll(int fd, const std::string &data)
{
    size_t off = 0;
    while (off < data.size())
    {
        const ssize_t n = ::send(fd, data.data() + off, data.size() - off, MSG_NOSIGNAL);
        if (n <= 0) return false;
        off += size_t(n);
    }
    return true;
}

bool HttpOnce(const std::string &method, const std::string &raw_url,
              const std::string &body, const std::string &token,
              int timeout_ms, HttpResponse *out, std::string *error)
{
    Url url;
    if (!ParseHttpUrl(raw_url, &url, error)) return false;

    int fd = -1;
    {
        // 建立 TCP 连接(逐个地址尝试, 连接超时 2s)
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        addrinfo *res = nullptr;
        if (getaddrinfo(url.host.c_str(), url.port.c_str(), &hints, &res) != 0 || !res)
        {
            if (error) *error = "解析 WHIP 地址失败: " + url.host;
            return false;
        }
        for (addrinfo *ai = res; ai != nullptr; ai = ai->ai_next)
        {
            int sock = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
            if (sock < 0) continue;
            const int flags = fcntl(sock, F_GETFL, 0);
            fcntl(sock, F_SETFL, flags | O_NONBLOCK);
            int rc = ::connect(sock, ai->ai_addr, ai->ai_addrlen);
            if (rc != 0 && errno != EINPROGRESS)
            {
                ::close(sock);
                continue;
            }
            if (rc != 0)
            {
                pollfd pfd{sock, POLLOUT, 0};
                if (::poll(&pfd, 1, 2000) <= 0)
                {
                    ::close(sock);
                    continue;
                }
                int so_err = 0;
                socklen_t len = sizeof(so_err);
                if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &len) != 0
                    || so_err != 0)
                {
                    ::close(sock);
                    continue;
                }
            }
            fcntl(sock, F_SETFL, flags);
            timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
            ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
            ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
            int nodelay = 1;
            ::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof nodelay);
            fd = sock;
            break;
        }
        freeaddrinfo(res);
    }
    if (fd < 0)
    {
        if (error) *error = "连接平台 WHIP 入口失败";
        return false;
    }

    std::string req = method + " " + url.path + " HTTP/1.1\r\n";
    req += "Host: " + url.host + ":" + url.port + "\r\n";
    req += "Accept: application/sdp\r\n";
    if (!token.empty()) req += "X-Robot-Token: " + token + "\r\n";
    if (method == "POST")
    {
        req += "Content-Type: application/sdp\r\n";
        req += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    }
    else
    {
        req += "Content-Length: 0\r\n";
    }
    req += "Connection: close\r\n\r\n";
    if (method == "POST") req += body;

    bool ok = SendAll(fd, req);
    std::string raw;
    if (ok)
    {
        char buf[8192];
        size_t header_end = std::string::npos;
        long content_len = -1;
        while (raw.size() < 4u * 1024u * 1024u)
        {
            const ssize_t n = ::recv(fd, buf, sizeof buf, 0);
            if (n <= 0) break;
            raw.append(buf, size_t(n));
            if (header_end == std::string::npos)
            {
                header_end = raw.find("\r\n\r\n");
                if (header_end != std::string::npos)
                {
                    size_t pos = raw.find("\r\n");
                    while (pos != std::string::npos && pos + 2 < header_end)
                    {
                        const size_t next = raw.find("\r\n", pos + 2);
                        const size_t end = next == std::string::npos ? header_end : next;
                        const std::string line = raw.substr(pos + 2, end - pos - 2);
                        const size_t colon = line.find(':');
                        if (colon != std::string::npos)
                        {
                            std::string key = Trim(line.substr(0, colon));
                            std::transform(key.begin(), key.end(), key.begin(),
                                           [](unsigned char c) { return char(std::tolower(c)); });
                            out->headers[key] = Trim(line.substr(colon + 1));
                        }
                        if (end == header_end) break;
                        pos = next;
                    }
                    auto it = out->headers.find("content-length");
                    if (it != out->headers.end())
                    {
                        content_len = std::strtol(it->second.c_str(), nullptr, 10);
                    }
                }
            }
            if (header_end != std::string::npos && content_len >= 0
                && raw.size() >= header_end + 4 + size_t(content_len))
                break;
        }
        ok = header_end != std::string::npos;
        if (ok)
        {
            const size_t sp = raw.find(' ');
            out->status = sp == std::string::npos ? 0 : std::atoi(raw.c_str() + sp + 1);
            out->body = raw.substr(header_end + 4);
        }
    }
    ::close(fd);
    if (!ok)
    {
        if (error) *error = "WHIP 请求失败(平台未返回完整响应)";
        return false;
    }
    return true;
}

// ------------------------------------------------------------------ 会话
struct Session
{
    const char *id = "color";
    int idx = 0;
    int w = 1088;
    int h = 1920;
    int fps = 30;
    std::function<void()> key_hook;

    std::mutex ctl_mu;   // 串行化 Open/Close
    std::mutex mu;       // 保护 pipeline/appsrc/webrtc/url/token/location
    GstElement *pipeline = nullptr;
    GstElement *appsrc = nullptr;
    GstElement *webrtc = nullptr;
    std::string url;
    std::string token;
    std::string location;

    std::atomic<bool> run{false};
    std::atomic<bool> playing{false};
    std::atomic<bool> sent_key{false};
    std::atomic<bool> ice_failed{false};
    std::atomic<int> push_cnt{0};

    std::thread worker;
    std::mutex cv_mu;
    std::condition_variable cv;
};

Session g_sessions[kMaxStreams];
bool g_started = false;

Session *FindSession(const std::string &id)
{
    for (int i = 0; i < kMaxStreams; ++i)
        if (id == kStreamIds[i]) return &g_sessions[i];
    return nullptr;
}

void OnIceState(GObject *obj, GParamSpec *, gpointer data)
{
    Session *s = static_cast<Session *>(data);
    if (!s) return;
    gint state = GST_WEBRTC_ICE_CONNECTION_STATE_NEW;
    g_object_get(obj, "ice-connection-state", &state, nullptr);
    if (state == GST_WEBRTC_ICE_CONNECTION_STATE_FAILED
        || state == GST_WEBRTC_ICE_CONNECTION_STATE_CLOSED)
    {
        s->ice_failed.store(true);
        s->cv.notify_all();
    }
}

gboolean OnBusMessage(GstBus *, GstMessage *msg, gpointer data)
{
    Session *s = static_cast<Session *>(data);
    const char *id = s ? s->id : "?";
    if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR)
    {
        GError *err = nullptr;
        gchar *dbg = nullptr;
        gst_message_parse_error(msg, &err, &dbg);
        std::fprintf(stderr, "[whip:%s] GST ERROR: %s (%s)\n", id,
                     err ? err->message : "?", dbg ? dbg : "");
        std::fflush(stderr);
        if (err) g_error_free(err);
        if (dbg) g_free(dbg);
    }
    else if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_WARNING)
    {
        GError *err = nullptr;
        gchar *dbg = nullptr;
        gst_message_parse_warning(msg, &err, &dbg);
        std::fprintf(stderr, "[whip:%s] GST WARN: %s (%s)\n", id,
                     err ? err->message : "?", dbg ? dbg : "");
        std::fflush(stderr);
        if (err) g_error_free(err);
        if (dbg) g_free(dbg);
    }
    return TRUE;
}

void Teardown(Session &s)
{
    GstElement *pipe = nullptr;
    GstElement *appsrc = nullptr;
    GstElement *webrtc = nullptr;
    {
        std::lock_guard<std::mutex> lk(s.mu);
        s.playing.store(false);
        s.sent_key.store(false);
        pipe = s.pipeline;
        appsrc = s.appsrc;
        webrtc = s.webrtc;
        s.pipeline = nullptr;
        s.appsrc = nullptr;
        s.webrtc = nullptr;
    }
    if (pipe)
    {
        gst_element_set_state(pipe, GST_STATE_NULL);
        gst_object_unref(pipe);
    }
    if (appsrc) gst_object_unref(appsrc);
    if (webrtc) gst_object_unref(webrtc);
}

void SetSendOnly(GstElement *webrtc)
{
    if (g_signal_lookup("get-transceiver", G_OBJECT_TYPE(webrtc)) == 0) return;
    GstWebRTCRTPTransceiver *trans = nullptr;
    g_signal_emit_by_name(webrtc, "get-transceiver", 0, &trans);
    if (!trans) return;
    if (g_object_class_find_property(G_OBJECT_GET_CLASS(trans), "direction"))
    {
        // 1.20+ 才有 direction 属性; 老版本保持默认 sendrecv, MediaMTX 同样接受
        g_object_set(trans, "direction", GST_WEBRTC_RTP_TRANSCEIVER_DIRECTION_SENDONLY,
                     nullptr);
    }
    gst_object_unref(trans);
}

bool BuildPipeline(Session &s, std::string *error)
{
    char desc[768];
    std::snprintf(desc, sizeof desc,
                  "appsrc name=src is-live=true format=time do-timestamp=true "
                  "caps=video/x-h264,stream-format=byte-stream,alignment=au,width=%d,height=%d,"
                  "framerate=%d/1 "
                  "! h264parse config-interval=-1 "
                  "! rtph264pay name=pay config-interval=-1 pt=%d mtu=1200 "
                  "! application/x-rtp,media=video,encoding-name=H264,payload=%d,clock-rate=90000 "
                  "! webrtcbin name=webrtc bundle-policy=max-bundle latency=0",
                  s.w, s.h, s.fps, kPayloadType, kPayloadType);
    GError *gerr = nullptr;
    GstElement *pipe = gst_parse_launch(desc, &gerr);
    if (!pipe)
    {
        if (error) *error = gerr ? gerr->message : "GStreamer 管道创建失败";
        if (gerr) g_error_free(gerr);
        return false;
    }
    GstElement *appsrc = gst_bin_get_by_name(GST_BIN(pipe), "src");
    GstElement *pay = gst_bin_get_by_name(GST_BIN(pipe), "pay");
    GstElement *webrtc = gst_bin_get_by_name(GST_BIN(pipe), "webrtc");
    if (!appsrc || !pay || !webrtc)
    {
        if (error) *error = "GStreamer 元素缺失(appsrc/rtph264pay/webrtcbin)";
        if (appsrc) gst_object_unref(appsrc);
        if (pay) gst_object_unref(pay);
        if (webrtc) gst_object_unref(webrtc);
        gst_object_unref(pipe);
        return false;
    }
    g_object_set(appsrc,
                 "stream-type", 0, "format", GST_FORMAT_TIME, "is-live", TRUE,
                 "block", FALSE, "leaky-type", 1,
                 "max-bytes", guint64(8) * 1024 * 1024, nullptr);
    g_object_set(webrtc, "latency", 0u, nullptr);
    GObjectClass *wcls = G_OBJECT_GET_CLASS(webrtc);
    if (g_object_class_find_property(wcls, "do-nack"))
        g_object_set(webrtc, "do-nack", TRUE, nullptr);
    else if (g_object_class_find_property(wcls, "do-retransmission"))
        g_object_set(webrtc, "do-retransmission", TRUE, nullptr);
    SetSendOnly(webrtc);
    g_signal_connect(webrtc, "notify::ice-connection-state", G_CALLBACK(OnIceState), &s);

    GstBus *bus = gst_element_get_bus(pipe);
    gst_bus_add_watch(bus, OnBusMessage, &s);
    gst_object_unref(bus);
    gst_object_unref(pay);

    {
        std::lock_guard<std::mutex> lk(s.mu);
        s.pipeline = pipe;
        s.appsrc = appsrc;
        s.webrtc = webrtc;
    }
    if (gst_element_set_state(pipe, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE)
    {
        if (error) *error = "GStreamer 管道启动失败";
        Teardown(s);
        return false;
    }
    return true;
}

GstElement *RefWebrtc(Session &s)
{
    std::lock_guard<std::mutex> lk(s.mu);
    if (!s.webrtc) return nullptr;
    gst_object_ref(s.webrtc);
    return s.webrtc;
}

bool CreateOffer(Session &s, std::string *offer_sdp, std::string *error)
{
    GstElement *webrtc = RefWebrtc(s);
    if (!webrtc)
    {
        if (error) *error = "推流管道已拆除";
        return false;
    }
    GstPromise *promise = gst_promise_new();
    g_signal_emit_by_name(webrtc, "create-offer", nullptr, promise);
    const GstPromiseResult res = gst_promise_wait(promise);
    const GstStructure *reply = gst_promise_get_reply(promise);
    GstWebRTCSessionDescription *offer = nullptr;
    if (res == GST_PROMISE_RESULT_REPLIED && reply)
        gst_structure_get(reply, "offer", GST_TYPE_WEBRTC_SESSION_DESCRIPTION, &offer, nullptr);
    gst_promise_unref(promise);
    if (!offer)
    {
        gst_object_unref(webrtc);
        if (error) *error = "create-offer 失败";
        return false;
    }

    GstPromise *local = gst_promise_new();
    g_signal_emit_by_name(webrtc, "set-local-description", offer, local);
    gst_promise_wait(local);
    gst_promise_unref(local);
    gst_webrtc_session_description_free(offer);

    // 等 ICE 收集完成, 非 trickle 的 SDP 才能带上可用候选
    for (int i = 0; i < 40 && s.run.load(); ++i)
    {
        gint state = GST_WEBRTC_ICE_GATHERING_STATE_NEW;
        g_object_get(webrtc, "ice-gathering-state", &state, nullptr);
        if (state == GST_WEBRTC_ICE_GATHERING_STATE_COMPLETE) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    GstWebRTCSessionDescription *desc = nullptr;
    g_object_get(webrtc, "local-description", &desc, nullptr);
    gst_object_unref(webrtc);
    if (!desc)
    {
        if (error) *error = "本地 SDP 生成失败";
        return false;
    }
    gchar *text = gst_sdp_message_as_text(desc->sdp);
    *offer_sdp = text ? text : "";
    if (text) g_free(text);
    gst_webrtc_session_description_free(desc);
    if (offer_sdp->empty())
    {
        if (error) *error = "本地 SDP 为空";
        return false;
    }
    return true;
}

bool ApplyAnswer(Session &s, const std::string &sdp, std::string *error)
{
    GstSDPMessage *msg = nullptr;
    if (gst_sdp_message_new_from_text(sdp.c_str(), &msg) != GST_SDP_OK || !msg)
    {
        if (error) *error = "answer SDP 解析失败";
        return false;
    }
    GstWebRTCSessionDescription *answer =
        gst_webrtc_session_description_new(GST_WEBRTC_SDP_TYPE_ANSWER, msg);
    GstElement *webrtc = RefWebrtc(s);
    if (!webrtc)
    {
        gst_webrtc_session_description_free(answer);
        if (error) *error = "推流管道已拆除";
        return false;
    }
    GstPromise *promise = gst_promise_new();
    g_signal_emit_by_name(webrtc, "set-remote-description", answer, promise);
    gst_promise_wait(promise);
    gst_promise_unref(promise);
    gst_webrtc_session_description_free(answer);
    gst_object_unref(webrtc);
    return true;
}

bool ConnectOnce(Session &s, std::string *error)
{
    if (!BuildPipeline(s, error)) return false;
    s.sent_key.store(false);
    s.ice_failed.store(false);
    if (s.key_hook) s.key_hook();   // 让编码器立刻产出 IDR

    std::string offer;
    if (!CreateOffer(s, &offer, error)) return false;

    std::string url;
    std::string token;
    {
        std::lock_guard<std::mutex> lk(s.mu);
        url = s.url;
        token = s.token;
    }
    if (url.empty())
    {
        if (error) *error = "WHIP 推流地址为空";
        return false;
    }
    std::fprintf(stderr, "[whip:%s] offer %zuB\n", s.id, offer.size());
    std::fflush(stderr);

    HttpResponse resp;
    if (!HttpOnce("POST", url, offer, token, 6000, &resp, error)) return false;
    if (resp.status < 200 || resp.status >= 300 || resp.body.empty())
    {
        if (error)
            *error = "WHIP 推流被拒绝 status=" + std::to_string(resp.status)
                + " " + resp.body.substr(0, 300);
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(s.mu);
        s.location = resp.headers["location"];
    }
    if (!ApplyAnswer(s, resp.body, error)) return false;
    s.playing.store(true);
    // 协商期间编码器产出的 IDR 已被丢弃, 这里再要一个, 避免首帧等一个 GOP
    if (s.key_hook) s.key_hook();
    std::printf("[whip:%s] playing, answer=%zuB\n", s.id, resp.body.size());
    std::fflush(stdout);
    return true;
}

void WorkerLoop(Session &s)
{
    int backoff = 2000;
    while (s.run.load())
    {
        std::string error;
        if (ConnectOnce(s, &error))
        {
            backoff = 2000;
            int64_t last_key = NowMs();
            std::unique_lock<std::mutex> lk(s.cv_mu);
            while (s.run.load() && !s.ice_failed.load())
            {
                s.cv.wait_for(lk, std::chrono::milliseconds(500));
                // 兜底: 正常由平台按需 whip_keyframe / 前端绿屏检测补 IDR;
                // 这里 10s 一次, 仅防止检测链路失效时长时间停在坏帧。
                const int64_t now = NowMs();
                if (now - last_key >= 10000)
                {
                    last_key = now;
                    if (s.key_hook) s.key_hook();
                }
            }
            lk.unlock();
            Teardown(s);
            if (!s.run.load()) break;
            s.ice_failed.store(false);
            std::fprintf(stderr, "[whip:%s] ICE 断开, 重建推流\n", s.id);
            std::fflush(stderr);
            continue;
        }
        Teardown(s);
        if (!s.run.load()) break;
        std::fprintf(stderr, "[whip:%s] %s, %dms 后重试\n", s.id, error.c_str(), backoff);
        std::fflush(stderr);
        std::unique_lock<std::mutex> lk(s.cv_mu);
        s.cv.wait_for(lk, std::chrono::milliseconds(backoff),
                      [&s] { return !s.run.load(); });
        backoff = std::min(backoff * 2, 10000);
    }
    Teardown(s);
}

void CloseSession(Session &s)
{
    std::lock_guard<std::mutex> ctl(s.ctl_mu);
    // 尽力通知平台拆除 WHIP 会话(失败不影响本地收尾)
    std::string location;
    std::string base;
    std::string token;
    {
        std::lock_guard<std::mutex> lk(s.mu);
        location = s.location;
        base = BaseOf(s.url);
        token = s.token;
    }
    if (!location.empty())
    {
        HttpResponse resp;
        std::string error;
        HttpOnce("DELETE", ResolveLocation(base, location), std::string(), token,
                 2000, &resp, &error);
    }
    s.run.store(false);
    s.cv.notify_all();
    if (s.worker.joinable()) s.worker.join();
    {
        std::lock_guard<std::mutex> lk(s.mu);
        s.location.clear();
    }
}

}  // namespace

bool Start(std::string *error)
{
    if (g_started) return true;
    // 复用 webrtc_stream 的 GStreamer 主循环(默认主上下文); 未启动时由它创建
    std::string werr;
    if (!webrtc_stream::Start(&werr))
    {
        if (error) *error = werr.empty() ? "GStreamer 初始化失败" : werr;
        return false;
    }
    for (int i = 0; i < kMaxStreams; ++i)
    {
        g_sessions[i].idx = i;
        g_sessions[i].id = kStreamIds[i];
    }
    g_started = true;
    std::atexit([] { Stop(); });
    std::printf("[whip] ready (WHIP publisher: color/ir1/ir2)\n");
    std::fflush(stdout);
    return true;
}

void Stop()
{
    for (int i = 0; i < kMaxStreams; ++i) CloseSession(g_sessions[i]);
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

bool Open(const std::string &stream, const std::string &url,
          const std::string &token, std::string *error)
{
    if (!g_started)
    {
        if (error) *error = "WHIP 模块未初始化";
        return false;
    }
    Session *s = FindSession(stream);
    if (!s)
    {
        if (error) *error = "未知视频通道: " + stream;
        return false;
    }
    if (url.empty())
    {
        if (error) *error = "WHIP 推流地址为空";
        return false;
    }
    std::lock_guard<std::mutex> ctl(s->ctl_mu);
    {
        std::lock_guard<std::mutex> lk(s->mu);
        if (s->run.load() && s->url == url && s->token == token) return true;
        s->url = url;
        s->token = token;
        s->location.clear();
    }
    s->run.store(false);
    s->cv.notify_all();
    if (s->worker.joinable()) s->worker.join();
    s->ice_failed.store(false);
    s->run.store(true);
    s->worker = std::thread(WorkerLoop, std::ref(*s));
    std::printf("[whip:%s] open -> %s\n", s->id, url.c_str());
    std::fflush(stdout);
    return true;
}

void Close(const std::string &stream)
{
    Session *s = FindSession(stream);
    if (!s) return;
    CloseSession(*s);
}

void CloseAll()
{
    for (int i = 0; i < kMaxStreams; ++i) CloseSession(g_sessions[i]);
}

void RequestKeyframe(const std::string &stream)
{
    Session *s = FindSession(stream);
    if (!s || !s->playing.load()) return;
    if (s->key_hook) s->key_hook();
    std::fprintf(stderr, "[whip:%s] keyframe requested\n", s->id);
    std::fflush(stderr);
}

void Push(const std::string &stream, const uint8_t *data, size_t len, bool keyframe)
{
    Session *s = FindSession(stream);
    if (!s || !data || len == 0) return;
    if (!s->playing.load(std::memory_order_relaxed)) return;
    if (!s->sent_key.load(std::memory_order_relaxed))
    {
        if (!keyframe) return;                     // 首个关键帧之前的 P 帧丢弃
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
        static int64_t last_err = 0;
        const int64_t now = NowMs();
        if (now - last_err > 2000)
        {
            last_err = now;
            std::fprintf(stderr, "[whip:%s] push-buffer 返回 %d\n", s->id, int(ret));
            std::fflush(stderr);
        }
        return;
    }
    const int count = s->push_cnt.fetch_add(1) + 1;
    if (count == 1)
    {
        std::fprintf(stderr, "[whip:%s] first frame pushed\n", s->id);
        std::fflush(stderr);
    }
}

bool Active(const std::string &stream)
{
    Session *s = FindSession(stream);
    return s ? s->playing.load() : false;
}

bool Wanted(const std::string &stream)
{
    Session *s = FindSession(stream);
    return s ? s->run.load() : false;
}

}  // namespace whip_stream
