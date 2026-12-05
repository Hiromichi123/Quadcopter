#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <string>

// H.265 视频流桥(按通道隔离: color / ir1 / ir2)。
// 每个通道有独立的:
//   - 最近帧缓冲(PullSince, 平台经 TCP 桥增量拉流)
//   - 实时推送队列(PushLive, 机器人主动 HTTP 推送面)
//   - 编码器回调(enabled / latest_idr / force_idr)
// 本头文件不依赖编码器实现, 由 web_server_main.cpp 注入回调。
namespace h265_bridge {

constexpr int kStreamCount = 3;

inline int StreamIndex(const std::string &id)
{
    if (id == "ir1") return 1;
    if (id == "ir2") return 2;
    return 0;                              // color 及其他兜底
}

// ---- 平台桥拉流: 最近帧缓冲 ----
// 平台不直连 8088: brain_proxy 以 HTTP 增量拉取后沿 TCP 桥上行, 因此这里缓存
// 最近约 30s 的访问单元, 按 seq 增量取。seq 从 1 开始, 0 表示"从最近 IDR 起播"。
struct RecentPacket
{
    std::string data;
    uint32_t seq = 0;
    uint32_t pts_ms = 0;
    bool idr = false;
};

// ---- 平台实时推送: 编码器回调直接入队(不经拉流缓存, 不会积压丢帧) ----
struct LiveFrame
{
    std::string data;
    uint32_t pts_ms = 0;
    bool idr = false;
    double t_enq = 0;   // 入队时刻(ms), 用于测量排队延迟
};

struct StreamState
{
    // 拉流缓存
    std::mutex recent_mu;
    std::deque<RecentPacket> recent;
    uint32_t next_seq = 1;
    // 实时推送队列
    std::mutex live_mu;
    std::condition_variable live_cv;
    std::deque<LiveFrame> live;
    std::atomic<bool> live_on{false};
    uint32_t live_next_seq = 1;
    // 编码器注入
    std::function<bool()> enabled;
    std::function<std::string()> latest_idr;
    std::function<void()> force_idr;
};

inline StreamState *AllStates()
{
    static StreamState all[kStreamCount];
    return all;
}

inline StreamState &State(const std::string &id)
{
    return AllStates()[StreamIndex(id)];
}

inline StreamState &State(int idx)
{
    return AllStates()[idx < 0 || idx >= kStreamCount ? 0 : idx];
}

// 记录格式(16 字节头, 大端): [seq u32][len u32][pts u32][flags u8][3B 保留] + Annex-B
inline void AppendRecord(std::string &out, uint32_t seq, uint32_t pts_ms, bool idr,
                         const std::string &data)
{
    const uint32_t len = static_cast<uint32_t>(data.size());
    out += static_cast<char>((seq >> 24) & 0xFF);
    out += static_cast<char>((seq >> 16) & 0xFF);
    out += static_cast<char>((seq >> 8) & 0xFF);
    out += static_cast<char>(seq & 0xFF);
    out += static_cast<char>((len >> 24) & 0xFF);
    out += static_cast<char>((len >> 16) & 0xFF);
    out += static_cast<char>((len >> 8) & 0xFF);
    out += static_cast<char>(len & 0xFF);
    out += static_cast<char>((pts_ms >> 24) & 0xFF);
    out += static_cast<char>((pts_ms >> 16) & 0xFF);
    out += static_cast<char>((pts_ms >> 8) & 0xFF);
    out += static_cast<char>(pts_ms & 0xFF);
    out += static_cast<char>(idr ? 0x01 : 0x00);
    out.append(3, '\0');
    out += data;
}

inline std::string HeartbeatRecord(uint32_t seq)
{
    std::string out;
    AppendRecord(out, seq, 0, false, std::string());
    return out;
}

inline void PushRecent(const std::string &id, const uint8_t *data, size_t len,
                       uint32_t pts_ms, bool idr)
{
    if (!data || len == 0 || len > (16u << 20)) return;
    StreamState &st = State(id);
    std::lock_guard<std::mutex> lk(st.recent_mu);
    RecentPacket p;
    p.data.assign(reinterpret_cast<const char *>(data), len);
    p.seq = st.next_seq++;
    p.pts_ms = pts_ms;
    p.idr = idr;
    st.recent.push_back(std::move(p));
    while (st.recent.size() > 900) st.recent.pop_front();   // 约 30s@30fps
}

// 取 seq > since 的帧; since=0 或与缓冲不连续(中间滚出/有洞)时从最近 IDR 起播,
// 保证每一段返回的数据参考链完整(否则浏览器侧会一直花屏/卡住)。
// 无新帧返回 len=0 心跳记录, 保证桥侧 HTTP 响应非空、_bin 不判错。
inline std::string PullSince(const std::string &id, uint32_t since, size_t max_bytes)
{
    StreamState &st = State(id);
    std::lock_guard<std::mutex> lk(st.recent_mu);
    auto &q = st.recent;
    if (q.empty()) return HeartbeatRecord(since);
    const uint32_t newest = q.back().seq;
    if (since != 0 && since >= newest) return HeartbeatRecord(newest);

    size_t begin = q.size();
    bool gap = (since == 0);
    if (since != 0)
    {
        for (size_t i = 0; i < q.size(); ++i)
        {
            if (q[i].seq > since) { begin = i; break; }
        }
        // seq 不连续: 中间帧已滚出缓冲, 直接从该处解会花屏, 回退到最近 IDR
        gap = (begin >= q.size()) || (q[begin].seq != since + 1u);
        if (gap)
        {
            static uint32_t last_log[kStreamCount] = {0, 0, 0};
            const int idx = StreamIndex(id);
            if (newest - last_log[idx] > 60)
            {
                last_log[idx] = newest;
                std::fprintf(stderr, "[h265:%s] pull gap since=%u front=%u newest=%u size=%zu begin=%zu\n",
                             id.c_str(), since, q.front().seq, newest, q.size(), begin);
            }
        }
    }
    if (begin >= q.size() || gap)
    {
        begin = q.size();
        for (size_t i = q.size(); i-- > 0;)
        {
            if (q[i].idr) { begin = i; break; }
        }
        if (begin == q.size()) return HeartbeatRecord(newest);
    }
    std::string out;
    for (size_t i = begin; i < q.size(); ++i)
    {
        if (!out.empty() && out.size() + 16 + q[i].data.size() > max_bytes) break;
        AppendRecord(out, q[i].seq, q[i].pts_ms, q[i].idr, q[i].data);
    }
    return out;
}

// 消费端跟不上时整队丢弃并请求 IDR: 宁可跳一段, 也要保证参考链完整。
inline void PushLive(const std::string &id, const uint8_t *data, size_t len,
                     uint32_t pts_ms, bool idr)
{
    StreamState &st = State(id);
    if (!st.live_on.load(std::memory_order_relaxed)) return;
    if (!data || len == 0 || len > (16u << 20)) return;
    std::lock_guard<std::mutex> lk(st.live_mu);
    if (st.live.size() >= 60)
    {
        st.live.clear();
        if (st.force_idr) st.force_idr();
    }
    LiveFrame f;
    f.data.assign(reinterpret_cast<const char *>(data), len);
    f.pts_ms = pts_ms;
    f.idr = idr;
    f.t_enq = std::chrono::duration<double, std::milli>(
                  std::chrono::steady_clock::now().time_since_epoch()).count();
    st.live.push_back(std::move(f));
    st.live_cv.notify_all();
}

inline bool Enabled(const std::string &id)
{
    StreamState &st = State(id);
    return st.enabled && st.enabled();
}

inline void SetEnabled(const std::string &id, std::function<bool()> fn)
{
    State(id).enabled = std::move(fn);
}

inline void SetLatestIdr(const std::string &id, std::function<std::string()> fn)
{
    State(id).latest_idr = std::move(fn);
}

inline void SetForceIdr(const std::string &id, std::function<void()> fn)
{
    State(id).force_idr = std::move(fn);
}

inline std::string LatestIdr(const std::string &id)
{
    StreamState &st = State(id);
    return st.latest_idr ? st.latest_idr() : std::string();
}

inline void ForceIdr(const std::string &id)
{
    StreamState &st = State(id);
    if (st.force_idr) st.force_idr();
}

inline void Ready(const std::string &id)
{
    StreamState &st = State(id);
    st.enabled = {};
    st.latest_idr = {};
    st.force_idr = {};
}

inline void ReadyAll()
{
    Ready("color");
    Ready("ir1");
    Ready("ir2");
}

}  // namespace h265_bridge
