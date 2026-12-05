#pragma once

// YOLO 裁剪画面缓存
// ---------------------------------------------------------------
// yolo_node 会把每路「ROI 裁剪 + 画框」的 JPEG 发到
//   /yolo/s1..s4/frame/compressed
// 本进程在 brain 角色下订阅这 4 个话题并缓存最新一帧，
// 由 HTTP 路由 GET /api/yolo/frame?slot=s1 返回给本机 brain_proxy，
// 供平台对外展示“模型真正看到的画面”。
//
// 注意：只有存在订阅者时 yolo_node 才编码发布，所以订阅本身就是开关。

#include <deque>
#include <functional>
#include <mutex>
#include <string>

namespace yolo_frame_bridge {

struct Frame {
    bool ok = false;
    std::string jpeg;
    double ts = 0.0;                  // 采集/推理时刻（epoch 秒）
    unsigned long long gen = 0;       // 帧序号
    std::string error;
};

inline constexpr int kSlotCount = 4;
inline constexpr size_t kHistory = 12;   // 每路保留最近若干帧，供告警按时间对齐

struct SlotFrame {
    std::mutex mu;
    std::string jpeg;
    double ts = 0.0;
    unsigned long long gen = 0;
    std::deque<Frame> history;        // 最新在前
};

inline SlotFrame &Slot(int index) {
    static SlotFrame slots[kSlotCount];
    return slots[index];
}

inline void Put(int index, const std::string &jpeg, double ts) {
    if (index < 0 || index >= kSlotCount || jpeg.empty()) return;
    SlotFrame &slot = Slot(index);
    std::lock_guard<std::mutex> guard(slot.mu);
    slot.jpeg = jpeg;
    slot.ts = ts;
    ++slot.gen;
    Frame item;
    item.ok = true;
    item.jpeg = jpeg;
    item.ts = ts;
    item.gen = slot.gen;
    slot.history.push_front(std::move(item));
    while (slot.history.size() > kHistory) slot.history.pop_back();
}

inline Frame Get(int index) {
    Frame out;
    if (index < 0 || index >= kSlotCount) {
        out.error = "slot 只能是 s1~s4";
        return out;
    }
    SlotFrame &slot = Slot(index);
    std::lock_guard<std::mutex> guard(slot.mu);
    if (slot.jpeg.empty()) {
        out.error = "该会话尚未产生识别画面";
        return out;
    }
    out.ok = true;
    out.jpeg = slot.jpeg;
    out.ts = slot.ts;
    out.gen = slot.gen;
    return out;
}

// 取「检测时刻」对应的那一帧：优先 ts 不晚于目标时刻的最近一帧，
// 这样告警证据图里的框和检测结果是同一帧，不会因人走动而错位。
inline Frame GetAt(int index, double ts) {
    Frame out;
    if (index < 0 || index >= kSlotCount) {
        out.error = "slot 只能是 s1~s4";
        return out;
    }
    SlotFrame &slot = Slot(index);
    std::lock_guard<std::mutex> guard(slot.mu);
    if (slot.history.empty()) {
        out.error = "该会话尚未产生识别画面";
        return out;
    }
    const Frame *best = nullptr;
    for (const Frame &item : slot.history) {
        if (item.ts <= ts + 0.02) { best = &item; break; }
    }
    if (best == nullptr) best = &slot.history.front();
    out = *best;
    out.ok = true;
    return out;
}

// 由 web_server_main 在拿到 ROS 节点后赋值；web_bridge 只读调用。
inline std::function<Frame(int)> get_frame;

}  // namespace yolo_frame_bridge
