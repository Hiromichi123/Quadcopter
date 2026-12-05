#pragma once
#include <functional>
#include <string>

// webserver 已经是 ROS2 节点 (brain_web_bridge_node), 这里给 web_bridge.cpp 暴露回调,
// 让 HTTP /api/mission/* 和 /api/cloud/* 直接 pub/sub ROS2 话题,
// 省掉 relay 9101 这个独立进程. 头文件不 include rclcpp, 由 web_server_main.cpp 注入具体实现.
namespace mission_bridge {

// ── 任务执行 ────────────────────────────────────────────────────────────────
// POST /api/mission/run  -> publish /dog/mission  (plan JSON)
inline std::function<void(const std::string &body)> pub_mission;

// POST /api/mission/cmd  -> publish /dog/mission_cmd  ("confirm" / "reject" / "abort")
inline std::function<void(const std::string &cmd)> pub_mission_cmd;

// GET  /api/mission/state -> 返回缓存的 /dog/mission_status JSON
inline std::function<std::string()> get_mission_state;

// ── 点云 (Livox + 里程计 -> 世界系体素累积) ─────────────────────────────────
// GET /api/cloud.bin 的返回: data 是 float32 xyz 交错二进制,
// ok=false 时 error_meta 是应原样返回的 503 JSON (含 count/ts/bounds 等).
struct CloudBinResult {
    std::string data;        // float32 xyz 二进制 (ok=true 时非空)
    int count = 0;           // 点数
    double ts = 0.0;         // 快照时间戳 (X-Cloud-Ts)
    bool ok = false;         // 点云是否就绪且未断流
    std::string error_meta;  // ok=false 时返回给前端的完整 meta JSON
    std::string headers;     // 额外 HTTP 头 (每行 "Name: value\r\n"), 量化/压缩格式用
};

// GET /api/cloud/bin  -> 二进制点云
inline std::function<CloudBinResult()> get_cloud_bin;

// GET /api/cloud/bin?fmt=i16|i16z -> 量化(可选再压缩)版本
//   i16 : 每点 int16 xyz, 以 X-Cloud-Origin 为原点、X-Cloud-Unit 为量化单位(毫米)
//   i16z: 同上再 zstd 压缩 (Content-Encoding: zstd)
// mode: 1=i16, 2=i16+zstd
inline std::function<CloudBinResult(int)> get_cloud_bin_packed;

// GET /api/cloud/meta -> JSON 元信息 (count/ts/bounds/frames/age.../ok)
inline std::function<std::string()> get_cloud_meta;

// GET /api/slam/pose -> 导航位姿 JSON (x/y/z/yaw/age_s/hz/fresh)
inline std::function<std::string()> get_slam_pose;

// POST /api/cloud/reset -> 清空累积点云
inline std::function<void()> reset_cloud;

// POST /api/cloud/accum -> 累积开关 on/off
inline std::function<void(bool)> set_accum;

// ── 原始雷达帧 (直接订阅 /livox/lidar_pc2, 不依赖 SLAM 位姿) ────────────────
// GET /api/lidar/pc2/bin  -> 最新一帧 xyz 二进制 (float32 交错)
// GET /api/lidar/pc2/meta -> JSON 元信息 (count/ts/bounds/frames/ok)
inline std::function<CloudBinResult()> get_pc2_bin;
inline std::function<std::string()> get_pc2_meta;

// main.cpp 启动时 brain_role=false 调一次, 把所有回调置空
inline void Ready() {
    pub_mission       = {};
    pub_mission_cmd   = {};
    get_mission_state = {};
    get_cloud_bin     = {};
    get_cloud_bin_packed = {};
    get_cloud_meta    = {};
    get_slam_pose     = {};
    reset_cloud       = {};
    set_accum         = {};
    get_pc2_bin       = {};
    get_pc2_meta      = {};
}

}  // namespace mission_bridge
