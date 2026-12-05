#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <string>
#include <thread>

#include "web_bridge/local_api.hpp"

// 把原来 8080(web/webserver.py) 承担的接口收进 web_server:
//   /api/maps*           地图列表/下载/删除/网页存回/上传平台
//   /api/debug/*         ros、dog 启停与日志(slam 仍由 slam_bridge 负责)
//   /api/slam-record/*   建图录制启停与状态
//   /api/mission/schedules  定时任务(复用 Python 领域逻辑)
//   /api/avoidance/config   避障配置(复用 safety_config)
//   /api/helmet/*           头盔检测(复用 Python worker)
//
// 复杂领域逻辑通过 Unix socket 辅助进程执行，HTTP 入口与进程生命周期在本类内。
class LocalApi
{
public:
    static LocalApi &Instance();

    ~LocalApi();

    bool Handle(const std::string &method, const std::string &path,
                const std::string &query,
                const std::map<std::string, std::string> &headers,
                const std::string &body, local_api::Response *out);

    // 合并 ros/dog(本类) + slam(注入) 的调试页状态
    std::string MergedStateJson();
    std::string RecordStateJson();

    // 由 web_server_main 注入
    void SetSlamState(std::function<std::string()> fn);
    void SetSlamStop(std::function<bool(std::string *)> fn);

    // 领域辅助进程(Unix socket)
    void StartHelper();
    void StopHelper();

    // dog_node 看门狗(进程内, 每 15s 检查一次 ros/dog 状态)
    void StartWatchdog();
    void StopWatchdog();

private:
    LocalApi() = default;
    LocalApi(const LocalApi &) = delete;
    LocalApi &operator=(const LocalApi &) = delete;

    std::function<std::string()> slam_state_;
    std::function<bool(std::string *)> slam_stop_;

    std::thread watchdog_;
    std::atomic<bool> watchdog_stop_{false};
};
