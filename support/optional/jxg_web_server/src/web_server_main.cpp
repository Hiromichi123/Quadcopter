// ============================================================================
// web_server —— 独立 Web 上位机进程(与 rl_real_JXG 解耦)
//
// 作用:
//   把内置 WebBridge(HTTP 静态页 + WebSocket :8088 + WebSSH + WebFTP +
//   实时日志)从 rl_real_JXG 进程中剥离为独立常驻服务。它本身不碰 CAN/电机,
//   只做 ROS2 话题 <-> WebSocket 的协议桥:
//
//     浏览器 ──WS──> web_server  ──ROS2──>  rl_real_JXG(可随时重启)
//     浏览器 <──WS──  web_server  <──ROS2── rl_real_JXG
//
//   rl_real_JXG 重启期间本进程与浏览器的 WS/PTY/FTP 连接均保持不断;
//   rl_real 重新上线后 DDS 自动发现,遥测与命令自然恢复。
//
// 话题映射(与 rl_real 现有话题一一对应, std_msgs/String 载荷即 WS JSON 帧):
//   订阅: /rl_real/motor_state / imu_state / pose2d (Float32MultiArray)
//         /rl_real/feedback / notify / check_stand_result / posture
//         /rl_real/check_standing_result (String)
//         /rl_real/cmd_state / heartbeat (String, 内容为完整 WS 帧, 原样透传)
//   发布: /rl_real/web_cmd_vel (Twist, 浏览器速度独占话题) / command (String) /
//         imu_stream_enable (Bool) /rl_real/notify_ack (String) / check_stand (String)
//
// 环境变量:
//   JXG_WEB_PORT   监听端口(默认 8088)
//   WEB_ROOT       静态页根目录(默认编译期宏)
//   WEB_ADMIN_TOKEN WebSSH/WebFTP/电源操作鉴权令牌(空=局域网放行,启动告警)
//   JXG_LOG_UNIT   实时日志跟踪的 systemd 单元(默认 rl-real-jxg.service)
//
// 服务管理(等价 scripts/service.sh, 在本独立进程内执行 —— 可安全
// stop/restart 控制程序自身):
//   WS 入站 {"type":"command","data":"svc <status|start|stop|restart|enable|disable>"}
//   WS 出站 {"type":"svc_status","data":{unit,installed,active,enabled,pid,
//             fifo,fifo_total,cgroup,op,ok,error}}
// ============================================================================
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <unordered_map>

// 版本/构建时间宏兜底(正常由 CMake target_compile_definitions 提供)
#ifndef APP_VERSION
#define APP_VERSION "0.0.0-dev"
#define BUILD_NUMBER "unknown"
#define BUILD_TIMESTAMP "unknown"
#endif
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <limits.h>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <random>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <set>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/sysmacros.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>
#include <zstd.h>

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <termios.h>

#include <setjmp.h>
#include <filesystem>
#include <jpeglib.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <ros2_tools/msg/lidar_pose.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include "web_bridge.hpp"
#include "local_api.hpp"
#include "paths.hpp"
#include "briefing_audio.hpp"
#include "asr_engine.hpp"
#include "mission_bridge.hpp"
#include "briefing_bridge.hpp"
#include "peripheral_bridge.hpp"
#include "voice_bridge.hpp"
#include "camera_bridge.hpp"
#include "slam_bridge.hpp"
#include "yolo_frame_bridge.hpp"
#include "h265_bridge.hpp"
#include "h265_encoder.hpp"
#include "webrtc_stream.hpp"
#include "whip_stream.hpp"
#include "bms_ble.hpp"
#include "platform_bridge.hpp"


namespace
{
std::atomic<bool> g_shutdown{false};

bool IsBrainRole()
{
    const char *role = std::getenv("JXG_WEB_ROLE");
    return role && std::string(role) == "brain";
}

// 大脑角色下需拦截的小脑专属命令:遥控学习(rc)/电池BMS(bms)/模型管理(model)。
// 终端/日志/服务管理(svc)/系统信息(sys_*)/进程管理(ps) 属通用运维,大脑放行。
bool IsCerebellumCommand(const std::string &text)
{
    for (const char *name : {"rc", "bms", "model"}) {
        const std::string prefix(name);
        if (text == prefix || text.rfind(prefix + " ", 0) == 0) return true;
    }
    return false;
}

void OnSignal(int) { g_shutdown.store(true); }

// 高频遥测限速: 页面/平台只需约 20Hz, 回调里先卡周期, 避免每帧都做
// JSON 序列化与遥测缓存拷贝。只影响展示链路, 不改变 rl_real 的发布频率与控制回路。
struct RateGate
{
    std::chrono::steady_clock::time_point last{};
    bool ok(int hz)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last < std::chrono::milliseconds(1000 / (hz > 0 ? hz : 1))) return false;
        last = now;
        return true;
    }
};

// ── rl-real-jxg 服务管理(等价 scripts/service.sh) ─────────────────────────
constexpr const char *kUnitName = "rl-real-jxg";
constexpr const char *kProcName = "rl_real_JXG";
constexpr int kExpectedFifoThreads = 11;
std::atomic<bool> g_svc_busy{false};  // start/stop/restart/enable/disable 串行化

std::string Trim(const std::string &s)
{
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

std::string JsonEscape(const std::string &s)
{
    std::string o;
    o.reserve(s.size() + 8);
    for (char ch : s) {
        switch (ch) {
            case '"':  o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    char buf[8]; std::snprintf(buf, sizeof(buf), "\\u%04x", ch & 0xFF);
                    o += buf;
                } else o += ch;
        }
    }
    return o;
}

// 直接 fork+exec 执行命令(不经 /bin/sh 与 popen): waitpid 自行处理 EINTR,
// 可明确区分退出码/致死信号, 不受进程内其它 waitpid/SIGCHLD 时序影响。
// stdout+stderr 合并收集。
int RunShell(const std::vector<std::string> &args, std::string *out)
{
    if (args.empty()) return -1;
    int pf[2];
    if (::pipe(pf) != 0) return -1;
    pid_t pid = ::fork();
    if (pid < 0) { ::close(pf[0]); ::close(pf[1]); return -1; }
    if (pid == 0) {
        ::dup2(pf[1], STDOUT_FILENO);
        ::dup2(pf[1], STDERR_FILENO);
        if (pf[0] > 2) ::close(pf[0]);
        if (pf[1] > 2) ::close(pf[1]);
        std::vector<char *> argv;
        argv.reserve(args.size() + 1);
        for (const auto &a : args) argv.push_back(const_cast<char *>(a.c_str()));
        argv.push_back(nullptr);
        ::execvp(argv[0], argv.data());
        _exit(127);  // exec 失败
    }
    ::close(pf[1]);
    std::string collected;
    char buf[512];
    ssize_t n;
    while ((n = ::read(pf[0], buf, sizeof(buf))) > 0) collected.append(buf, size_t(n));
    ::close(pf[0]);
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0) {
        if (errno != EINTR) {
            std::perror("[web_server] waitpid");
            return -1;
        }
    }
    if (out) *out = Trim(collected);
    if (WIFEXITED(status)) return WEXITSTATUS(status);
    if (WIFSIGNALED(status)) {
        std::cerr << "[web_server] child '" << args[0] << "' killed by signal "
                  << WTERMSIG(status) << std::endl;
        return 128 + WTERMSIG(status);
    }
    return -1;
}

int SystemCtl(const std::string &args, std::string *out = nullptr, const std::string &unit = kUnitName)
{
    // systemd 环境下 PATH 通常含 /usr/bin; 兜底常见绝对路径
    for (const char *p : {"/usr/bin/systemctl", "/bin/systemctl", "systemctl"}) {
        if (p[0] != '/' || ::access(p, X_OK) == 0) {
            std::vector<std::string> v;
            v.push_back(p);
            v.push_back(args);
            if (!unit.empty()) v.push_back(unit);
            return RunShell(v, out);
        }
    }
    if (out) *out = "systemctl not found";
    return -1;
}

// 统计主进程 SCHED_FIFO(policy==1) 线程数, 与 service.sh fifo_count_of 一致
int FifoThreadCount(int pid)
{
    if (pid <= 0) return 0;
    int count = 0;
    std::string task_dir = "/proc/" + std::to_string(pid) + "/task";
    DIR *d = ::opendir(task_dir.c_str());
    if (!d) return 0;
    struct dirent *de;
    while ((de = ::readdir(d)) != nullptr) {
        if (de->d_name[0] == '.') continue;
        std::ifstream f(task_dir + "/" + de->d_name + "/sched");
        std::string line;
        while (std::getline(f, line)) {
            if (line.rfind("policy", 0) == 0) {
                // 形如 "policy                    :\t\t1"
                auto p = line.find(':');
                if (p != std::string::npos && Trim(line.substr(p + 1)) == "1") ++count;
                break;
            }
        }
    }
    ::closedir(d);
    return count;
}

// 看门狗用:扫描 /proc/<pid>/comm 判断 rl_real_JXG 进程是否在运行(不依赖 systemctl,
// 不 fork)。web_server 自身名为 web_server,天然不会误匹配。
bool IsRlRealProcessAlive()
{
    DIR *d = ::opendir("/proc");
    if (!d) return false;
    bool alive = false;
    struct dirent *de;
    while ((de = ::readdir(d)) != nullptr) {
        if (de->d_name[0] == '.') continue;
        std::ifstream f(std::string("/proc/") + de->d_name + "/comm");
        std::string comm;
        if (std::getline(f, comm) && Trim(comm) == kProcName) { alive = true; break; }
    }
    ::closedir(d);
    return alive;
}

// 采集当前服务状态并广播(帧格式见文件头注释)
void PublishServiceStatus(WebBridge &bridge, const std::string &op, bool ok,
                          const std::string &error, bool busy)
{
    const std::string unit_path = "/etc/systemd/system/" + std::string(kUnitName) + ".service";
    struct stat st;
    bool installed = ::stat(unit_path.c_str(), &st) == 0;

    std::string active, enabled, pid_str;
    SystemCtl("is-active", &active);
    SystemCtl("is-enabled", &enabled);
    for (const char *p : {"/usr/bin/pgrep", "/bin/pgrep"}) {
        if (::access(p, X_OK) == 0) { RunShell({p, "-x", kProcName}, &pid_str); break; }
    }
    // pgrep 可能输出多行(异常残留多实例), 取首行
    if (auto nl = pid_str.find('\n'); nl != std::string::npos) pid_str = pid_str.substr(0, nl);
    pid_str = Trim(pid_str);
    int pid = 0, fifo = 0;
    if (!pid_str.empty()) {
        pid = std::atoi(pid_str.c_str());
        fifo = FifoThreadCount(pid);
    }
    std::string cgroup = "-";
    if (pid > 0) {
        std::ifstream f("/proc/" + std::to_string(pid) + "/cgroup");
        std::string line;
        while (std::getline(f, line)) {
            // 形如 "0::/..." 或 "0:name:/..."
            if (!line.empty() && line[0] == '0') {
                auto p1 = line.find(':');
                auto p2 = line.find(':', p1 + 1);
                if (p2 != std::string::npos) cgroup = line.substr(p2 + 1);
                break;
            }
        }
    }

    std::ostringstream os;
    os << "{\"type\":\"svc_status\",\"data\":{"
       << "\"unit\":\"" << kUnitName << "\","
       << "\"installed\":" << (installed ? "true" : "false") << ","
       << "\"active\":\"" << JsonEscape(active.empty() ? "unknown" : active) << "\","
       << "\"enabled\":\"" << JsonEscape(enabled.empty() ? "disabled" : enabled) << "\","
       << "\"pid\":" << pid << ","
       << "\"fifo\":" << fifo << ","
       << "\"fifo_total\":" << kExpectedFifoThreads << ","
       << "\"cgroup\":\"" << JsonEscape(cgroup) << "\","
       << "\"op\":\"" << JsonEscape(op) << "\","
       << "\"busy\":" << (busy ? "true" : "false") << ","
       << "\"ok\":" << (ok ? "true" : "false") << ","
       << "\"error\":\"" << JsonEscape(error) << "\"}}";
    bridge.broadcastFrame(os.str());
}

// ── 系统信息采集(CPU/内存/Swap/Tasks/Load/Uptime) ────────────────────────
void PublishSysInfo(WebBridge &bridge)
{
    // CPU 使用率: 取 /proc/stat 两次采样间隔
    static unsigned long long prev_used = 0, prev_total = 0;
    std::ifstream statf("/proc/stat");
    std::string line;
    unsigned long long cpu_used = 0, cpu_total = 0;
    if (std::getline(statf, line) && line.rfind("cpu ", 0) == 0) {
        std::istringstream iss(line.substr(4));
        unsigned long long user, nice, sys, idle, iowait, irq, softirq, steal;
        iss >> user >> nice >> sys >> idle >> iowait >> irq >> softirq >> steal;
        cpu_total = user + nice + sys + idle + iowait + irq + softirq + steal;
        cpu_used = cpu_total - idle - iowait;
    }
    double cpu_pct = 0.0;
    if (prev_total > 0) {
        unsigned long long dt = cpu_total - prev_total;
        unsigned long long du = cpu_used - prev_used;
        if (dt > 0) cpu_pct = 100.0 * du / dt;
    }
    prev_used = cpu_used;
    prev_total = cpu_total;

    // 内存 / Swap
    std::ifstream memf("/proc/meminfo");
    long mem_total = 0, mem_available = 0, swap_total = 0, swap_free = 0;
    while (std::getline(memf, line)) {
        if (line.rfind("MemTotal:", 0) == 0) mem_total = std::stol(Trim(line.substr(10)));
        else if (line.rfind("MemAvailable:", 0) == 0) mem_available = std::stol(Trim(line.substr(13)));
        else if (line.rfind("SwapTotal:", 0) == 0) swap_total = std::stol(Trim(line.substr(10)));
        else if (line.rfind("SwapFree:", 0) == 0) swap_free = std::stol(Trim(line.substr(9)));
    }

    // Load average
    std::ifstream loadf("/proc/loadavg");
    double load1 = 0, load5 = 0, load15 = 0;
    if (loadf >> load1 >> load5 >> load15) {}

    // Uptime
    std::ifstream upf("/proc/uptime");
    double uptime_s = 0;
    if (upf >> uptime_s) {}

    // 任务数
    int tasks = 0;
    DIR *d = ::opendir("/proc");
    if (d) {
        struct dirent *de;
        while ((de = ::readdir(d)) != nullptr) {
            if (de->d_name[0] >= '0' && de->d_name[0] <= '9') ++tasks;
        }
        ::closedir(d);
    }

    // 磁盘占用:读取 /proc/mounts,过滤虚拟文件系统,用 statvfs 统计
    std::ostringstream disks_json;
    disks_json << "\"disks\":[";
    {
        std::ifstream mntf("/proc/mounts");
        std::string mline;
        bool first_disk = true;
        while (std::getline(mntf, mline)) {
            std::istringstream mls(mline);
            std::string dev, mnt, fstype;
            mls >> dev >> mnt >> fstype;
            // 只统计真实块设备挂载点
            if (dev.empty() || mnt.empty() || fstype.empty()) continue;
            if (dev.rfind("/dev/", 0) != 0 && dev.rfind("/dev2/", 0) != 0) continue;
            // 排除虚拟/特殊文件系统
            static const std::vector<std::string> skip_fs = {
                "tmpfs", "devtmpfs", "proc", "sysfs", "cgroup", "cgroup2",
                "pstore", "bpf", "debugfs", "tracefs", "securityfs",
                "devpts", "mqueue", "hugetlbfs", "configfs", "fusectl",
                "binfmt_misc", "autofs", "rpc_pipefs", "nfsd"
            };
            bool skip = false;
            for (const auto &sf : skip_fs) {
                if (fstype == sf) { skip = true; break; }
            }
            if (skip) continue;
            struct statvfs sv;
            if (::statvfs(mnt.c_str(), &sv) != 0) continue;
            unsigned long long total = (unsigned long long)sv.f_blocks * sv.f_frsize;
            unsigned long long free  = (unsigned long long)sv.f_bavail * sv.f_frsize;
            unsigned long long used  = total - free;
            if (total == 0) continue;
            if (!first_disk) disks_json << ",";
            first_disk = false;
            disks_json << "{\"mount\":\"" << JsonEscape(mnt) << "\",\"fs\":\"" << JsonEscape(fstype)
                       << "\",\"total_kb\":" << (total / 1024)
                       << ",\"used_kb\":" << (used / 1024)
                       << ",\"free_kb\":" << (free / 1024) << "}";
        }
    }
    disks_json << "]";

    std::ostringstream os;
    os << "{\"type\":\"sys_info\",\"data\":{"
       << "\"cpu_pct\":" << std::fixed << std::setprecision(1) << cpu_pct << ","
       << "\"mem_total_kb\":" << mem_total << ","
       << "\"mem_used_kb\":" << (mem_total - mem_available) << ","
       << "\"swap_total_kb\":" << swap_total << ","
       << "\"swap_used_kb\":" << (swap_total - swap_free) << ","
       << "\"tasks\":" << tasks << ","
       << "\"load1\":" << load1 << ",\"load5\":" << load5 << ",\"load15\":" << load15 << ","
       << "\"uptime_s\":" << std::fixed << std::setprecision(0) << uptime_s << ","
       << disks_json.str()
       << "}}";
    bridge.broadcastFrame(os.str());
}

// ── 服务列表(systemctl list-units --type=service --all) ─────────────────────
void PublishServiceList(WebBridge &bridge)
{
    std::string out;
    // list-units 含多个参数,需拆开传入 RunShell
    std::vector<std::string> v = {"/usr/bin/systemctl", "list-units", "--type=service", "--all", "--no-legend", "--no-pager"};
    if (::access(v[0].c_str(), X_OK) != 0) v[0] = "systemctl";
    RunShell(v, &out);
    std::ostringstream os;
    os << "{\"type\":\"svc_list\",\"data\":{\"units\":[";
    bool first = true;
    std::istringstream iss(out);
    std::string line;
    while (std::getline(iss, line)) {
        line = Trim(line);
        if (line.empty()) continue;
        // 格式: UNIT LOAD ACTIVE SUB DESCRIPTION(字段间多空格)
        std::istringstream ls(line);
        std::string unit, load, active, sub;
        ls >> unit >> load >> active >> sub;
        if (unit.empty()) continue;
        // 剩余部分为描述
        std::string desc;
        std::getline(ls, desc);
        desc = Trim(desc);
        if (!first) os << ",";
        first = false;
        os << "{\"unit\":\"" << JsonEscape(unit) << "\",\"load\":\"" << JsonEscape(load)
           << "\",\"active\":\"" << JsonEscape(active) << "\",\"sub\":\"" << JsonEscape(sub)
           << "\",\"desc\":\"" << JsonEscape(desc) << "\"}";
    }
    os << "]}}";
    bridge.broadcastFrame(os.str());
}

// ── 进程列表(遍历 /proc/<pid>) ─────────────────────────────────────────────
void PublishProcessList(WebBridge &bridge)
{
    std::ostringstream os;
    os << "{\"type\":\"ps_list\",\"data\":{\"procs\":[";
    bool first = true;
    DIR *d = ::opendir("/proc");
    if (d) {
        struct dirent *de;
        while ((de = ::readdir(d)) != nullptr) {
            if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
            int pid = std::atoi(de->d_name);
            std::string base = "/proc/" + std::string(de->d_name);
            // comm
            std::ifstream cf(base + "/comm");
            std::string comm;
            std::getline(cf, comm);
            // cmdline
            std::ifstream clf(base + "/cmdline");
            std::string cmdline;
            char ch;
            while (clf.get(ch)) { if (ch == '\0') cmdline += ' '; else cmdline += ch; }
            cmdline = Trim(cmdline);
            if (cmdline.empty()) cmdline = comm;
            // stat: pid (comm) state ppid ...
            std::ifstream sf(base + "/stat");
            std::string stat_line;
            std::getline(sf, stat_line);
            std::string state = "?";
            int ppid = 0;
            long rss_pages = 0;
            unsigned long long utime = 0, stime = 0;
            if (!stat_line.empty()) {
                auto rp = stat_line.rfind(')');
                if (rp != std::string::npos) {
                    std::istringstream iss(stat_line.substr(rp + 1));
                    iss >> state >> ppid;
                    // ppid(4) 后跳过 pgrp(5) session(6) tty_nr(7) tpgid(8) flags(9)
                    // minflt(10) cminflt(11) majflt(12) cmajflt(13) → 9 个字段到 utime(14)
                    for (int i = 0; i < 9; ++i) { std::string skip; iss >> skip; }
                    iss >> utime >> stime;
                    // stime(15) 后跳过 cutime(16) cstime(17) priority(18) nice(19)
                    // num_threads(20) itrealvalue(21) starttime(22) vsize(23) → 8 个字段到 rss(24)
                    for (int i = 0; i < 8; ++i) { std::string skip; iss >> skip; }
                    iss >> rss_pages;
                }
            }
            // CPU 时间(秒)
            long hz = sysconf(_SC_CLK_TCK);
            double cpu_time = (utime + stime) / (double)hz;
            // RSS (KB)
            long rss_kb = rss_pages * (sysconf(_SC_PAGESIZE) / 1024);
            if (!first) os << ",";
            first = false;
            os << "{\"pid\":" << pid << ",\"ppid\":" << ppid
               << ",\"comm\":\"" << JsonEscape(comm) << "\""
               << ",\"state\":\"" << state << "\""
               << ",\"rss_kb\":" << rss_kb
               << ",\"cpu_s\":" << std::fixed << std::setprecision(1) << cpu_time
               << ",\"cmd\":\"" << JsonEscape(cmdline) << "\"}";
        }
        ::closedir(d);
    }
    os << "]}}";
    bridge.broadcastFrame(os.str());
}

// ── 网络管理(结构化接口表: getifaddrs + /sys/class/net + /proc/net/dev) ───
void PublishNetList(WebBridge &bridge)
{
    struct IfStat { unsigned long long rx = 0, tx = 0, rx_err = 0, tx_err = 0; };
    struct IfInfo {
        bool up = false, running = false, loopback = false;
        std::string operstate, mac;
        long mtu = 0, type = 0;
        std::vector<std::string> v4, v6;
        IfStat st;
    };
    std::map<std::string, IfInfo> ifaces;

    // 1) IP 地址 + IFF_UP/RUNNING/LOOPBACK 标志
    ifaddrs *ifa_list = nullptr;
    if (::getifaddrs(&ifa_list) == 0) {
        for (ifaddrs *ifa = ifa_list; ifa; ifa = ifa->ifa_next) {
            if (!ifa->ifa_name) continue;
            IfInfo &info = ifaces[ifa->ifa_name];
            info.up = info.up || (ifa->ifa_flags & IFF_UP);
            info.running = info.running || (ifa->ifa_flags & IFF_RUNNING);
            info.loopback = info.loopback || (ifa->ifa_flags & IFF_LOOPBACK);
            if (!ifa->ifa_addr) continue;
            char buf[INET6_ADDRSTRLEN] = {0};
            if (ifa->ifa_addr->sa_family == AF_INET) {
                if (::inet_ntop(AF_INET, &reinterpret_cast<sockaddr_in *>(ifa->ifa_addr)->sin_addr,
                                buf, INET_ADDRSTRLEN))
                    info.v4.push_back(buf);
            } else if (ifa->ifa_addr->sa_family == AF_INET6) {
                if (::inet_ntop(AF_INET6, &reinterpret_cast<sockaddr_in6 *>(ifa->ifa_addr)->sin6_addr,
                                buf, INET6_ADDRSTRLEN)) {
                    // 链路本地地址补 scope 后缀(与 ip addr 输出一致, 如 fe80::1%3)
                    if (reinterpret_cast<sockaddr_in6 *>(ifa->ifa_addr)->sin6_scope_id)
                        info.v6.push_back(std::string(buf) + "%" +
                                          std::to_string(reinterpret_cast<sockaddr_in6 *>(ifa->ifa_addr)->sin6_scope_id));
                    else
                        info.v6.push_back(buf);
                }
            }
        }
        ::freeifaddrs(ifa_list);
    }

    // 2) /sys/class/net: operstate / MAC / MTU / ARPHRD 类型
    if (DIR *d = ::opendir("/sys/class/net")) {
        struct dirent *de;
        while ((de = ::readdir(d)) != nullptr) {
            if (de->d_name[0] == '.') continue;
            const std::string name = de->d_name;
            const std::string base = "/sys/class/net/" + name;
            IfInfo &info = ifaces[name];
            { std::ifstream f(base + "/operstate"); std::getline(f, info.operstate); info.operstate = Trim(info.operstate); }
            { std::ifstream f(base + "/address");   std::getline(f, info.mac);      info.mac = Trim(info.mac); }
            { std::ifstream f(base + "/mtu"); f >> info.mtu; }
            { std::ifstream f(base + "/type"); long t = 0; if (f >> t) info.type = t; }
        }
        ::closedir(d);
    }

    // 3) /proc/net/dev: 收发字节与错误包(rx bytes packets errs drop fifo frame compressed multicast
    //    tx bytes packets errs ...)
    {
        std::ifstream f("/proc/net/dev");
        std::string line;
        std::getline(f, line); std::getline(f, line);  // 丢弃两行表头
        while (std::getline(f, line)) {
            auto cp = line.find(':');
            if (cp == std::string::npos) continue;
            const std::string name = Trim(line.substr(0, cp));
            if (name.empty()) continue;
            std::istringstream iss(line.substr(cp + 1));
            unsigned long long c[16] = {0};
            for (int i = 0; i < 16 && (iss >> c[i]); ++i) {}
            IfStat s;
            s.rx = c[0]; s.rx_err = c[2]; s.tx = c[8]; s.tx_err = c[10];
            ifaces[name].st = s;
        }
    }

    std::ostringstream os;
    os << "{\"type\":\"net_list\",\"data\":{\"ifaces\":[";
    bool first = true;
    for (const auto &kv : ifaces) {
        const std::string &name = kv.first;
        const IfInfo &n = kv.second;
        if (!first) os << ",";
        first = false;
        os << "{\"name\":\"" << JsonEscape(name) << "\""
           << ",\"up\":" << (n.up ? "true" : "false")
           << ",\"running\":" << (n.running ? "true" : "false")
           << ",\"loopback\":" << (n.loopback ? "true" : "false")
           << ",\"operstate\":\"" << JsonEscape(n.operstate) << "\""
           << ",\"mac\":\"" << JsonEscape(n.mac) << "\""
           << ",\"mtu\":" << n.mtu
           << ",\"type\":" << n.type
           << ",\"v4\":[";
        for (size_t i = 0; i < n.v4.size(); ++i) {
            if (i) os << ",";
            os << "\"" << JsonEscape(n.v4[i]) << "\"";
        }
        os << "],\"v6\":[";
        for (size_t i = 0; i < n.v6.size(); ++i) {
            if (i) os << ",";
            os << "\"" << JsonEscape(n.v6[i]) << "\"";
        }
        os << "],\"rx\":" << n.st.rx
           << ",\"tx\":" << n.st.tx
           << ",\"rx_err\":" << n.st.rx_err
           << ",\"tx_err\":" << n.st.tx_err << "}";
    }
    os << "]}}";
    bridge.broadcastFrame(os.str());
}

// ── 网络原始输出(等价 ip addr 命令行文本) ─────────────────────────────────
void PublishNetRaw(WebBridge &bridge)
{
    std::string out;
    std::vector<std::string> v = {"/usr/sbin/ip", "addr"};
    if (::access(v[0].c_str(), X_OK) != 0) v[0] = "/usr/bin/ip";
    if (::access(v[0].c_str(), X_OK) != 0) v[0] = "/bin/ip";
    if (::access(v[0].c_str(), X_OK) != 0) v[0] = "ip";
    RunShell(v, &out);
    std::ostringstream os;
    os << "{\"type\":\"net_raw\",\"data\":{\"lines\":[";
    std::istringstream iss(out);
    std::string line;
    bool first = true;
    while (std::getline(iss, line)) {
        if (!first) os << ",";
        first = false;
        os << "\"" << JsonEscape(line) << "\"";
    }
    os << "]}}";
    bridge.broadcastFrame(os.str());
}

// ── 设备管理器(/dev 顶层枚举, lstat 分类) ─────────────────────────────────
void PublishDevList(WebBridge &bridge)
{
    struct DevEntry {
        std::string name, type, link;
        unsigned major = 0, minor = 0;
        long long size = 0;
        long mtime = 0;
    };
    std::vector<DevEntry> entries;
    if (DIR *d = ::opendir("/dev")) {
        struct dirent *de;
        while ((de = ::readdir(d)) != nullptr) {
            if (de->d_name[0] == '.') continue;
            const std::string path = std::string("/dev/") + de->d_name;
            struct stat lst {};
            if (::lstat(path.c_str(), &lst) != 0) continue;
            DevEntry e;
            e.name = de->d_name;
            if (S_ISCHR(lst.st_mode)) e.type = "char";
            else if (S_ISBLK(lst.st_mode)) e.type = "block";
            else if (S_ISDIR(lst.st_mode)) e.type = "dir";
            else if (S_ISLNK(lst.st_mode)) e.type = "link";
            else if (S_ISFIFO(lst.st_mode)) e.type = "fifo";
            else if (S_ISSOCK(lst.st_mode)) e.type = "sock";
            else e.type = "file";
            if (S_ISCHR(lst.st_mode) || S_ISBLK(lst.st_mode)) {
                e.major = ::major(lst.st_rdev);
                e.minor = ::minor(lst.st_rdev);
            }
            e.size = static_cast<long long>(lst.st_size);
            e.mtime = static_cast<long>(lst.st_mtime);
            if (e.type == "link") {
                char buf[1024];
                ssize_t n = ::readlink(path.c_str(), buf, sizeof(buf) - 1);
                if (n > 0) { buf[n] = '\0'; e.link = buf; }
            }
            entries.push_back(std::move(e));
        }
        ::closedir(d);
    }
    std::sort(entries.begin(), entries.end(),
              [](const DevEntry &a, const DevEntry &b) { return a.name < b.name; });

    std::ostringstream os;
    os << "{\"type\":\"dev_list\",\"data\":{\"devs\":[";
    bool first = true;
    for (const auto &e : entries) {
        if (!first) os << ",";
        first = false;
        os << "{\"name\":\"" << JsonEscape(e.name) << "\",\"type\":\"" << e.type << "\""
           << ",\"major\":" << e.major << ",\"minor\":" << e.minor
           << ",\"size\":" << e.size
           << ",\"mtime\":" << e.mtime
           << ",\"link\":\"" << JsonEscape(e.link) << "\"}";
    }
    os << "]}}";
    bridge.broadcastFrame(os.str());
}

// ── 服务内容读取(用于编辑) ─────────────────────────────────────────────────
void PublishServiceFile(WebBridge &bridge, const std::string &unit)
{
    std::string name = unit;
    if (name.size() < 8 || name.substr(name.size() - 8) != ".service") name += ".service";
    std::string path = "/etc/systemd/system/" + name;
    std::ifstream f(path);
    std::ostringstream oss;
    oss << f.rdbuf();
    std::ostringstream os;
    os << "{\"type\":\"svc_file\",\"data\":{"
       << "\"unit\":\"" << JsonEscape(name) << "\","
       << "\"content\":\"" << JsonEscape(oss.str()) << "\"}}";
    bridge.broadcastFrame(os.str());
}

// 处理 "svc <op>" 命令; 返回 true 表示已消费(不转发 ROS)
bool HandleServiceCommand(WebBridge &bridge, const std::string &text)
{
    // 精确匹配 "svc <子命令>"
    if (text != "svc" && text.rfind("svc ", 0) != 0) return false;
    std::string op = (text == "svc") ? "status" : Trim(text.substr(4));

    // ── 新扩展: list / file / create / delete ──
    if (op == "list") {
        std::thread([&bridge] { PublishServiceList(bridge); }).detach();
        return true;
    }
    if (op.rfind("file ", 0) == 0) {
        std::string unit = Trim(op.substr(5));
        std::thread([&bridge, unit] { PublishServiceFile(bridge, unit); }).detach();
        return true;
    }
    if (op.rfind("log ", 0) == 0) {
        std::string unit = Trim(op.substr(4));
        if (!unit.empty()) {
            std::thread([&bridge, unit] {
                std::string out;
                std::vector<std::string> v = {"/usr/bin/journalctl", "-u", unit, "-n", "500", "--no-pager"};
                if (::access(v[0].c_str(), X_OK) != 0) v[0] = "journalctl";
                RunShell(v, &out);
                std::ostringstream os;
                os << "{\"type\":\"svc_log\",\"data\":{\"unit\":\"" << JsonEscape(unit) << "\",\"lines\":[";
                std::istringstream iss(out);
                std::string line;
                bool first = true;
                while (std::getline(iss, line)) {
                    if (!first) os << ",";
                    first = false;
                    os << "\"" << JsonEscape(line) << "\"";
                }
                os << "]}}";
                bridge.broadcastFrame(os.str());
            }).detach();
        }
        return true;
    }
    if (op.rfind("create ", 0) == 0) {
        // create <unit>\n<content>
        std::string rest = op.substr(7);
        auto nl = rest.find('\n');
        std::string unit = (nl != std::string::npos) ? Trim(rest.substr(0, nl)) : Trim(rest);
        std::string content = (nl != std::string::npos) ? rest.substr(nl + 1) : "";
        if (!unit.empty()) {
            if (unit.size() < 8 || unit.substr(unit.size() - 8) != ".service") unit += ".service";
            std::string path = "/etc/systemd/system/" + unit;
            std::ofstream f(path);
            f << content;
            f.close();
            SystemCtl("daemon-reload", nullptr, "");
        }
        std::thread([&bridge] { PublishServiceList(bridge); }).detach();
        return true;
    }
    if (op.rfind("delete ", 0) == 0) {
        std::string unit = Trim(op.substr(7));
        if (!unit.empty()) {
            if (unit.size() < 8 || unit.substr(unit.size() - 8) != ".service") unit += ".service";
            std::string path = "/etc/systemd/system/" + unit;
            ::unlink(path.c_str());
            SystemCtl("daemon-reload", nullptr, "");
        }
        std::thread([&bridge] { PublishServiceList(bridge); }).detach();
        return true;
    }
    if (op.rfind("save ", 0) == 0) {
        // save <unit>\n<content>
        std::string rest = op.substr(5);
        auto nl = rest.find('\n');
        std::string unit = (nl != std::string::npos) ? Trim(rest.substr(0, nl)) : Trim(rest);
        std::string content = (nl != std::string::npos) ? rest.substr(nl + 1) : "";
        if (!unit.empty()) {
            if (unit.size() < 8 || unit.substr(unit.size() - 8) != ".service") unit += ".service";
            std::string path = "/etc/systemd/system/" + unit;
            std::ofstream f(path);
            f << content;
            f.close();
            SystemCtl("daemon-reload", nullptr, "");
        }
        std::thread([&bridge, unit] { PublishServiceFile(bridge, unit); }).detach();
        return true;
    }

    // ── 支持任意服务: op 可能是 "start xxx.service" ──
    // 解析 op 和可选的 unit
    std::string unit = kUnitName;
    auto sp = op.find(' ');
    if (sp != std::string::npos) {
        std::string real_op = Trim(op.substr(0, sp));
        std::string extra = Trim(op.substr(sp + 1));
        if (!extra.empty()) unit = extra;
        op = real_op;
    }

    static const std::vector<std::string> kOps =
        {"status", "start", "stop", "restart", "enable", "disable"};
    bool known = false;
    for (const auto &k : kOps) if (op == k) { known = true; break; }
    if (!known) {
        PublishServiceStatus(bridge, op, false, "unknown svc op: " + op, false);
        return true;
    }

    if (op == "status") {
        // 查询很快, 但仍放到独立线程避免阻塞 WS net loop(systemctl 偶发卡顿)
        std::thread([&bridge, unit] {
            if (unit == kUnitName) PublishServiceStatus(bridge, "status", true, "", false);
            else {
                std::string out;
                SystemCtl("is-active", &out, unit);
                std::string active = Trim(out);
                SystemCtl("is-enabled", &out, unit);
                std::string enabled = Trim(out);
                std::ostringstream os;
                os << "{\"type\":\"svc_status\",\"data\":{"
                   << "\"unit\":\"" << JsonEscape(unit) << "\","
                   << "\"installed\":true,"
                   << "\"active\":\"" << JsonEscape(active) << "\","
                   << "\"enabled\":\"" << JsonEscape(enabled) << "\","
                   << "\"op\":\"status\",\"ok\":true,\"error\":\"\",\"busy\":false}}";
                bridge.broadcastFrame(os.str());
            }
        }).detach();
        return true;
    }

    // 变更类操作串行化: restart 优雅停机可达十余秒
    bool expected = false;
    if (!g_svc_busy.compare_exchange_strong(expected, true)) {
        PublishServiceStatus(bridge, op, false, "另一个服务操作正在执行,请稍候", true);
        return true;
    }
    std::thread([&bridge, op, unit] {
        // 先广播一次 busy, 前端按钮进入等待态
        PublishServiceStatus(bridge, op, true, "", true);
        std::string out;
        int rc = SystemCtl(op, &out, unit);
        if (op == "stop") {
            SystemCtl("reset-failed", nullptr, unit);
            rc = 0;
        }
        if ((op == "start" || op == "restart") && rc == 0 && unit == kUnitName)
            std::this_thread::sleep_for(std::chrono::seconds(6));
        PublishServiceStatus(bridge, op, rc == 0,
                             rc == 0 ? "" : ("systemctl " + op + " 失败(rc=" + std::to_string(rc) + "): " + out),
                             false);
        g_svc_busy.store(false);
    }).detach();
    return true;
}

// 处理 "sysinfo" / "ps" 命令
bool HandleSysCommand(WebBridge &bridge, const std::string &text)
{
    if (text == "sysinfo") {
        std::thread([&bridge] { PublishSysInfo(bridge); }).detach();
        return true;
    }
    if (text == "syslog" || text.rfind("syslog ", 0) == 0) {
        // 系统启动以来的日志 journalctl -b
        std::string arg = (text == "syslog") ? "" : Trim(text.substr(7));
        int lines = 2000;
        if (!arg.empty()) lines = std::atoi(arg.c_str());
        if (lines <= 0) lines = 2000;
        if (lines > 10000) lines = 10000;
        std::thread([&bridge, lines] {
            std::string out;
            std::vector<std::string> v = {"/usr/bin/journalctl", "-b", "--no-pager", "-n", std::to_string(lines)};
            if (::access(v[0].c_str(), X_OK) != 0) v[0] = "journalctl";
            RunShell(v, &out);
            std::ostringstream os;
            os << "{\"type\":\"syslog\",\"data\":{\"lines\":[";
            std::istringstream iss(out);
            std::string line;
            bool first = true;
            while (std::getline(iss, line)) {
                if (!first) os << ",";
                first = false;
                os << "\"" << JsonEscape(line) << "\"";
            }
            os << "]}}";
            bridge.broadcastFrame(os.str());
        }).detach();
        return true;
    }
    if (text == "ps" || text.rfind("ps ", 0) == 0) {
        std::string op = (text == "ps") ? "list" : Trim(text.substr(3));
        if (op == "list") {
            std::thread([&bridge] { PublishProcessList(bridge); }).detach();
            return true;
        }
        if (op.rfind("kill ", 0) == 0) {
            int pid = std::atoi(Trim(op.substr(5)).c_str());
            if (pid > 0) ::kill(pid, SIGTERM);
            std::thread([&bridge] { PublishProcessList(bridge); }).detach();
            return true;
        }
        if (op.rfind("kill9 ", 0) == 0) {
            int pid = std::atoi(Trim(op.substr(6)).c_str());
            if (pid > 0) ::kill(pid, SIGKILL);
            std::thread([&bridge] { PublishProcessList(bridge); }).detach();
            return true;
        }
        if (op.rfind("start ", 0) == 0) {
            std::string cmd = Trim(op.substr(6));
            if (!cmd.empty()) {
                pid_t pid = ::fork();
                if (pid == 0) {
                    ::setsid();
                    ::execl("/bin/sh", "sh", "-c", cmd.c_str(), (char *)nullptr);
                    ::_exit(127);
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            std::thread([&bridge] { PublishProcessList(bridge); }).detach();
            return true;
        }
    }
    // 网络管理: net list(结构化接口表) / net raw(ip addr 原始输出)
    if (text == "net" || text.rfind("net ", 0) == 0) {
        std::string op = (text == "net") ? "list" : Trim(text.substr(4));
        if (op == "raw") {
            std::thread([&bridge] { PublishNetRaw(bridge); }).detach();
        } else {  // 默认 list
            std::thread([&bridge] { PublishNetList(bridge); }).detach();
        }
        return true;
    }
    // 设备管理器: /dev 顶层枚举
    if (text == "dev" || text.rfind("dev ", 0) == 0) {
        std::thread([&bridge] { PublishDevList(bridge); }).detach();
        return true;
    }
    return false;
}

// ════════════════════════════════════════════════════════════════════════════
//  遥控学习 / 克隆(CH340 USB 串口,独立线程,与 200Hz 控制环完全隔离)
//
//  硬件: CH340 等 USB 串口。系统里可能有多个 CH340(无明显序列号,
//        by-id 软链会撞名指向同一个 ttyUSB),因此不再固定端口:
//        1) 枚举 /dev/ttyUSB*(排除 ttyACM 等其它设备),全部以 9600 8N1 打开;
//        2) 哪一路出现 3 字节合法帧,就把它锁定为接收器端口并持久化;
//        3) 发送/学习优先使用已锁定的端口,重启后先按上次端口打开再等帧校正。
//  协议: 接收 = 其它遥控器发出的 3 字节帧;发送(克隆)= 前置 00 03 共 5 字节。
//  持久化: <项目根>/config/rc_codes.json(web_server 以 WEB_ROOT 的上一级为项目根)。
//  帧收集: poll + 50ms 帧间隔超时(>=50ms 无新字节视为一帧结束),恰 3 字节才算码。
// ════════════════════════════════════════════════════════════════════════════
constexpr const char *kRcDevById = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0";
constexpr const char *kRcCodesRel = "/config/rc_codes.json";
constexpr int kRcFrameBytes = 3;       // 有效帧长度
constexpr int kRcGapMs = 50;           // 帧间隔超时(ms)
constexpr int kRcRepeatGapMs = 200;    // 连续发送间隔(ms)
constexpr int kRcReopenMs = 5000;      // 设备不可用时的重试打开周期(ms)
constexpr int kRcMaxRepeat = 100;      // 单次连发上限

struct RcEntry {
    int id = 0;
    std::string name;
    unsigned char b[3] = {0, 0, 0};
    long sends = 0;
    std::string time;
};

std::mutex g_rc_mutex;                  // 保护下方 g_rc_* 全部可变状态
std::vector<RcEntry> g_rc_entries;      // 已学码列表
int g_rc_next_id = 1;
bool g_rc_learning = false;             // 学习开关
bool g_rc_has_capture = false;          // 是否有待保存捕获
unsigned char g_rc_capture[3] = {0, 0, 0};
long g_rc_last_id = -1;                 // 最近一次发送过的条目 id(-1=无)
std::map<std::string, int> g_rc_ports;  // 已打开的候选串口(真实路径 -> fd)
int g_rc_fd = -1;                       // 活动(接收器)端口 fd,<0=尚未锁定
std::string g_rc_dev_path;              // 活动端口真实路径(""=未锁定)
std::string g_rc_dev_pref;              // 持久化的优先端口(上次锁定的接收器)
std::string g_rc_dev_err;               // 最近一次打开失败/未锁定原因(""=正常)
std::atomic<bool> g_rc_run{false};
std::thread g_rc_thread;
std::string g_rc_codes_path;            // rc_codes.json 绝对路径
std::atomic<WebBridge *> g_rc_bridge{nullptr};  // 供平台 ops 同步执行 rc 指令

// 3 字节(或杂帧前若干字节)格式化为 "50 3C 7A"
std::string RcHex(const unsigned char *b, int n)
{
    char buf[32];
    int off = 0;
    for (int i = 0; i < n && i < 8 && off < (int)sizeof(buf) - 4; ++i)
        off += std::snprintf(buf + off, sizeof(buf) - off, i ? " %02X" : "%02X", b[i]);
    buf[off] = '\0';
    return buf;
}

std::string RcNowString()
{
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
    return buf;
}

// ── 极简 JSON 取值/转义(仅用于本文件自写的 rc_codes.json,不追求通用) ──
std::string RcJsonUnescape(const std::string &s)
{
    std::string o;
    o.reserve(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) {
            char c = s[++i];
            switch (c) {
                case 'n': o += '\n'; break;
                case 'r': o += '\r'; break;
                case 't': o += '\t'; break;
                case 'u': {
                    if (i + 4 < s.size()) {
                        long v = std::strtol(s.substr(i + 1, 4).c_str(), nullptr, 16);
                        if (v < 0x80) o += char(v);
                        else if (v < 0x800) { o += char(0xC0 | (v >> 6)); o += char(0x80 | (v & 0x3F)); }
                        else { o += char(0xE0 | (v >> 12)); o += char(0x80 | ((v >> 6) & 0x3F)); o += char(0x80 | (v & 0x3F)); }
                        i += 4;
                    }
                    break;
                }
                default: o += c;
            }
        } else o += s[i];
    }
    return o;
}

// 在 obj(单个 JSON 对象文本)中取字符串键
std::string RcJsonStr(const std::string &obj, const std::string &key, const std::string &def = "")
{
    std::string pat = "\"" + key + "\"";
    auto p = obj.find(pat);
    if (p == std::string::npos) return def;
    p = obj.find(':', p + pat.size());
    if (p == std::string::npos) return def;
    p = obj.find('"', p + 1);
    if (p == std::string::npos) return def;
    std::string raw;
    for (size_t i = p + 1; i < obj.size(); ++i) {
        if (obj[i] == '\\') { raw += obj[i]; if (i + 1 < obj.size()) raw += obj[++i]; continue; }
        if (obj[i] == '"') break;
        raw += obj[i];
    }
    return RcJsonUnescape(raw);
}

long RcJsonNum(const std::string &obj, const std::string &key, long def = 0)
{
    std::string pat = "\"" + key + "\"";
    auto p = obj.find(pat);
    if (p == std::string::npos) return def;
    p = obj.find(':', p + pat.size());
    if (p == std::string::npos) return def;
    return std::strtol(obj.c_str() + p + 1, nullptr, 10);
}

// 严格解析 hex → 3 字节:允许空格/逗号/冒号/短横/下划线/点作分隔,大小写不限;
// 去掉分隔符后必须恰好 6 个十六进制字符(即 3 字节,每字节 0~255),否则返回 false。
bool RcParseHex(const std::string &s, unsigned char out[3])
{
    std::string hex;
    hex.reserve(6);
    for (char c : s) {
        unsigned char uc = (unsigned char)c;
        if (std::isxdigit(uc)) hex += (char)std::toupper(uc);
        else if (std::isspace(uc) || c == ',' || c == ':' || c == '-' || c == '_' || c == '.')
            continue;                          // 允许的分隔符
        else return false;                     // 出现非十六进制/非分隔字符
    }
    if (hex.size() != 6) return false;         // 必须恰好 3 字节
    for (int i = 0; i < 3; ++i)
        out[i] = (unsigned char)std::strtol(hex.substr(i * 2, 2).c_str(), nullptr, 16);
    return true;
}

// 落盘(调用者须持有 g_rc_mutex)
bool RcSaveFileLocked()
{
    if (g_rc_codes_path.empty()) return false;
    auto slash = g_rc_codes_path.rfind('/');
    if (slash != std::string::npos) ::mkdir(g_rc_codes_path.substr(0, slash).c_str(), 0755);
    std::ofstream f(g_rc_codes_path);
    if (!f) return false;
    f << "{\n  \"dev\": \"" << JsonEscape(g_rc_dev_pref) << "\",\n"
      << "  \"next_id\": " << g_rc_next_id << ",\n  \"entries\": [\n";
    for (size_t i = 0; i < g_rc_entries.size(); ++i) {
        const RcEntry &e = g_rc_entries[i];
        f << "    {\"id\": " << e.id
          << ", \"name\": \"" << JsonEscape(e.name) << "\""
          << ", \"hex\": \"" << RcHex(e.b, 3) << "\""
          << ", \"sends\": " << e.sends
          << ", \"time\": \"" << JsonEscape(e.time) << "\"}";
        if (i + 1 < g_rc_entries.size()) f << ",";
        f << "\n";
    }
    f << "  ]\n}\n";
    return true;
}

// 载入(调用者须持有 g_rc_mutex)。解析失败/文件缺失均视为空表,不报错
void RcLoadFileLocked()
{
    g_rc_entries.clear();
    g_rc_next_id = 1;
    std::ifstream f(g_rc_codes_path);
    if (!f) return;
    std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    g_rc_dev_pref = RcJsonStr(text, "dev");  // 上次锁定的接收器端口(可为空)
    auto pos = text.find("\"entries\"");
    if (pos == std::string::npos) return;
    pos = text.find('[', pos);
    if (pos == std::string::npos) return;
    size_t i = pos + 1;
    while (i < text.size()) {
        while (i < text.size() && (std::isspace((unsigned char)text[i]) || text[i] == ',')) ++i;
        if (i >= text.size() || text[i] == ']') break;
        if (text[i] != '{') { ++i; continue; }
        int depth = 0;
        size_t start = i;
        while (i < text.size()) {
            if (text[i] == '{') ++depth;
            else if (text[i] == '}') { --depth; if (depth == 0) { ++i; break; } }
            ++i;
        }
        std::string obj = text.substr(start, i - start);
        RcEntry e;
        e.id = (int)RcJsonNum(obj, "id", 0);
        e.name = RcJsonStr(obj, "name");
        e.sends = RcJsonNum(obj, "sends", 0);
        e.time = RcJsonStr(obj, "time");
        if (!RcParseHex(RcJsonStr(obj, "hex"), e.b)) continue;
        if (e.id <= 0) e.id = g_rc_next_id;
        g_rc_entries.push_back(e);
        if (e.id >= g_rc_next_id) g_rc_next_id = e.id + 1;
    }
}

// 软链规范化成真实设备路径(不存在时原样返回),用于去重:
// by-id 软链与 /dev/ttyUSB0 指向同一设备,不能重复打开。
std::string RcCanonPath(const std::string &p)
{
    char real[PATH_MAX];
    if (::realpath(p.c_str(), real) == nullptr) return p;
    return real;
}

// 候选端口: 持久化端口优先,其次 by-id 软链,最后 /dev/ttyUSB*(已排序)
std::vector<std::string> RcCandidatePaths()
{
    std::vector<std::string> v;
    auto add = [&v](const std::string &raw) {
        if (raw.empty()) return;
        std::string p = RcCanonPath(raw);
        if (std::find(v.begin(), v.end(), p) == v.end()) v.push_back(p);
    };
    add(g_rc_dev_pref);
    add(kRcDevById);
    std::vector<std::string> usb;
    if (DIR *d = ::opendir("/dev")) {
        struct dirent *de;
        while ((de = ::readdir(d)) != nullptr) {
            std::string n = de->d_name;
            if (n.rfind("ttyUSB", 0) == 0) usb.push_back("/dev/" + n);
        }
        ::closedir(d);
    }
    std::sort(usb.begin(), usb.end());
    for (const auto &p : usb) add(p);
    return v;
}

// 打开一路候选端口(9600 8N1 raw)。返回错误描述(""=成功)
std::string RcOpenPortLocked(const std::string &path)
{
    if (::access(path.c_str(), R_OK | W_OK) != 0)
        return path + ": " + std::strerror(errno);
    int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return path + ": " + std::strerror(errno);
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        std::string e = path + ": tcgetattr: " + std::strerror(errno);
        ::close(fd);
        return e;
    }
    ::cfmakeraw(&tio);                 // raw 模式
    ::cfsetispeed(&tio, B9600);
    ::cfsetospeed(&tio, B9600);        // 9600 8N1
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;           // 关闭硬件流控
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        std::string e = path + ": tcsetattr: " + std::strerror(errno);
        ::close(fd);
        return e;
    }
    ::tcflush(fd, TCIOFLUSH);
    g_rc_ports[path] = fd;
    std::cout << "[web_server] rc: 候选串口 " << path << " 已打开" << std::endl;
    return "";
}

// 同步候选端口集合(打开新增,关闭已拔出),并确定当前活动端口(调用者须持锁)
void RcSyncPortsLocked()
{
    auto cands = RcCandidatePaths();
    std::vector<std::string> errs;
    // 关闭已消失的端口
    for (auto it = g_rc_ports.begin(); it != g_rc_ports.end();) {
        if (::access(it->first.c_str(), F_OK) != 0) {
            if (g_rc_fd == it->second) { g_rc_fd = -1; g_rc_dev_path.clear(); }
            ::close(it->second);
            std::cout << "[web_server] rc: 串口消失 " << it->first << std::endl;
            it = g_rc_ports.erase(it);
        } else ++it;
    }
    // 打开新增端口(被其它进程独占的会失败,记入 errs)
    for (const auto &p : cands) {
        if (g_rc_ports.count(p)) continue;
        std::string e = RcOpenPortLocked(p);
        if (!e.empty()) errs.push_back(e);
    }
    // 活动端口: 已锁定的保持;否则优先持久化端口;只有一路候选时直接采用
    if (g_rc_fd < 0) {
        auto it = g_rc_ports.find(g_rc_dev_pref);
        if (it != g_rc_ports.end()) {
            g_rc_fd = it->second;
            g_rc_dev_path = it->first;
        } else if (g_rc_ports.size() == 1) {
            g_rc_fd = g_rc_ports.begin()->second;
            g_rc_dev_path = g_rc_ports.begin()->first;
        }
    }
    if (!g_rc_ports.empty() && g_rc_fd >= 0) {
        g_rc_dev_err.clear();
    } else if (!g_rc_ports.empty()) {
        g_rc_dev_err = "已打开 " + std::to_string(g_rc_ports.size()) +
                       " 个串口,尚未锁定接收器:按一下遥控器(或开启学习)即可自动识别";
    } else {
        g_rc_dev_err.clear();
        for (size_t i = 0; i < errs.size(); ++i) {
            if (i) g_rc_dev_err += " | ";
            g_rc_dev_err += errs[i];
        }
        if (g_rc_dev_err.empty())
            g_rc_dev_err = "未找到 /dev/ttyUSB* 串口(遥控接收器未插入?)";
    }
}

// 统一结果回报
// tl_* 记录最近一次同步执行的结果,供平台 ops 调用方读取
thread_local bool        tl_rc_have = false;
thread_local bool        tl_rc_ok = false;
thread_local std::string tl_rc_action;
thread_local std::string tl_rc_msg;

void RcResult(WebBridge *bridge, bool ok, const char *action, const std::string &msg)
{
    tl_rc_have = true;
    tl_rc_ok = ok;
    tl_rc_action = action;
    tl_rc_msg = msg;
    std::ostringstream os;
    os << "{\"type\":\"rc_result\",\"ok\":" << (ok ? "true" : "false")
       << ",\"action\":\"" << action << "\",\"msg\":\"" << JsonEscape(msg) << "\"}";
    bridge->broadcastFrame(os.str());
}

std::string RcListDataJson()
{
    std::ostringstream os;
    os << "{\"entries\":[";
    {
        std::lock_guard<std::mutex> lk(g_rc_mutex);
        bool first = true;
        for (const auto &e : g_rc_entries) {
            if (!first) os << ",";
            first = false;
            os << "{\"id\":" << e.id << ",\"name\":\"" << JsonEscape(e.name)
               << "\",\"hex\":\"" << RcHex(e.b, 3) << "\",\"sends\":" << e.sends
               << ",\"time\":\"" << JsonEscape(e.time) << "\"}";
        }
    }
    os << "]}";
    return os.str();
}

void RcPublishList(WebBridge *bridge)
{
    const std::string data = RcListDataJson();
    {
        std::lock_guard<std::mutex> lk(g_rc_mutex);
        std::fprintf(stderr, "[rc] list entries=%zu\n", g_rc_entries.size());
    }
    bridge->broadcastFrame("{\"type\":\"rc_list\",\"data\":" + data + "}");
}

std::string RcInfoDataJson()
{
    int fd_val, count;
    bool learning = false, cap = false;
    std::string dev, err, pref;
    std::vector<std::string> ports;
    unsigned char capb[3] = {0, 0, 0};
    {
        std::lock_guard<std::mutex> lk(g_rc_mutex);
        fd_val = g_rc_fd; dev = g_rc_dev_path; err = g_rc_dev_err; pref = g_rc_dev_pref;
        learning = g_rc_learning; cap = g_rc_has_capture;
        std::memcpy(capb, g_rc_capture, 3);
        count = (int)g_rc_entries.size();
        for (const auto &kv : g_rc_ports) ports.push_back(kv.first);
    }
    std::ostringstream os;
    os << "{\"available\":" << (fd_val >= 0 ? "true" : "false") << ","
       << "\"dev\":\"" << JsonEscape(dev) << "\","
       << "\"pref\":\"" << JsonEscape(pref) << "\","
       << "\"ports\":[";
    for (size_t i = 0; i < ports.size(); ++i) {
        if (i) os << ",";
        os << "\"" << JsonEscape(ports[i]) << "\"";
    }
    os << "],"
       << "\"baud\":9600,"
       << "\"learning\":" << (learning ? "true" : "false") << ","
       << "\"count\":" << count << ","
       << "\"has_capture\":" << (cap ? "true" : "false") << ","
       << "\"capture_hex\":\"" << (cap ? RcHex(capb, 3) : "") << "\","
       << "\"error\":\"" << JsonEscape(err) << "\"}";
    return os.str();
}

void RcPublishInfo(WebBridge *bridge)
{
    bridge->broadcastFrame("{\"type\":\"rc_info\",\"data\":" + RcInfoDataJson() + "}");
}

// 写一帧 00 03 b0 b1 b2 并 flush。返回是否成功
bool RcWriteFrame(const unsigned char b[3])
{
    unsigned char frame[5] = {0x00, 0x03, b[0], b[1], b[2]};
    std::lock_guard<std::mutex> lk(g_rc_mutex);
    if (g_rc_fd < 0) return false;
    ssize_t n = ::write(g_rc_fd, frame, sizeof(frame));
    if (n != (ssize_t)sizeof(frame)) return false;
    ::tcdrain(g_rc_fd);  // 等待字节全部发出
    return true;
}

// 连发一帧 count 次(interval 200ms);entry_id>0 时累计发送次数并落盘
void RcSendBytes(WebBridge *bridge, const unsigned char b[3], int count,
                 const std::string &label, long entry_id)
{
    for (int i = 0; i < count; ++i) {
        if (!g_rc_run.load()) return;
        if (!RcWriteFrame(b)) {
            std::string err;
            {
                std::lock_guard<std::mutex> lk(g_rc_mutex);
                err = g_rc_dev_err;
            }
            RcResult(bridge, false, "send",
                     "串口未锁定/不可用,发送失败:" +
                         (err.empty() ? std::string("请先按一下遥控器或开启学习自动识别接收器端口")
                                      : err));
            RcPublishInfo(bridge);
            return;
        }
        if (i + 1 < count) std::this_thread::sleep_for(std::chrono::milliseconds(kRcRepeatGapMs));
    }
    if (entry_id > 0) {
        std::lock_guard<std::mutex> lk(g_rc_mutex);
        g_rc_last_id = entry_id;
        for (auto &e : g_rc_entries) if (e.id == entry_id) { e.sends += count; break; }
        RcSaveFileLocked();
    }
    RcResult(bridge, true, "send", (label.empty() ? std::string("帧") : label) +
                                 " 已发送 " + std::to_string(count) + " 次");
    RcPublishList(bridge);
}

// 一帧结束后的处理(仅学习模式记录并推送)。
// 若该端口发来合法 3 字节帧,则锁定它为接收器端口并持久化。
// 返回 true 表示活动端口发生了变化(调用方据此刷新 info)。
bool RcProcessFrame(WebBridge *bridge, const std::vector<unsigned char> &buf,
                    const std::string &port)
{
    int n = (int)buf.size();
    bool learning, changed = false;
    {
        std::lock_guard<std::mutex> lk(g_rc_mutex);
        learning = g_rc_learning;
        if (n == kRcFrameBytes) {
            auto it = g_rc_ports.find(port);
            if (it != g_rc_ports.end() && g_rc_fd != it->second) {  // 换端口: 锁定新接收器
                g_rc_fd = it->second;
                g_rc_dev_path = port;
                g_rc_dev_pref = port;
                g_rc_dev_err.clear();
                RcSaveFileLocked();
                changed = true;
            }
            if (g_rc_learning) {
                g_rc_has_capture = true;
                std::memcpy(g_rc_capture, buf.data(), kRcFrameBytes);
                learning = true;
            }
        }
    }
    if (changed) {
        std::cout << "[web_server] rc: 锁定接收器串口 " << port << std::endl;
        std::fprintf(stderr, "[rc] locked dev=%s\n", port.c_str());
    }
    if (!learning) return changed;  // 非学习模式不推送捕获帧
    std::ostringstream os;
    os << "{\"type\":\"rc_capture\",\"raw\":" << (n == kRcFrameBytes ? "false" : "true")
       << ",\"len\":" << n << ",\"hex\":\"" << RcHex(buf.data(), n) << "\"}";
    bridge->broadcastFrame(os.str());
    return changed;
}

// 串口线程:候选端口全部 poll 读帧 + 50ms 帧间隔 + 热插拔自愈
void RcSerialThread(WebBridge *bridge)
{
    std::map<std::string, std::vector<unsigned char>> bufs;  // 每个端口独立的帧缓冲
    auto last_sync = std::chrono::steady_clock::now() - std::chrono::milliseconds(kRcReopenMs);
    while (g_rc_run.load()) {
        {   // 周期同步端口集合(打开新插入的,清理已拔出的)
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            auto now = std::chrono::steady_clock::now();
            if (now - last_sync >= std::chrono::milliseconds(kRcReopenMs)) {
                last_sync = now;
                RcSyncPortsLocked();
            }
        }
        std::vector<std::pair<std::string, int>> ports;
        {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            for (const auto &kv : g_rc_ports) ports.emplace_back(kv.first, kv.second);
        }
        if (ports.empty()) { std::this_thread::sleep_for(std::chrono::milliseconds(200)); continue; }

        std::vector<struct pollfd> pfds(ports.size());
        for (size_t i = 0; i < ports.size(); ++i) {
            pfds[i].fd = ports[i].second;
            pfds[i].events = POLLIN;
            pfds[i].revents = 0;
        }
        int pr = ::poll(pfds.data(), pfds.size(), kRcGapMs);

        std::vector<std::string> dead;
        bool changed = false;
        if (pr > 0) {
            for (size_t i = 0; i < ports.size(); ++i) {
                const std::string &path = ports[i].first;
                if (pfds[i].revents & POLLIN) {
                    unsigned char tmp[64];
                    ssize_t n = ::read(pfds[i].fd, tmp, sizeof(tmp));
                    if (n > 0) {
                        auto &b = bufs[path];
                        b.insert(b.end(), tmp, tmp + n);
                        if (b.size() > 256) {  // 异常长流兜底
                            if (RcProcessFrame(bridge, b, path)) changed = true;
                            b.clear();
                        }
                    } else if (n <= 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                        dead.push_back(path + ": " + std::strerror(errno));
                    }
                } else if (pfds[i].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                    dead.push_back(path + ": 设备断开(POLLERR/HUP)");
                }
            }
        }
        if (pr == 0) {  // 50ms 无新字节: 各端口缓冲均视为一帧结束
            for (auto &kv : bufs) {
                if (kv.second.empty()) continue;
                if (RcProcessFrame(bridge, kv.second, kv.first)) changed = true;
            }
            bufs.clear();
        } else if (pr > 0) {
            // 有数据端口停下时也要在下一个超时窗口收尾; 这里仅在无新数据的端口上检查
            for (auto &kv : bufs) {
                auto it = std::find_if(ports.begin(), ports.end(),
                                       [&kv](const std::pair<std::string, int> &p) {
                                           return p.first == kv.first;
                                       });
                if (it == ports.end()) continue;
                size_t idx = size_t(it - ports.begin());
                if (!(pfds[idx].revents & POLLIN) && !kv.second.empty()) {
                    if (RcProcessFrame(bridge, kv.second, kv.first)) changed = true;
                    kv.second.clear();
                }
            }
        }
        if (!dead.empty()) {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            for (const std::string &d : dead) {
                auto colon = d.find(':');
                std::string path = d.substr(0, colon);
                auto it = g_rc_ports.find(path);
                if (it == g_rc_ports.end()) continue;
                if (g_rc_fd == it->second) { g_rc_fd = -1; g_rc_dev_path.clear(); }
                ::close(it->second);
                g_rc_ports.erase(it);
                bufs.erase(path);
                g_rc_dev_err = "读错误/设备断开 " + d;
                std::cout << "[web_server] rc: " << g_rc_dev_err << std::endl;
            }
            changed = true;
        }
        if (changed) RcPublishInfo(bridge);
        if (!g_rc_run.load()) break;
    }
    std::lock_guard<std::mutex> lk(g_rc_mutex);
    for (auto &kv : g_rc_ports) ::close(kv.second);
    g_rc_ports.clear();
    g_rc_fd = -1;
    g_rc_dev_path.clear();
}

// 从 "hh hh hh [次数]" 解析 raw 命令参数
bool RcParseRawArgs(const std::string &rest, unsigned char b[3], int &count)
{
    std::vector<std::string> toks;
    std::istringstream iss(rest);
    std::string t;
    while (iss >> t) toks.push_back(t);
    count = 1;
    if (toks.size() == 4) {
        bool numeric = !toks[3].empty();
        for (char c : toks[3]) if (!std::isdigit((unsigned char)c)) numeric = false;
        if (numeric && RcParseHex(toks[0] + " " + toks[1] + " " + toks[2], b)) {
            count = std::atoi(toks[3].c_str());
            return true;
        }
    }
    if (toks.size() == 3) return RcParseHex(toks[0] + " " + toks[1] + " " + toks[2], b);
    return RcParseHex(rest, b);
}

// 处理 "rc <op>" 命令;返回 true 表示已消费(不转发 ROS)
bool HandleRcCommand(WebBridge &bridge, const std::string &text)
{
    if (text.rfind("rc ", 0) != 0) return false;
    std::fprintf(stderr, "[rc] cmd='%s'\n", text.c_str());
    std::string op = Trim(text.substr(3));

    if (op == "info") { RcPublishInfo(&bridge); return true; }
    if (op == "list") { RcPublishList(&bridge); return true; }

    if (op == "learn on" || op == "learn off") {
        bool on = (op == "learn on");
        { std::lock_guard<std::mutex> lk(g_rc_mutex); g_rc_learning = on; }
        RcResult(&bridge, true, "learn", on ? "学习已开启,触发遥控器即可捕获" : "学习已停止");
        RcPublishInfo(&bridge);
        return true;
    }

    if (op == "save" || op.rfind("save ", 0) == 0) {
        std::string rest = Trim(op.substr(4));
        // 名称 = 第一个参数(支持引号包裹空格);其后可选 3 字节 hex(用于保存前端点选的某条捕获)
        std::string name, hexArg;
        if (!rest.empty() && (rest.front() == '"' || rest.front() == '\'')) {
            char q = rest.front();
            auto e = rest.find(q, 1);
            if (e == std::string::npos) name = rest.substr(1);
            else { name = rest.substr(1, e - 1); hexArg = Trim(rest.substr(e + 1)); }
        } else {
            auto sp = rest.find(' ');
            name = (sp == std::string::npos) ? rest : rest.substr(0, sp);
            hexArg = (sp == std::string::npos) ? "" : Trim(rest.substr(sp + 1));
        }
        unsigned char chosen[3] = {0, 0, 0};
        bool haveHex = false;
        bool ok = false;
        std::string err;
        if (name.empty()) {
            err = "缺少名称,用法: rc save <名称>";
        } else if (!hexArg.empty() && !(haveHex = RcParseHex(hexArg, chosen))) {
            err = "附加的 hex 参数无效: " + hexArg;
        } else {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            if (!haveHex) {  // 未显式给 hex:落盘最近一条待保存捕获
                if (!g_rc_has_capture) err = "没有待保存捕获,请先开启学习并触发遥控";
                else { std::memcpy(chosen, g_rc_capture, 3); haveHex = true; }
            }
            if (haveHex) {
                RcEntry e;
                e.id = g_rc_next_id++;
                e.name = name;
                std::memcpy(e.b, chosen, 3);
                e.sends = 0;
                e.time = RcNowString();
                g_rc_entries.push_back(e);
                if (RcSaveFileLocked()) { g_rc_has_capture = false; ok = true; }
                else { g_rc_entries.pop_back(); g_rc_next_id--; err = "写入 " + g_rc_codes_path + " 失败"; }
            }
        }
        RcResult(&bridge, ok, "save", ok ? ("已保存: " + name + " [" + RcHex(chosen, 3) + "]") : err);
        if (ok) { RcPublishList(&bridge); RcPublishInfo(&bridge); }
        return true;
    }

    if (op.rfind("del ", 0) == 0) {
        int id = std::atoi(Trim(op.substr(4)).c_str());
        bool ok = false;
        std::string err;
        {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            for (auto it = g_rc_entries.begin(); it != g_rc_entries.end(); ++it) {
                if (it->id == id) { g_rc_entries.erase(it); RcSaveFileLocked(); ok = true; break; }
            }
            if (!ok) err = "未找到 id=" + std::to_string(id);
        }
        RcResult(&bridge, ok, "del", ok ? ("已删除 id=" + std::to_string(id)) : err);
        RcPublishList(&bridge);
        return true;
    }

    if (op.rfind("rename ", 0) == 0) {
        std::string rest = Trim(op.substr(7));
        auto sp = rest.find(' ');
        int id = std::atoi(rest.substr(0, sp == std::string::npos ? rest.size() : sp).c_str());
        std::string name = (sp == std::string::npos) ? "" : Trim(rest.substr(sp + 1));
        if (name.size() >= 2 && ((name.front() == '"' && name.back() == '"') ||
                                 (name.front() == '\'' && name.back() == '\'')))
            name = name.substr(1, name.size() - 2);
        bool ok = false;
        std::string err;
        if (name.empty()) err = "缺少新名称,用法: rc rename <id> <名称>";
        else {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            for (auto &e : g_rc_entries) {
                if (e.id == id) {
                    e.name = name;
                    ok = RcSaveFileLocked();
                    if (!ok) err = "写盘失败";
                    break;
                }
            }
            if (!ok && err.empty()) err = "未找到 id=" + std::to_string(id);
        }
        RcResult(&bridge, ok, "rename", ok ? ("已重命名为 " + name) : err);
        RcPublishList(&bridge);
        return true;
    }

    if (op.rfind("hex ", 0) == 0) {
        // 修改已存在条目的 hex(不改 sends 计数语义)
        std::string rest = Trim(op.substr(4));
        auto sp = rest.find(' ');
        int id = std::atoi(rest.substr(0, sp == std::string::npos ? rest.size() : sp).c_str());
        std::string hexArg = (sp == std::string::npos) ? "" : Trim(rest.substr(sp + 1));
        unsigned char nb[3] = {0, 0, 0};
        bool ok = false;
        std::string err;
        if (hexArg.empty()) err = "缺少 hex,用法: rc hex <id> <hh hh hh>";
        else if (!RcParseHex(hexArg, nb)) err = "非法 hex(须恰好 3 字节,如 50 3C 7A): " + hexArg;
        else {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            for (auto &e : g_rc_entries) {
                if (e.id == id) {
                    unsigned char old[3];
                    std::memcpy(old, e.b, 3);
                    std::memcpy(e.b, nb, 3);
                    if (RcSaveFileLocked()) ok = true;
                    else { std::memcpy(e.b, old, 3); err = "写盘失败"; }
                    break;
                }
            }
            if (!ok && err.empty()) err = "未找到 id=" + std::to_string(id);
        }
        RcResult(&bridge, ok, "hex", ok ? ("id=" + std::to_string(id) + " 已更新为 " + RcHex(nb, 3)) : err);
        if (ok) RcPublishList(&bridge);
        return true;
    }

    if (op.rfind("send ", 0) == 0) {
        std::string rest = Trim(op.substr(5));
        auto sp = rest.find(' ');
        int id = std::atoi(rest.substr(0, sp == std::string::npos ? rest.size() : sp).c_str());
        int count = (sp == std::string::npos) ? 1 : std::atoi(Trim(rest.substr(sp + 1)).c_str());
        if (count < 1) count = 1;
        if (count > kRcMaxRepeat) count = kRcMaxRepeat;
        unsigned char b[3];
        std::string name;
        bool found = false;
        {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            for (const auto &e : g_rc_entries)
                if (e.id == id) { std::memcpy(b, e.b, 3); name = e.name; found = true; break; }
        }
        if (!found) { RcResult(&bridge, false, "send", "未找到 id=" + std::to_string(id)); return true; }
        std::thread([&bridge, id, count, name, c0 = b[0], c1 = b[1], c2 = b[2]] {
            unsigned char bb[3] = {c0, c1, c2};
            RcSendBytes(&bridge, bb, count, name, id);
        }).detach();
        return true;
    }

    if (op == "last" || op.rfind("last ", 0) == 0) {
        int count = (op == "last") ? 1 : std::atoi(Trim(op.substr(5)).c_str());
        if (count < 1) count = 1;
        if (count > kRcMaxRepeat) count = kRcMaxRepeat;
        unsigned char b[3] = {0, 0, 0};
        std::string name;
        long id = -1;
        {
            std::lock_guard<std::mutex> lk(g_rc_mutex);
            if (g_rc_last_id >= 0) {
                id = g_rc_last_id;
                for (const auto &e : g_rc_entries)
                    if (e.id == g_rc_last_id) { std::memcpy(b, e.b, 3); name = e.name; break; }
            }
        }
        if (id < 0) { RcResult(&bridge, false, "last", "尚无发送记录"); return true; }
        std::thread([&bridge, id, count, name, c0 = b[0], c1 = b[1], c2 = b[2]] {
            unsigned char bb[3] = {c0, c1, c2};
            RcSendBytes(&bridge, bb, count, name, id);
        }).detach();
        return true;
    }

    if (op.rfind("raw ", 0) == 0) {
        unsigned char b[3];
        int count = 1;
        if (!RcParseRawArgs(Trim(op.substr(4)), b, count)) {
            RcResult(&bridge, false, "raw", "需要 3 个字节,用法: rc raw 50 3C 7A [次数]");
            return true;
        }
        if (count < 1) count = 1;
        if (count > kRcMaxRepeat) count = kRcMaxRepeat;
        std::string label = RcHex(b, 3);
        std::thread([&bridge, count, label, c0 = b[0], c1 = b[1], c2 = b[2]] {
            unsigned char bb[3] = {c0, c1, c2};
            RcSendBytes(&bridge, bb, count, label, -1);
        }).detach();
        return true;
    }

    RcResult(&bridge, false, "unknown", "未知 rc 子命令: " + op);
    return true;
}

// ════════════════════════════════════════════════════════════════════════════
//  设备标识(SN)/ 平台地址(Web「关于」页可编辑,持久化 config/device.json)
//
//  SN 在平台侧是设备唯一识别码(robots.sn UNIQUE)。首次启动若既无配置文件
//  也无 JXG_BRIDGE_SN 环境变量,则按硬件指纹(CPU 序列号 + machine-id + MAC)
//  生成 "JXG-XXXXXXXX" 并落盘,保证不同设备互不重复。
//  修改 SN/地址后热重启平台桥线程(无需重启整个 Web 服务)。
// ════════════════════════════════════════════════════════════════════════════
constexpr const char *kDeviceCfgRel = "/config/device.json";

struct DeviceCfg
{
    std::string sn;
    std::string host;
    int         port = 0;      // 0=未配置；不再回退默认 9000
};

std::mutex              g_dev_mu;    // 保护 g_dev_cfg / g_dev_path / g_bridge_cfg
DeviceCfg               g_dev_cfg;
std::string             g_dev_path;
platform_bridge::Config g_bridge_cfg;
bool                    g_bridge_enabled = true;
std::mutex              g_bridge_apply_mu;   // Stop+Start 串行化
platform_bridge::VelFn     g_bridge_vel;
platform_bridge::CommandFn g_bridge_cmd;

// 从扁平 JSON 中取字符串字段(仅用于本配置文件,值不含转义)
std::string DevJsonStr(const std::string &j, const std::string &key)
{
    const std::string k = "\"" + key + "\"";
    size_t p = j.find(k);
    if (p == std::string::npos) return "";
    p = j.find(':', p + k.size());
    if (p == std::string::npos) return "";
    size_t q = j.find('"', p + 1);
    if (q == std::string::npos) return "";
    size_t e = j.find('"', q + 1);
    if (e == std::string::npos) return "";
    return j.substr(q + 1, e - q - 1);
}

// 端口既可能是字符串也可能是数字:数字时 DevJsonStr 取不到,这里兜底解析裸数字
bool DevJsonInt(const std::string &j, const std::string &key, int *out)
{
    const std::string text = DevJsonStr(j, key);
    if (!text.empty()) { *out = std::atoi(text.c_str()); return true; }
    const std::string k = "\"" + key + "\"";
    size_t p = j.find(k);
    if (p == std::string::npos) return false;
    p = j.find(':', p + k.size());
    if (p == std::string::npos) return false;
    ++p;
    while (p < j.size() && (j[p] == ' ' || j[p] == '\t')) ++p;
    size_t e = p;
    while (e < j.size() && (std::isdigit((unsigned char)j[e]) || j[e] == '-')) ++e;
    if (e == p) return false;
    *out = std::atoi(j.substr(p, e - p).c_str());
    return true;
}

bool LoadDeviceCfgFile(const std::string &path, DeviceCfg *out)
{
    std::ifstream ifs(path);
    if (!ifs) return false;
    std::ostringstream os;
    os << ifs.rdbuf();
    const std::string j = os.str();
    DeviceCfg d;
    d.sn   = DevJsonStr(j, "sn");
    d.host = DevJsonStr(j, "host");
    int pv = 0;
    if (DevJsonInt(j, "port", &pv) && pv > 0 && pv < 65536) d.port = pv;
    if (d.sn.empty() || d.host.empty()) return false;
    *out = d;
    return true;
}

// 原子写入(tmp -> rename),失败返回 false
bool SaveDeviceCfgFile(const std::string &path, const DeviceCfg &cfg)
{
    const std::string tmp = path + ".tmp";
    {
        std::ofstream ofs(tmp, std::ios::trunc);
        if (!ofs) return false;
        ofs << "{\"sn\":\"" << JsonEscape(cfg.sn) << "\",\"host\":\""
            << JsonEscape(cfg.host) << "\",\"port\":" << cfg.port << "}\n";
        ofs.flush();
        if (!ofs) return false;
    }
    if (::rename(tmp.c_str(), path.c_str()) != 0) return false;
    return true;
}

unsigned long long Fnv1a64(const std::string &s)
{
    unsigned long long h = 1469598103934665603ULL;
    for (unsigned char c : s)
    {
        h ^= c;
        h *= 1099511628211ULL;
    }
    return h;
}

// 读取第一处 "Serial" 行(/proc/cpuinfo,树莓派等 ARM 板有唯一 CPU 序列号)
std::string CpuSerial()
{
    std::ifstream ifs("/proc/cpuinfo");
    if (!ifs) return "";
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.rfind("Serial", 0) != 0) continue;
        size_t c = line.find(':');
        if (c == std::string::npos) continue;
        std::string v = line.substr(c + 1);
        size_t a = v.find_first_not_of(" \t");
        if (a == std::string::npos) continue;
        return Trim(v);
    }
    return "";
}

std::string FileFirstLine(const std::string &path)
{
    std::ifstream ifs(path);
    if (!ifs) return "";
    std::string line;
    std::getline(ifs, line);
    return Trim(line);
}

// 遍历 /sys/class/net 取第一块非 lo 网卡的 MAC
std::string FirstMac()
{
    DIR *d = ::opendir("/sys/class/net");
    if (!d) return "";
    std::vector<std::string> names;
    while (dirent *e = ::readdir(d))
    {
        std::string n = e->d_name;
        if (n == "lo" || n.empty()) continue;
        names.push_back(n);
    }
    ::closedir(d);
    std::sort(names.begin(), names.end());
    for (const auto &n : names)
    {
        std::string mac = FileFirstLine("/sys/class/net/" + n + "/address");
        if (!mac.empty()) return mac;
    }
    return "";
}

// 按硬件指纹生成唯一 SN(JXG-XXXXXXXX)
std::string GenUniqueSn()
{
    const std::string fp = CpuSerial() + "|" + FileFirstLine("/etc/machine-id") + "|" + FirstMac();
    char hex[16];
    std::snprintf(hex, sizeof hex, "%08llX", Fnv1a64(fp) & 0xFFFFFFFFULL);
    return std::string("JXG-") + hex;
}

bool ValidSn(const std::string &s)
{
    if (s.size() < 1 || s.size() > 32) return false;
    for (unsigned char c : s)
    {
        if (!(std::isalnum(c) || c == '.' || c == '_' || c == '-')) return false;
    }
    return true;
}

bool ValidHost(const std::string &s)
{
    if (s.size() < 1 || s.size() > 64) return false;
    for (unsigned char c : s)
    {
        if (!(std::isalnum(c) || c == '.' || c == '-' || c == '_' || c == ':')) return false;
    }
    return true;
}

// 启动时解析配置:配置文件优先,其次环境变量,最后自动生成唯一 SN 并落盘
void ResolveDeviceCfg(platform_bridge::Config &cfg, bool env_sn)
{
    DeviceCfg d;
    if (LoadDeviceCfgFile(g_dev_path, &d))
    {
        cfg.sn   = d.sn;
        cfg.host = d.host;
        cfg.port = d.port;
        std::printf("[platform] 设备配置: %s (sn=%s host=%s port=%d)\n",
                    g_dev_path.c_str(), cfg.sn.c_str(), cfg.host.c_str(), cfg.port);
    }
    else
    {
        if (!env_sn) cfg.sn = GenUniqueSn();
        d.sn = cfg.sn;
        d.host = cfg.host;
        d.port = cfg.port;
        if (d.host.empty() || d.port <= 0)
        {
            // 取消“参数保底回退”:没有显式合法的地址/端口就不猜默认值
            std::printf("[platform] 缺少设备配置且未显式提供平台地址/端口，"
                        "已取消默认 9000 回退，桥接不会启动\n");
        }
        else if (SaveDeviceCfgFile(g_dev_path, d))
            std::printf("[platform] 已生成设备配置 %s (sn=%s host=%s port=%d)\n",
                        g_dev_path.c_str(), d.sn.c_str(), d.host.c_str(), d.port);
        else
            std::printf("[platform] 设备配置写入失败: %s\n", g_dev_path.c_str());
    }
    {
        std::lock_guard<std::mutex> lk(g_dev_mu);
        g_dev_cfg = d;
    }
}

// GET /api/devcfg
std::string DevCfgJson()
{
    DeviceCfg d;
    std::string path;
    {
        std::lock_guard<std::mutex> lk(g_dev_mu);
        d = g_dev_cfg;
        path = g_dev_path;
    }
    std::ostringstream os;
    os << "{\"ok\":true,\"sn\":\"" << JsonEscape(d.sn)
       << "\",\"host\":\"" << JsonEscape(d.host)
       << "\",\"port\":" << d.port
       << ",\"connected\":" << (platform_bridge::Connected() ? "true" : "false")
       << ",\"token\":\"" << JsonEscape(platform_bridge::PlatformToken())
       << "\",\"platform_url\":\"" << JsonEscape(platform_bridge::PlatformHttpUrl()) << "\""
       << ",\"enabled\":" << (g_bridge_enabled ? "true" : "false")
       << ",\"config_path\":\"" << JsonEscape(path) << "\"}";
    return os.str();
}

// POST /api/devcfg?gen=1  → 生成新 SN(不保存)
// 大脑与小脑同 SN 双链路接入平台,SN 变更须在小脑侧执行,大脑拒绝生成。
std::string DevCfgGen()
{
    if (IsBrainRole())
        return "{\"ok\":false,\"error\":\"大脑与小脑同 SN 双链路，请在小脑侧生成或手动填写\"}";
    return "{\"ok\":true,\"sn\":\"" + JsonEscape(GenUniqueSn()) + "\"}";
}

// POST /api/devcfg?sn=..&host=..&port=..  → 校验、落盘并热重启平台桥
std::string DevCfgSave(const std::string &sn0, const std::string &host0,
                       const std::string &port0)
{
    const std::string sn   = Trim(sn0);
    const std::string host = Trim(host0);
    const std::string port = Trim(port0);
    if (!ValidSn(sn))
        return "{\"ok\":false,\"error\":\"SN 非法:1-32 位字母/数字/._-\"}";
    if (!ValidHost(host))
        return "{\"ok\":false,\"error\":\"平台地址非法\"}";
    int p = std::atoi(port.c_str());
    if (p <= 0 || p > 65535)
        return "{\"ok\":false,\"error\":\"端口需为 1-65535\"}";

    DeviceCfg next;
    platform_bridge::Config cfg;
    {
        std::lock_guard<std::mutex> lk(g_dev_mu);
        next = DeviceCfg{sn, host, p};
        if (!SaveDeviceCfgFile(g_dev_path, next))
            return "{\"ok\":false,\"error\":\"写入配置失败\"}";
        g_dev_cfg = next;
        g_bridge_cfg.sn = sn;
        g_bridge_cfg.host = host;
        g_bridge_cfg.port = p;
        // 参数补全后允许桥接重新启动(此前可能因参数缺失被停用)
        g_bridge_enabled = true;
        cfg = g_bridge_cfg;
    }

    // 热重启(Stop 最长阻塞约 3s,放到独立线程,不阻塞 HTTP 响应)
    std::thread([cfg] {
        std::lock_guard<std::mutex> lk(g_bridge_apply_mu);
        platform_bridge::Stop();
        if (g_bridge_enabled) platform_bridge::Start(cfg, g_bridge_vel, g_bridge_cmd);
        std::printf("[platform] 已按新配置重连 %s:%d sn=%s\n",
                    cfg.host.c_str(), cfg.port, cfg.sn.c_str());
    }).detach();

    return "{\"ok\":true,\"applied\":true,\"sn\":\"" + JsonEscape(sn)
         + "\",\"host\":\"" + JsonEscape(host) + "\",\"port\":" + std::to_string(p) + "}";
}
}  // namespace

// 供 platform_bridge ops 使用:执行一条 "rc <子命令>" 并返回状态快照
// 同时仍按原逻辑向所有浏览器广播 rc_result / rc_info / rc_list 帧
std::string RcOpsJson(const std::string &text)
{
    if (IsBrainRole()) return "{\"ok\":false,\"msg\":\"遥控学习为小脑专属功能，大脑不提供\"}";
    WebBridge *bridge = g_rc_bridge.load();
    if (!bridge) return "{\"ok\":false,\"msg\":\"web bridge 未就绪\"}";
    tl_rc_have = false;
    tl_rc_ok = false;
    tl_rc_action.clear();
    tl_rc_msg.clear();
    HandleRcCommand(*bridge, text);
    const bool ok = tl_rc_have ? tl_rc_ok : true;
    std::ostringstream os;
    os << "{\"ok\":" << (ok ? "true" : "false")
       << ",\"action\":\"" << JsonEscape(tl_rc_action) << "\""
       << ",\"msg\":\"" << JsonEscape(tl_rc_msg) << "\""
       << ",\"info\":" << RcInfoDataJson()
       << ",\"list\":" << RcListDataJson() << "}";
    return os.str();
}

// ════════════════════════════════════════════════════════════════════════════
//  CloudBuffer —— Livox 点云 + 里程计 -> 世界系体素累积快照
//
//  移植自 brain_relay.py 的 cloud 逻辑, 参数完全一致:
//    VOXEL=0.05m, MAX_POINTS=120000, FRAME_ONLY=True (每帧清空,只保留最新一帧)
//    SNAPSHOT_HZ=10.0, POSE_TIMEOUT=0.5s, STREAM_TIMEOUT=2.0s
//  订阅 /livox/lidar (CustomMsg, BEST_EFFORT) + /aft_mapped_to_init (Odometry, RELIABLE)
//  用里程计四元数把雷达帧旋转到世界系并平移, 按体素去重, 生成快照供 HTTP 拉取。
// ════════════════════════════════════════════════════════════════════════════
// JT16 and Point-LIO publish little-endian FLOAT32 XYZ PointCloud2.
static std::vector<std::array<float, 3>> ReadJt16Points(const sensor_msgs::msg::PointCloud2 &msg)
{
    const size_t step = msg.point_step;
    if (msg.is_bigendian || step < sizeof(float) || !msg.width || !msg.height ||
        msg.width > msg.row_step / step || msg.height > msg.data.size() / msg.row_step)
        return {};
    std::array<int, 3> offset{-1, -1, -1};
    for (const auto &field : msg.fields) {
        const auto axis = std::string("xyz").find(field.name);
        if (field.name.size() == 1 && axis < offset.size() &&
            field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
            field.count == 1 && field.offset <= step - sizeof(float))
            offset[axis] = static_cast<int>(field.offset);
    }
    if (std::any_of(offset.begin(), offset.end(), [](int n) { return n < 0; }))
        return {};
    constexpr size_t limit = 200000;
    std::vector<std::array<float, 3>> points;
    points.reserve(std::min(limit, size_t(msg.width) * msg.height));
    for (size_t row = 0; row < msg.height && points.size() < limit; ++row)
        for (size_t col = 0; col < msg.width && points.size() < limit; ++col) {
            const auto *data = msg.data.data() + row * msg.row_step + col * step;
            std::array<float, 3> xyz{};
            for (size_t axis = 0; axis < xyz.size(); ++axis)
                std::memcpy(&xyz[axis], data + offset[axis], sizeof(float));
            if (std::all_of(xyz.begin(), xyz.end(), [](float v) { return std::isfinite(v); }) &&
                (xyz[0] != 0 || xyz[1] != 0 || xyz[2] != 0))
                points.push_back(xyz);
        }
    return points;
}

class CloudBuffer
{
public:
    static constexpr double VOXEL          = 0.05;
    static constexpr size_t MAX_POINTS      = 120000;
    static constexpr bool   FRAME_ONLY      = true;
    static constexpr double SNAPSHOT_HZ     = 10.0;
    static constexpr double POSE_TIMEOUT    = 0.5;
    static constexpr double STREAM_TIMEOUT  = 2.0;

    CloudBuffer() = default;

    // 由 web_server_main.cpp 的 brain_role 块在创建订阅时注入 node 指针
    void SetNode(std::shared_ptr<rclcpp::Node> n) { node_ = std::move(n); }

    void OnOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        std::lock_guard<std::mutex> g(mu_);
        const auto &p = msg->pose.pose.position;
        const auto &o = msg->pose.pose.orientation;
        px_ = p.x; py_ = p.y; pz_ = p.z;
        ox_ = o.x; oy_ = o.y; oz_ = o.z; ow_ = o.w;
        has_pose_ = true;
        pose_mono_ = SteadyNow();
    }

    void OnCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        if (msg->header.frame_id != "camera_init") return;
        const double mono = SteadyNow();
        {
            std::lock_guard<std::mutex> g(mu_);
            cloud_mono_ = mono;
            ++frame_count_;
            if (hz_mono_ < 0.0) hz_mono_ = mono;
            ++hz_count_;
            if (mono - hz_mono_ >= 1.0) {
                hz_ = hz_count_ / (mono - hz_mono_);
                hz_count_ = 0;
                hz_mono_ = mono;
            }
            if (!accumulating_) return;
        }
        struct FramePt { int64_t key; float wx, wy, wz; };
        std::vector<FramePt> frame;
        for (const auto &[x, y, z] : ReadJt16Points(*msg)) {
            const double qx = std::floor(x / VOXEL) + 4096;
            const double qy = std::floor(y / VOXEL) + 4096;
            const double qz = std::floor(z / VOXEL) + 4096;
            if (qx < 0 || qx >= 8192 || qy < 0 || qy >= 8192 || qz < 0 || qz >= 8192) continue;
            const int64_t key = (int64_t(qx) << 26) | (int64_t(qy) << 13) | int64_t(qz);
            frame.push_back({key, x, y, z});
        }
        if (frame.empty()) return;

        const double wall = SystemNow();
        std::lock_guard<std::mutex> g(mu_);
        frames_++;
        if (FRAME_ONLY) { acc_.clear(); order_.clear(); }
        for (const auto &fp : frame) {
            if (acc_.find(fp.key) == acc_.end()) {
                acc_[fp.key] = {fp.wx, fp.wy, fp.wz};
                order_.push_back(fp.key);
                if (acc_.size() > MAX_POINTS && !order_.empty()) {
                    acc_.erase(order_.front());
                    order_.erase(order_.begin());
                }
            }
        }
        if (mono - last_build_ >= 1.0 / SNAPSHOT_HZ) {
            last_build_ = mono;
            BuildSnapshotLocked(wall, mono);
        }
    }

    mission_bridge::CloudBinResult GetBin()
    {
        mission_bridge::CloudBinResult res;
        std::vector<float> snap;
        double st;
        bool ok;
        {
            std::lock_guard<std::mutex> g(mu_);
            snap = snapshot_;
            st = snap_ts_;
            ok = ComputeOkLocked();
            res.error_meta = BuildMetaLocked();
        }
        if (!ok) { res.ok = false; return res; }
        res.count = (int)(snap.size() / 3);
        res.ts = st;
        res.data.assign(reinterpret_cast<const char *>(snap.data()),
                        snap.size() * sizeof(float));
        res.ok = true;
        return res;
    }

    std::string GetMeta()
    {
        std::lock_guard<std::mutex> g(mu_);
        return BuildMetaLocked();
    }

    // 雷达链路状态（外设状态页用）: 帧率 / 累计帧数 / 最近一帧与最近位姿的时效
    struct LinkStatus
    {
        bool   has_cloud = false;
        double cloud_age = -1.0;
        double pose_age  = -1.0;
        double hz        = 0.0;
        long long frames = 0;
    };

    LinkStatus GetLinkStatus()
    {
        std::lock_guard<std::mutex> g(mu_);
        const double now = SteadyNow();
        LinkStatus st;
        st.has_cloud = cloud_mono_ >= 0.0;
        st.cloud_age = st.has_cloud ? now - cloud_mono_ : -1.0;
        st.pose_age  = pose_mono_ >= 0.0 ? now - pose_mono_ : -1.0;
        st.hz        = hz_;
        st.frames    = frame_count_;
        return st;
    }

    // 量化版本: origin=包围盒最小点, 每点 int16, 单位 unit 毫米;
    // mode=1 原始量化, mode=2 再 zstd 压缩。跨公网/4G 拉取时体积约为 1/2 ~ 1/4。
    mission_bridge::CloudBinResult GetBinPacked(int mode)
    {
        mission_bridge::CloudBinResult res;
        std::vector<float> snap;
        double st = 0.0;
        bool ok = false;
        {
            std::lock_guard<std::mutex> g(mu_);
            snap = snapshot_;
            st = snap_ts_;
            ok = ComputeOkLocked();
            res.error_meta = BuildMetaLocked();
        }
        if (!ok || snap.empty()) { res.ok = false; return res; }

        double mn[3] = {snap[0], snap[1], snap[2]};
        double mx[3] = {mn[0], mn[1], mn[2]};
        for (size_t i = 3; i + 2 < snap.size(); i += 3) {
            for (int k = 0; k < 3; ++k) {
                const double v = snap[i + k];
                if (v < mn[k]) mn[k] = v;
                if (v > mx[k]) mx[k] = v;
            }
        }
        double span_mm = 0.0;
        for (int k = 0; k < 3; ++k)
            span_mm = std::max(span_mm, (mx[k] - mn[k]) * 1000.0);
        int unit = 1;                                  // 毫米
        if (span_mm / unit > 32000.0) unit = 10;       // 厘米
        if (span_mm / unit > 32000.0) unit = 100;      // 分米(极端大场景)

        const size_t n = snap.size() / 3;
        std::vector<int16_t> q(n * 3);
        for (size_t i = 0; i < n; ++i) {
            for (int k = 0; k < 3; ++k) {
                long v = std::lround((snap[i * 3 + k] - mn[k]) * 1000.0 / unit);
                if (v < 0) v = 0;
                if (v > 32767) v = 32767;
                q[i * 3 + k] = static_cast<int16_t>(v);
            }
        }
        res.count = static_cast<int>(n);
        res.ts = st;

        if (mode == 2) {
            const size_t bound = ZSTD_compressBound(q.size() * sizeof(int16_t));
            std::string out;
            out.resize(bound);
            const size_t got = ZSTD_compress(&out[0], bound, q.data(),
                                             q.size() * sizeof(int16_t), 3);
            if (ZSTD_isError(got)) {
                res.ok = false;
                res.error_meta = "{\"ok\":false,\"error\":\"zstd 压缩失败\"}";
                return res;
            }
            out.resize(got);
            res.data = std::move(out);
        } else {
            res.data.assign(reinterpret_cast<const char *>(q.data()),
                            q.size() * sizeof(int16_t));
        }
        char hdr[256];
        std::snprintf(hdr, sizeof(hdr),
                      "X-Cloud-Fmt: %s\r\nX-Cloud-Unit: %d\r\n"
                      "X-Cloud-Origin: %.6f,%.6f,%.6f\r\n",
                      mode == 2 ? "i16z" : "i16", unit, mn[0], mn[1], mn[2]);
        res.headers = hdr;
        res.ok = true;
        return res;
    }

    void Reset()
    {
        std::lock_guard<std::mutex> g(mu_);
        acc_.clear();
        order_.clear();
        snapshot_.clear();
        snap_ts_ = 0.0;
        snap_mono_ = -1.0;
        cloud_mono_ = -1.0;
        last_build_ = 0.0;
        frames_ = 0;
    }

    void SetAccum(bool on)
    {
        std::lock_guard<std::mutex> g(mu_);
        accumulating_ = on;
    }

private:
    struct Pt { float x, y, z; };

    std::mutex mu_;
    std::unordered_map<int64_t, Pt> acc_;
    std::vector<int64_t> order_;          // 插入顺序, 用于 FIFO 淘汰 (匹配 OrderedDict)
    std::vector<float> snapshot_;         // xyz 交错
    double snap_ts_    = 0.0;             // 快照墙钟时间
    double snap_mono_  = -1.0;            // 快照单调时间
    double cloud_mono_ = -1.0;            // 最近一帧点云单调时间
    // 点云帧率统计（与 NavPoseBuffer 同一口径: 1s 窗口）
    long long frame_count_ = 0;
    double hz_       = 0.0;
    double hz_mono_  = -1.0;
    int    hz_count_ = 0;
    double pose_mono_  = -1.0;            // 最近位姿单调时间
    double last_build_ = 0.0;
    int    frames_     = 0;
    bool   accumulating_ = true;
    // 最近位姿
    double px_ = 0, py_ = 0, pz_ = 0;
    double ox_ = 0, oy_ = 0, oz_ = 0, ow_ = 1.0;
    bool   has_pose_ = false;
    std::shared_ptr<rclcpp::Node> node_;

    static double SteadyNow()
    {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    static double SystemNow()
    {
        return std::chrono::duration<double>(
                   std::chrono::system_clock::now().time_since_epoch())
            .count();
    }

    void BuildSnapshotLocked(double wall, double mono)
    {
        snapshot_.clear();
        snapshot_.reserve(acc_.size() * 3);
        for (const auto &kv : acc_) {
            snapshot_.push_back(kv.second.x);
            snapshot_.push_back(kv.second.y);
            snapshot_.push_back(kv.second.z);
        }
        snap_ts_ = wall;
        snap_mono_ = mono;
    }

    bool ComputeOkLocked() const
    {
        const double now = SteadyNow();
        const double age = (snap_mono_ >= 0.0) ? now - snap_mono_ : -1.0;
        const double cloud_age = (cloud_mono_ >= 0.0) ? now - cloud_mono_ : -1.0;
        const double pose_age = (pose_mono_ >= 0.0) ? now - pose_mono_ : -1.0;
        const double age_gate = (!accumulating_ && cloud_age >= 0.0) ? cloud_age : age;
        auto fresh = [](double v) { return v >= 0.0 && v <= STREAM_TIMEOUT; };
        return !snapshot_.empty() && fresh(age_gate) && fresh(cloud_age) && fresh(pose_age);
    }

    std::string BuildMetaLocked() const
    {
        const double now = SteadyNow();
        const double age = (snap_mono_ >= 0.0) ? now - snap_mono_ : -1.0;
        const double cloud_age = (cloud_mono_ >= 0.0) ? now - cloud_mono_ : -1.0;
        const double pose_age = (pose_mono_ >= 0.0) ? now - pose_mono_ : -1.0;
        const double age_gate = (!accumulating_ && cloud_age >= 0.0) ? cloud_age : age;
        const bool ok = ComputeOkLocked();

        float minx = 0, maxx = 0, miny = 0, maxy = 0, minz = 0, maxz = 0;
        if (!snapshot_.empty()) {
            minx = maxx = snapshot_[0];
            miny = maxy = snapshot_[1];
            minz = maxz = snapshot_[2];
            for (size_t i = 3; i + 2 < snapshot_.size(); i += 3) {
                if (snapshot_[i]     < minx) minx = snapshot_[i];
                if (snapshot_[i]     > maxx) maxx = snapshot_[i];
                if (snapshot_[i + 1] < miny) miny = snapshot_[i + 1];
                if (snapshot_[i + 1] > maxy) maxy = snapshot_[i + 1];
                if (snapshot_[i + 2] < minz) minz = snapshot_[i + 2];
                if (snapshot_[i + 2] > maxz) maxz = snapshot_[i + 2];
            }
        }

        std::ostringstream os;
        os << std::setprecision(6);
        os << "{\"ok\":" << (ok ? "true" : "false")
           << ",\"stale\":" << (ok ? "false" : "true")
           << ",\"count\":" << (int)(snapshot_.size() / 3)
           << ",\"ts\":" << snap_ts_
           << ",\"voxel\":" << VOXEL;
        if (!snapshot_.empty()) {
            os << ",\"bounds\":{"
               << "\"minx\":" << minx << ",\"maxx\":" << maxx
               << ",\"miny\":" << miny << ",\"maxy\":" << maxy
               << ",\"minz\":" << minz << ",\"maxz\":" << maxz << "}";
        } else {
            os << ",\"bounds\":null";
        }
        os << ",\"frames\":" << frames_
           << ",\"accum\":" << (accumulating_ ? "true" : "false");
        auto age_str = [](double v) -> std::string {
            if (v < 0.0) return "null";
            char buf[32]; std::snprintf(buf, sizeof(buf), "%.3f", v); return buf;
        };
        os << ",\"age_s\":" << age_str(age_gate)
           << ",\"snap_age_s\":" << age_str(age)
           << ",\"cloud_age_s\":" << age_str(cloud_age)
           << ",\"pose_age_s\":" << age_str(pose_age)
           << ",\"timeout_s\":" << STREAM_TIMEOUT;
        if (!ok) os << ",\"error\":\"点云尚未就绪或点云/位姿已断流，等待 SLAM 输出\"";
        os << "}";
        return os.str();
    }
};

// ════════════════════════════════════════════════════════════════════════════
//  NavPoseBuffer —— 导航位姿缓存 (/lidar_data, 启动点为原点)
//
//  页面通过 /api/slam/pose 轮询。改用板端订阅而不是 rosbridge 订阅的原因:
//  rosbridge 的 RELIABLE 读端在长时间不确认时会堵住发布端的 KEEP_LAST 队列,
//  表现为“位姿一开始有、过一会儿突然不动”。这里用 best_effort 只取最新一帧。
// ════════════════════════════════════════════════════════════════════════════
class NavPoseBuffer
{
public:
    void OnPose(const ros2_tools::msg::LidarPose::SharedPtr msg)
    {
        std::lock_guard<std::mutex> g(mu_);
        x_ = msg->x; y_ = msg->y; z_ = msg->z; yaw_ = msg->yaw;
        const double now = Now();
        mono_ = now;
        if (hz_mono_ < 0.0) hz_mono_ = now;
        ++hz_count_;
        if (now - hz_mono_ >= 1.0) {
            hz_ = hz_count_ / (now - hz_mono_);
            hz_count_ = 0;
            hz_mono_ = now;
        }
    }

    std::string Json() const
    {
        std::lock_guard<std::mutex> g(mu_);
        if (mono_ < 0.0) return "{\"ok\":false,\"error\":\"等待 /lidar_data\"}";
        const double age = Now() - mono_;
        std::ostringstream os;
        os << "{\"ok\":true,\"x\":" << x_ << ",\"y\":" << y_ << ",\"z\":" << z_
           << ",\"yaw\":" << yaw_ << ",\"age_s\":" << age
           << ",\"hz\":" << hz_
           << ",\"fresh\":" << (age <= 1.0 ? "true" : "false") << "}";
        return os.str();
    }

private:
    static double Now()
    {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    mutable std::mutex mu_;
    double x_ = 0.0, y_ = 0.0, z_ = 0.0, yaw_ = 0.0;
    double mono_ = -1.0;
    double hz_ = 0.0;
    double hz_mono_ = -1.0;
    int hz_count_ = 0;
};

// ════════════════════════════════════════════════════════════════════════════
//  Pc2Buffer —— 直接输出 /livox/lidar_pc2 最新一帧 (不依赖 SLAM 位姿)
//
//  订阅 /livox/lidar_pc2 (sensor_msgs/PointCloud2), 把最新一帧的 xyz 转成
//  float32 交错快照供 HTTP 拉取。与 CloudBuffer 不同: 不做体素累积、不等
//  里程计, 雷达出一帧就能显示。
// ════════════════════════════════════════════════════════════════════════════
class Pc2Buffer
{
public:
    static constexpr size_t MAX_POINTS     = 200000;
    static constexpr double STREAM_TIMEOUT = 2.0;
    void OnPc2(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        if (msg->header.frame_id != "hesai_lidar") return;
        const auto points = ReadJt16Points(*msg);
        std::vector<float> out;
        out.reserve(points.size() * 3);
        for (const auto &point : points)
            out.insert(out.end(), point.begin(), point.end());
        Publish(std::move(out));
    }

private:
    void Publish(std::vector<float> &&out)
    {
        std::lock_guard<std::mutex> g(mu_);
        snap_     = std::move(out);
        snap_ts_  = SystemNow();
        snap_mono_ = SteadyNow();
        frames_++;
    }

public:

    mission_bridge::CloudBinResult GetBin()
    {
        mission_bridge::CloudBinResult res;
        std::vector<float> snap;
        double st;
        bool ok;
        {
            std::lock_guard<std::mutex> g(mu_);
            snap = snap_;
            st   = snap_ts_;
            ok   = ComputeOkLocked();
            res.error_meta = BuildMetaLocked();
        }
        if (!ok) { res.ok = false; return res; }
        res.count = (int)(snap.size() / 3);
        res.ts = st;
        res.data.assign(reinterpret_cast<const char *>(snap.data()),
                        snap.size() * sizeof(float));
        res.ok = true;
        return res;
    }

    std::string GetMeta()
    {
        std::lock_guard<std::mutex> g(mu_);
        return BuildMetaLocked();
    }

private:
    std::mutex mu_;
    std::vector<float> snap_;
    double snap_ts_   = 0.0;
    double snap_mono_ = -1.0;
    int    frames_    = 0;

    static double SteadyNow()
    {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    static double SystemNow()
    {
        return std::chrono::duration<double>(
                   std::chrono::system_clock::now().time_since_epoch())
            .count();
    }

    bool ComputeOkLocked() const
    {
        if (snap_.empty() || snap_mono_ < 0.0) return false;
        return (SteadyNow() - snap_mono_) <= STREAM_TIMEOUT;
    }

    std::string BuildMetaLocked() const
    {
        const double age = (snap_mono_ >= 0.0) ? SteadyNow() - snap_mono_ : -1.0;
        const bool ok = ComputeOkLocked();

        float minx = 0, maxx = 0, miny = 0, maxy = 0, minz = 0, maxz = 0;
        if (!snap_.empty()) {
            minx = maxx = snap_[0];
            miny = maxy = snap_[1];
            minz = maxz = snap_[2];
            for (size_t i = 3; i + 2 < snap_.size(); i += 3) {
                if (snap_[i]     < minx) minx = snap_[i];
                if (snap_[i]     > maxx) maxx = snap_[i];
                if (snap_[i + 1] < miny) miny = snap_[i + 1];
                if (snap_[i + 1] > maxy) maxy = snap_[i + 1];
                if (snap_[i + 2] < minz) minz = snap_[i + 2];
                if (snap_[i + 2] > maxz) maxz = snap_[i + 2];
            }
        }

        std::ostringstream os;
        os << std::setprecision(6);
        os << "{\"ok\":" << (ok ? "true" : "false")
           << ",\"stale\":" << (ok ? "false" : "true")
           << ",\"count\":" << (int)(snap_.size() / 3)
           << ",\"ts\":" << snap_ts_
           << ",\"source\":\"livox/lidar\"";
        if (!snap_.empty()) {
            os << ",\"bounds\":{"
               << "\"minx\":" << minx << ",\"maxx\":" << maxx
               << ",\"miny\":" << miny << ",\"maxy\":" << maxy
               << ",\"minz\":" << minz << ",\"maxz\":" << maxz << "}";
        } else {
            os << ",\"bounds\":null";
        }
        os << ",\"frames\":" << frames_;
        if (age >= 0.0) {
            char buf[32]; std::snprintf(buf, sizeof(buf), "%.3f", age);
            os << ",\"age_s\":" << buf;
        } else {
            os << ",\"age_s\":null";
        }
        os << ",\"timeout_s\":" << STREAM_TIMEOUT;
        if (!ok) os << ",\"error\":\"等待 /lidar_points 首帧\"";
        os << "}";
        return os.str();
    }
};

// ════════════════════════════════════════════════════════════════════════════
//  CameraBuffer —— 相机采集（本进程唯一的采集者）
//
//  订阅:
//    /camera/camera/color/image_rect_raw/compressed  (JPEG)  -> 原图直出, 不重编码
//    /camera/camera/infra1/image_rect_raw            (mono8) -> q82
//    /camera/camera/infra2/image_rect_raw            (mono8) -> q82
//  输出:
//    内存快照 -> GET /api/camera/{state,frame} 与 /api/camera/ir/{state,frame}
//    帧只保留在内存: 不再逐帧写盘(避免 eMMC 磨损与 IO 抖动),
//    /api/camera/* 全部由本进程直接返回。
// ════════════════════════════════════════════════════════════════════════════
namespace
{

struct JpegErrorMgr
{
    jpeg_error_mgr pub;
    jmp_buf jump;
};

void OnJpegError(j_common_ptr cinfo)
{
    longjmp(reinterpret_cast<JpegErrorMgr *>(cinfo->err)->jump, 1);
}

void OnJpegMessage(j_common_ptr, int) {}  // 静默 libjpeg 警告

// 只读 JPEG 头取尺寸, 不做像素解码 (彩色原图直出用)
bool JpegSize(const unsigned char *data, size_t size, int *w, int *h)
{
    jpeg_decompress_struct cinfo;
    JpegErrorMgr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = OnJpegError;
    jerr.pub.emit_message = OnJpegMessage;
    if (setjmp(jerr.jump))
    {
        jpeg_destroy_decompress(&cinfo);
        return false;
    }
    jpeg_create_decompress(&cinfo);
    jpeg_mem_src(&cinfo, data, static_cast<unsigned long>(size));
    if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK)
    {
        jpeg_destroy_decompress(&cinfo);
        return false;
    }
    *w = static_cast<int>(cinfo.image_width);
    *h = static_cast<int>(cinfo.image_height);
    jpeg_destroy_decompress(&cinfo);
    return true;
}

// RGB(3) 或 灰度(1) 像素 -> JPEG
bool EncodeJpeg(const unsigned char *pix, int w, int h, int channels, int quality,
                std::string *out)
{
    jpeg_compress_struct cinfo;
    JpegErrorMgr jerr;
    unsigned char *buf = nullptr;
    unsigned long size = 0;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = OnJpegError;
    jerr.pub.emit_message = OnJpegMessage;
    if (setjmp(jerr.jump))
    {
        jpeg_destroy_compress(&cinfo);
        if (buf) std::free(buf);
        return false;
    }
    jpeg_create_compress(&cinfo);
    jpeg_mem_dest(&cinfo, &buf, &size);
    cinfo.image_width = static_cast<JDIMENSION>(w);
    cinfo.image_height = static_cast<JDIMENSION>(h);
    cinfo.input_components = channels;
    cinfo.in_color_space = (channels == 1) ? JCS_GRAYSCALE : JCS_RGB;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, quality, TRUE);
    jpeg_start_compress(&cinfo, TRUE);
    while (cinfo.next_scanline < cinfo.image_height)
    {
        JSAMPROW rows[1] = {reinterpret_cast<JSAMPROW>(
            const_cast<unsigned char *>(pix) +
            static_cast<size_t>(cinfo.next_scanline) * w * channels)};
        jpeg_write_scanlines(&cinfo, rows, 1);
    }
    jpeg_finish_compress(&cinfo);
    out->assign(reinterpret_cast<const char *>(buf), static_cast<size_t>(size));
    jpeg_destroy_compress(&cinfo);
    std::free(buf);
    return true;
}

// ---- Insight 相机板 (169.254.10.1): 机载发布服务只能通过 HTTP 唤起 ----
// 原逻辑在 web/helmet_camera.py: GET /api/insight-status -> POST /api/insight-start.
// 相机断电/重启后发布者会消失, 必须由这里重新拉起, 否则 /camera/* 永远没有数据。
constexpr const char *kInsightHost = "169.254.10.1";

double NowMs()
{
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool JsonTrue(const std::string &json, const char *key)
{
    const std::string k = std::string("\"") + key + "\"";
    size_t pos = json.find(k);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + k.size());
    if (pos == std::string::npos) return false;
    pos = json.find_first_not_of(" \t\r\n", pos + 1);
    if (pos == std::string::npos) return false;
    return json.compare(pos, 4, "true") == 0;
}

// 极简 HTTP 客户端: 只用于相机板两个白名单接口, 带连接/收发超时
bool HttpSmall(const std::string &method, const std::string &path,
               const std::string &body, int timeout_ms, std::string *resp)
{
    const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(80);
    if (::inet_pton(AF_INET, kInsightHost, &addr.sin_addr) != 1)
    {
        ::close(fd);
        return false;
    }
    bool connected = false;
    if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0)
    {
        connected = true;
    }
    else if (errno == EINPROGRESS)
    {
        pollfd p{fd, POLLOUT, 0};
        if (::poll(&p, 1, timeout_ms) == 1 && !(p.revents & (POLLERR | POLLHUP | POLLNVAL)))
        {
            int err = 0;
            socklen_t len = sizeof(err);
            connected = ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0;
        }
    }
    if (!connected)
    {
        ::close(fd);
        return false;
    }

    std::string req = method + " " + path + " HTTP/1.0\r\nHost: " + kInsightHost +
                      "\r\nConnection: close\r\nContent-Type: application/json\r\n" +
                      "Content-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
    const double deadline = NowMs() + timeout_ms;
    size_t sent = 0;
    while (sent < req.size())
    {
        const ssize_t n = ::send(fd, req.data() + sent, req.size() - sent, MSG_NOSIGNAL);
        if (n > 0) { sent += static_cast<size_t>(n); continue; }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            if (NowMs() > deadline) { ::close(fd); return false; }
            pollfd p{fd, POLLOUT, 0};
            ::poll(&p, 1, 50);
            continue;
        }
        ::close(fd);
        return false;
    }
    resp->clear();
    while (NowMs() <= deadline && resp->size() < 65536)
    {
        pollfd p{fd, POLLIN, 0};
        if (::poll(&p, 1, 50) <= 0) continue;
        char buf[4096];
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n > 0) { resp->append(buf, static_cast<size_t>(n)); continue; }
        if (n == 0) break;
        if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
        break;
    }
    ::close(fd);
    return !resp->empty();
}

// 确保相机机载发布服务处于 enabled; detail 供日志使用
bool EnsureInsightPublisher(std::string *detail)
{
    std::string resp;
    if (!HttpSmall("GET", "/api/insight-status", "", 3000, &resp))
    {
        *detail = "相机不可达 (169.254.10.1)";
        return false;
    }
    if (!JsonTrue(resp, "success"))
    {
        *detail = "相机状态接口拒绝";
        return false;
    }
    if (JsonTrue(resp, "enabled"))
    {
        *detail = "发布服务已在运行";
        return true;
    }
    std::string started;
    if (!HttpSmall("POST", "/api/insight-start", "{}", 5000, &started))
    {
        *detail = "启动发布服务请求失败";
        return false;
    }
    if (!JsonTrue(started, "success"))
    {
        *detail = "启动发布服务被拒绝";
        return false;
    }
    *detail = "已发送启动指令";
    return true;
}

// 相机是 USB 复合设备(CDC-NCM 网卡 enx*): 重新枚举后 ifindex 会变, 而本进程的
// CycloneDDS participant 仍绑在旧接口实例上, 之后永远收不到相机话题(相机管理
// 接口 HTTP 仍正常, 订阅重建也没用)。这里监视 enx* 网卡变化, 确认变化后退出
// 进程, 由 systemd(Restart=always) 拉起; 启动时 EnsureDdsConfig 会按当前网卡
// 重新生成 DDS 配置, 画面自动恢复。
void StartCameraNicWatchdog()
{
    std::thread([] {
        auto scan = []() {
            std::string sig;
            std::error_code ec;
            std::filesystem::directory_iterator it("/sys/class/net", ec);
            if (ec) return sig;
            std::vector<std::string> names;
            for (const auto &e : it) names.push_back(e.path().filename().string());
            std::sort(names.begin(), names.end());
            for (const auto &n : names) {
                if (n.rfind("enx", 0) != 0) continue;   // 只关心 USB 相机网卡
                std::ifstream f("/sys/class/net/" + n + "/ifindex");
                std::string idx;
                std::getline(f, idx);
                sig += n + ":" + idx + ";";
            }
            return sig;
        };
        const std::string last = scan();
        while (!g_shutdown.load()) {
            std::this_thread::sleep_for(std::chrono::seconds(2));
            std::string cur = scan();
            if (cur == last) continue;
            // 连续两次一致才算数, 避免枚举过程中的瞬时抖动触发重启
            std::this_thread::sleep_for(std::chrono::seconds(2));
            if (scan() != cur) continue;
            std::cout << "[web] 相机 USB 网卡变化(" << (last.empty() ? "-" : last)
                      << " -> " << (cur.empty() ? "-" : cur)
                      << "), 退出进程以重建 DDS" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            ::_exit(0);   // systemd Restart=always 拉起
        }
    }).detach();
}

}  // namespace

// 红外 JPEG 出图后回调: 由 main 注入 WebRTC/H.265 编码器(ir1/ir2), 未注入时无副作用
std::function<void(int, const std::string &)> g_ir_webrtc_feed;
std::function<void(int, const std::string &)> g_ir_h265_feed;

// 彩色画面运动检测: 1/8 缩放解码成灰度, 抽样 16x16 网格做帧差。
// 返回 0~255 的运动量; 解码失败返回 255(当作有运动, 保持高帧率)。
// 注意: 只取全帧平均差会被静止背景稀释(人走动只占少数格子), 所以
// 同时看"平均差"和"单格最大差", 取 max(mean, peak/2)。
int ColorMotionDiff(const unsigned char *data, size_t size)
{
    static uint8_t prev[256];
    static bool has_prev = false;
    jpeg_decompress_struct cinfo;
    JpegErrorMgr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = OnJpegError;
    jerr.pub.emit_message = OnJpegMessage;
    if (setjmp(jerr.jump))
    {
        jpeg_destroy_decompress(&cinfo);
        return 255;
    }
    jpeg_create_decompress(&cinfo);
    jpeg_mem_src(&cinfo, data, static_cast<unsigned long>(size));
    if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK)
    {
        jpeg_destroy_decompress(&cinfo);
        return 255;
    }
    cinfo.scale_num = 1;
    cinfo.scale_denom = 8;
    cinfo.out_color_space = JCS_GRAYSCALE;
    jpeg_start_decompress(&cinfo);
    const int w = static_cast<int>(cinfo.output_width);
    const int h = static_cast<int>(cinfo.output_height);
    if (w <= 0 || h <= 0)
    {
        jpeg_destroy_decompress(&cinfo);
        return 255;
    }
    std::string gray(static_cast<size_t>(w) * static_cast<size_t>(h), '\0');
    while (cinfo.output_scanline < cinfo.output_height)
    {
        JSAMPROW row = reinterpret_cast<JSAMPROW>(
            &gray[static_cast<size_t>(cinfo.output_scanline) * static_cast<size_t>(w)]);
        jpeg_read_scanlines(&cinfo, &row, 1);
    }
    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);

    int sum = 0;
    int peak = 0;
    for (int y = 0; y < 16; ++y)
    {
        const int sy = h * y / 16;
        for (int x = 0; x < 16; ++x)
        {
            const int sx = w * x / 16;
            const uint8_t v = static_cast<uint8_t>(gray[static_cast<size_t>(sy) * w + sx]);
            if (has_prev)
            {
                const int d = std::abs(static_cast<int>(v) - static_cast<int>(prev[y * 16 + x]));
                sum += d;
                if (d > peak) peak = d;
            }
            prev[y * 16 + x] = v;
        }
    }
    if (!has_prev)
    {
        has_prev = true;
        return 255;
    }
    const int mean = sum / 256;
    // 局部运动(走动/挥手)只影响少数格子, 用峰值的一半补偿全局平均的稀释
    return std::max(mean, std::min(255, peak / 2));
}
std::atomic<int> g_color_motion{255};

class CameraBuffer
{
public:
    static constexpr int    kIrQuality    = 82;
    static constexpr double kFreshS       = 2.0;   // 超过即判定断流
    static constexpr double kIrMinInterval = 0.2;  // 红外编码上限 5 fps

    CameraBuffer()
    {
        slots_[0].source = "insight";
        slots_[0].status = "Insight 校正彩色图像 · 并入 web_server";
        slots_[1].source = "infra1";
        slots_[1].status = "Insight 红外图像 · 常驻采集";
        slots_[2].source = "infra2";
        slots_[2].status = "Insight 红外图像 · 常驻采集";
        for (auto &s : slots_)
            s.gen = RandomHex32();
    }

    // ---- 彩色 (CompressedImage, 已是 JPEG): 原图直出, 不重编码 ----
    void OnColor(const sensor_msgs::msg::CompressedImage::SharedPtr msg)
    {
        color_rx.fetch_add(1);
        if (!msg || msg->data.empty()) { color_fail.fetch_add(1); return; }
        int w = 0, h = 0;
        if (!JpegSize(msg->data.data(), msg->data.size(), &w, &h))
        {
            color_fail.fetch_add(1);
            return;
        }
        // 顺带算一次画面运动量(1/8 缩放解码, 成本很低), 供推流端自适应帧率
        g_color_motion.store(ColorMotionDiff(msg->data.data(), msg->data.size()));
        std::string jpeg(reinterpret_cast<const char *>(msg->data.data()),
                         msg->data.size());
        color_ok.fetch_add(1);
        Publish(0, std::move(jpeg), w, h, w, h);
    }

    // ---- 红外 (Image, mono8) ----
    void OnIr(const sensor_msgs::msg::Image::SharedPtr msg, int cam)
    {
        if (!msg || cam < 1 || cam > 2) return;
        if (msg->encoding != "mono8" && msg->encoding != "8UC1") return;
        // 红外源本身约 5fps: 画面静止 >1s 降到 2fps, 一有变化立即回 5fps。
        static uint8_t ir_prev[3][256];
        static bool ir_has_prev[3] = {false, false, false};
        static double ir_still_since[3] = {0, 0, 0};
        const std::string ir_stream = cam == 1 ? "ir1" : "ir2";
        const int w = static_cast<int>(msg->width);
        const int h = static_cast<int>(msg->height);
        if (w <= 0 || h <= 0) return;
        const size_t need = static_cast<size_t>(w) * static_cast<size_t>(h);
        if (msg->data.size() < need) return;
        const double now = SteadyNow();
        int diff = 255;
        {
            int sum = 0;
            for (int y = 0; y < 16; ++y) {
                const int sy = h * y / 16;
                for (int x = 0; x < 16; ++x) {
                    const int sx = w * x / 16;
                    const uint8_t v = msg->data[static_cast<size_t>(sy) * w + sx];
                    if (ir_has_prev[cam])
                        sum += std::abs(static_cast<int>(v) - static_cast<int>(ir_prev[cam][y * 16 + x]));
                    ir_prev[cam][y * 16 + x] = v;
                }
            }
            if (ir_has_prev[cam]) diff = sum / 256;
        }
        ir_has_prev[cam] = true;
        if (diff >= 6) ir_still_since[cam] = 0;
        else if (ir_still_since[cam] == 0) ir_still_since[cam] = now;
        const bool ir_still = ir_still_since[cam] != 0 && now - ir_still_since[cam] >= 1.0;
        const double min_interval = ir_still ? 0.5 : kIrMinInterval;   // 2fps / 5fps
        if (now - ir_last_[cam] < min_interval) return;
        ir_last_[cam] = now;
        std::string jpeg;
        if (!EncodeJpeg(msg->data.data(), w, h, 1, kIrQuality, &jpeg)) return;
        // 有观看者时再编一份三通道灰度 JPEG 喂编码器:
        // MPP 解码单通道 JPEG 时 UV 填 0, H.264/H.265 出来会整幅偏绿;
        // 三通道灰度 JPEG 的 UV=128, 硬编后才是正常灰阶。
        // 注意源数据是 mono8, 必须先展开成 RGB, 不能直接按 3 通道读原缓冲。
        const bool need_web = g_ir_webrtc_feed
            && (webrtc_stream::Wanted(ir_stream) || whip_stream::Wanted(ir_stream));
        const bool need_push = g_ir_h265_feed
            && h265_bridge::State(ir_stream).live_on.load();
        if (need_web || need_push) {
            const size_t pixels = static_cast<size_t>(w) * static_cast<size_t>(h);
            std::string rgb(pixels * 3, '\0');
            unsigned char *dst = reinterpret_cast<unsigned char *>(&rgb[0]);
            for (size_t i = 0; i < pixels; ++i) {
                const unsigned char v = msg->data[i];
                dst[i * 3] = v;
                dst[i * 3 + 1] = v;
                dst[i * 3 + 2] = v;
            }
            std::string jpeg3;
            if (EncodeJpeg(reinterpret_cast<const unsigned char *>(rgb.data()),
                           w, h, 3, kIrQuality, &jpeg3)) {
                if (need_web) g_ir_webrtc_feed(cam, jpeg3);
                if (need_push) g_ir_h265_feed(cam, jpeg3);
            }
        }
        Publish(cam, std::move(jpeg), w, h, w, h);
    }

    camera_bridge::FrameResult GetFrame(int cam)
    {
        camera_bridge::FrameResult r;
        Slot *s = SlotOf(cam);
        if (!s)
        {
            r.status = 400;
            r.error = "{\"ok\":false,\"error\":\"cam 只能是 1 或 2\"}";
            return r;
        }
        std::lock_guard<std::mutex> g(s->mu);
        const double age = s->ready ? SteadyNow() - s->mono_at : -1.0;
        if (!s->ready || age > kFreshS)
        {
            r.status = 409;
            r.error = std::string("{\"ok\":false,\"error\":\"") +
                      (s->ready ? "相机画面停止更新，正在自动重连"
                                : "等待相机新鲜画面，正在自动重连") +
                      "\"}";
            return r;
        }
        r.ok = true;
        r.jpeg = s->jpeg;
        r.generation = s->gen;
        r.frame_id = s->frame_id;
        return r;
    }

    std::string GetState(int cam)
    {
        Slot *s = SlotOf(cam);
        if (!s) return "{\"ok\":false,\"error\":\"cam 只能是 1 或 2\"}";
        std::lock_guard<std::mutex> g(s->mu);
        const double age = s->ready ? SteadyNow() - s->mono_at : -1.0;
        const bool fresh = s->ready && age <= kFreshS;
        std::ostringstream j;
        j << "{\"ok\":true,\"state\":\"" << (fresh ? "running" : "reconnecting") << "\"";
        if (s->ready)
        {
            char ts[32], agebuf[32];
            std::snprintf(ts, sizeof(ts), "%.3f", s->frame_at);
            std::snprintf(agebuf, sizeof(agebuf), "%.2f", age);
            j << ",\"generation\":\"" << s->gen << "\""
              << ",\"frame_id\":" << s->frame_id
              << ",\"frame_at\":" << ts
              << ",\"width\":" << s->width
              << ",\"height\":" << s->height
              << ",\"source_width\":" << s->src_w
              << ",\"source_height\":" << s->src_h
              << ",\"camera_source\":\"" << s->source << "\""
              << ",\"camera_status\":\"" << s->status << "\""
              << ",\"frame_age_s\":" << agebuf;
        }
        else
        {
            j << ",\"frame_age_s\":null";
        }
        j << ",\"frame_available\":" << (fresh ? "true" : "false");
        if (!fresh)
            j << ",\"error\":\"" << (s->ready ? "相机画面停止更新，正在自动重连"
                                              : "相机采集服务尚无状态")
              << "\"";
        j << "}";
        return j.str();
    }

    // 彩色订阅失配时由自愈线程原地重建 (见 StartWatchdog)
    void SetColorResubscribe(std::function<void()> fn) { color_resubscribe_ = std::move(fn); }

    // 彩色断流时周期性唤起相机机载发布服务 (相机断电/重启后自愈)
    void StartWatchdog()
    {
        std::thread([this] {
            std::string last_detail;
            unsigned long long last_rx = 0;
            while (!g_shutdown.load())
            {
                bool stale = false;
                {
                    std::lock_guard<std::mutex> g(slots_[0].mu);
                    stale = !slots_[0].ready ||
                            (SteadyNow() - slots_[0].mono_at) > 3.0;
                }
                if (stale)
                {
                    std::string detail;
                    const bool ok = EnsureInsightPublisher(&detail);
                    // 相机可达但彩色仍长时间无帧 → 旧订阅没匹配上相机的新 publisher,
                    // 原地重建彩色订阅 (不必重启整个控制台, 浏览器 WS 不断)
                    if (ok && color_resubscribe_ && SteadyNow() - last_resub_ > 20.0)
                    {
                        bool cold = false;
                        {
                            std::lock_guard<std::mutex> g(slots_[0].mu);
                            cold = !slots_[0].ready ||
                                   (SteadyNow() - slots_[0].mono_at) > 10.0;
                        }
                        if (cold)
                        {
                            last_resub_ = SteadyNow();
                            color_resubscribe_();
                            std::cout << "[web] camera 彩色订阅已重建 "
                                         "(相机重新枚举后失配)" << std::endl;
                        }
                    }
                    if (detail != last_detail)
                    {
                        std::cout << "[web] insight " << (ok ? "ok" : "fail")
                                  << ": " << detail << std::endl;
                        last_detail = detail;
                    }
                    if (color_rx.load() != last_rx)
                    {
                        last_rx = color_rx.load();
                        std::cout << "[web] color rx=" << last_rx
                                  << " ok=" << color_ok.load()
                                  << " fail=" << color_fail.load() << std::endl;
                    }
                }
                std::this_thread::sleep_for(std::chrono::seconds(3));
            }
        }).detach();
    }

private:
    struct Slot
    {
        std::mutex mu;
        std::string source;
        std::string status;
        std::string gen;
        std::string jpeg;
        unsigned long long frame_id = 0;
        int width = 0, height = 0, src_w = 0, src_h = 0;
        double frame_at = 0.0;   // epoch 秒
        double mono_at  = 0.0;   // 单调时钟, 用于新鲜度
        bool ready = false;
    };

    Slot slots_[3];
    double ir_last_[3] = {0.0, 0.0, 0.0};  // 红外上次编码时刻 (单调时钟)
    double last_resub_ = 0.0;              // 上次重建彩色订阅的时刻
    std::function<void()> color_resubscribe_;
    std::atomic<unsigned long long> color_rx{0}, color_ok{0}, color_fail{0};

    Slot *SlotOf(int cam)
    {
        if (cam < 0 || cam > 2) return nullptr;
        return &slots_[cam];
    }

    static double SteadyNow()
    {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static double SystemNow()
    {
        return std::chrono::duration<double>(
                   std::chrono::system_clock::now().time_since_epoch()).count();
    }

    static std::string RandomHex32()
    {
        static const char *hex = "0123456789abcdef";
        unsigned char buf[16] = {0};
        std::ifstream f("/dev/urandom", std::ios::binary);
        if (f) f.read(reinterpret_cast<char *>(buf), sizeof(buf));
        std::string s;
        s.reserve(32);
        for (unsigned char c : buf)
        {
            s.push_back(hex[c >> 4]);
            s.push_back(hex[c & 0x0f]);
        }
        return s;
    }

    void Publish(int idx, std::string jpeg, int w, int h, int sw, int sh)
    {
        Slot &s = slots_[idx];
        const double mono = SteadyNow();
        const double wall = SystemNow();
        {
            std::lock_guard<std::mutex> g(s.mu);
            ++s.frame_id;
            s.jpeg = std::move(jpeg);
            s.width = w;  s.height = h;
            s.src_w = sw; s.src_h = sh;
            s.frame_at = wall;
            s.mono_at = mono;
            s.ready = true;
        }
    }

};

// ════════════════════════════════════════════════════════════════════════════
//  SlamSupervisor —— SLAM 生命周期并入 web_server（Point-LIO 仍是独立进程）
//
//  原来由 web/ros_lifecycle.py(:8080) 管理；现在 web_server 直接
//  fork/exec ~/pointlio_run.sh，记录 pid/identity 到 ~/logs/slam.pid，
//  并提供 /api/debug/{state,start,stop,log} 与 /api/debug/slam/restart。
//  pid 文件格式与 Python 侧保持一致：Python 的 ROS 关闭流程若接管，
//  仍能识别为“本页启动”并正常停止，不会误判为外部进程。
// ════════════════════════════════════════════════════════════════════════════
namespace
{

std::string JsGetString(const std::string &json, const std::string &key, std::string &out)
{
    const std::string pat = "\"" + key + "\"";
    size_t p = json.find(pat);
    if (p == std::string::npos) return "";
    p = json.find(':', p + pat.size());
    if (p == std::string::npos) return "";
    ++p;
    while (p < json.size() && (json[p] == ' ' || json[p] == '\t')) ++p;
    if (p >= json.size() || json[p] != '"') return "";
    ++p;
    out.clear();
    while (p < json.size()) {
        char ch = json[p];
        if (ch == '\\' && p + 1 < json.size()) {
            char n = json[p + 1];
            if (n == '"' || n == '\\' || n == '/') out += n;
            else if (n == 'n') out += '\n';
            else if (n == 't') out += '\t';
            else if (n == 'r') out += '\r';
            else out += n;
            p += 2;
            continue;
        }
        if (ch == '"') return out;
        out += ch;
        ++p;
    }
    return "";
}

bool JsGetNumber(const std::string &json, const std::string &key, double &out)
{
    const std::string pat = "\"" + key + "\"";
    size_t p = json.find(pat);
    if (p == std::string::npos) return false;
    p = json.find(':', p + pat.size());
    if (p == std::string::npos) return false;
    ++p;
    while (p < json.size() && (json[p] == ' ' || json[p] == '\t')) ++p;
    if (p >= json.size()) return false;
    out = std::strtod(json.c_str() + p, nullptr);
    return true;
}

bool JsGetBool(const std::string &json, const std::string &key, bool &out)
{
    const std::string pat = "\"" + key + "\"";
    size_t p = json.find(pat);
    if (p == std::string::npos) return false;
    p = json.find(':', p + pat.size());
    if (p == std::string::npos) return false;
    size_t t = json.find("true", p);
    size_t f = json.find("false", p);
    if (t == std::string::npos && f == std::string::npos) return false;
    out = (t != std::string::npos && (f == std::string::npos || t < f));
    return true;
}

std::string BaseName(const std::string &p)
{
    size_t s = p.find_last_of('/');
    return s == std::string::npos ? p : p.substr(s + 1);
}

struct ProcEntry
{
    int pid = 0;
    int pgid = 0;
    char state = '?';
    std::string exe;    // argv[0] 的 basename
    std::string exe2;   // python 脚本的 basename（argv[1]）
};

std::vector<ProcEntry> SnapshotProcs()
{
    std::vector<ProcEntry> out;
    DIR *d = ::opendir("/proc");
    if (!d) return out;
    while (struct dirent *de = ::readdir(d)) {
        if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
        ProcEntry e;
        e.pid = std::atoi(de->d_name);
        {
            std::ifstream sf("/proc/" + std::to_string(e.pid) + "/stat");
            std::string line;
            if (!std::getline(sf, line)) continue;
            size_t r = line.rfind(')');
            if (r == std::string::npos) continue;
            std::istringstream is(line.substr(r + 2));
            std::string st;
            long long ppid = 0;
            if (!(is >> st >> ppid >> e.pgid) || st.empty()) continue;
            e.state = st[0];
        }
        {
            std::ifstream cf("/proc/" + std::to_string(e.pid) + "/cmdline", std::ios::binary);
            std::string cmd((std::istreambuf_iterator<char>(cf)), std::istreambuf_iterator<char>());
            std::vector<std::string> argv;
            size_t p = 0;
            while (p < cmd.size()) {
                size_t z = cmd.find('\0', p);
                if (z == std::string::npos) z = cmd.size();
                if (z > p) argv.push_back(cmd.substr(p, z - p));
                p = z + 1;
            }
            if (!argv.empty()) {
                e.exe = BaseName(argv[0]);
                if (e.exe.rfind("python", 0) == 0 && argv.size() > 1) e.exe2 = BaseName(argv[1]);
            }
        }
        out.push_back(std::move(e));
    }
    ::closedir(d);
    return out;
}

struct ProcIdent
{
    bool ok = false;
    std::string ticks;
    std::string boot;
};

ProcIdent Identify(int pid)
{
    ProcIdent id;
    std::ifstream f("/proc/" + std::to_string(pid) + "/stat");
    std::string line;
    if (!std::getline(f, line)) return id;
    size_t r = line.rfind(')');
    if (r == std::string::npos) return id;
    std::istringstream is(line.substr(r + 2));
    std::string st;
    if (!(is >> st) || st.empty() || st[0] == 'Z') return id;
    long long v = 0;
    for (int i = 1; i <= 19; ++i) {
        if (!(is >> v)) return id;
    }
    id.ticks = std::to_string(v);
    std::ifstream bf("/proc/sys/kernel/random/boot_id");
    std::string b;
    if (std::getline(bf, b)) id.boot = Trim(b);
    id.ok = !id.boot.empty();
    return id;
}

bool GroupAlive(int pgid)
{
    if (pgid <= 0) return false;
    for (const auto &e : SnapshotProcs())
        if (e.pgid == pgid && e.state != 'Z') return true;
    return false;
}

bool ProcessRunning(const char *name)
{
    for (const auto &e : SnapshotProcs())
        if (e.exe == name || e.exe2 == name) return true;
    return false;
}

// ── ALSA 声卡探测（外设状态页用）──────────────────────────────────────────
// 解析 /proc/asound/cards，形如:
//   2 [A311           ]: USB-Audio - Yundea A31-1
//                        Yundea A31-1 at usb-...
struct AsoundCard
{
    int index = -1;
    std::string id;
    std::string driver;
    std::string desc;
};

std::vector<AsoundCard> ReadAsoundCards()
{
    std::vector<AsoundCard> cards;
    std::ifstream f("/proc/asound/cards");
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const bool head = line.size() > 3 && line[0] == ' ' &&
                          std::isdigit(static_cast<unsigned char>(line[1])) &&
                          line[2] == ' ';
        if (!head) {
            // 续行只是设备路径等补充信息：首行已经给出可读名称，忽略以免重复
            continue;
        }
        const size_t lb = line.find('[');
        const size_t rb = line.find(']', lb == std::string::npos ? 0 : lb + 1);
        if (lb == std::string::npos || rb == std::string::npos) continue;
        AsoundCard c;
        c.index = std::atoi(Trim(line.substr(0, lb)).c_str());
        c.id = Trim(line.substr(lb + 1, rb - lb - 1));
        std::string rest = Trim(line.substr(rb + 1));
        if (!rest.empty() && rest[0] == ':') rest = Trim(rest.substr(1));
        const size_t dash = rest.find(" - ");
        if (dash != std::string::npos) {
            c.driver = Trim(rest.substr(0, dash));
            c.desc = Trim(rest.substr(dash + 3));
        } else {
            c.desc = rest;
        }
        cards.push_back(c);
    }
    return cards;
}

// 读取某张声卡 pcm0 的播放(p)/录音(c)子流状态; 文件不存在(未打开)返回空串
std::string AlsaPcmState(int card, char dir)
{
    for (int dev = 0; dev < 4; ++dev) {
        const std::string path = "/proc/asound/card" + std::to_string(card) + "/pcm" +
                                 std::to_string(dev) + dir + "/sub0/status";
        std::ifstream f(path);
        if (!f) continue;
        std::string line;
        while (std::getline(f, line)) {
            if (line.rfind("state:", 0) == 0) return Trim(line.substr(6));
        }
        return "";
    }
    return "";
}

// 读取网卡载波状态; 不存在返回 -1, 无载波 0, 有载波 1
int NetCarrier(const std::string &ifname)
{
    std::ifstream f("/sys/class/net/" + ifname + "/carrier");
    if (!f) return -1;
    int v = -1;
    f >> v;
    return v;
}

// 本机 8080 的一次性 HTTP 请求（状态合并 / 录图状态查询）
bool HttpLocal(const std::string &method, const std::string &path,
               const std::string &body, int timeout_ms,
               int *status, std::string *resp)
{
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(8080);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return false;
    }
    std::string req = method + " " + path + " HTTP/1.1\r\nHost: 127.0.0.1:8080\r\n"
                      "Connection: close\r\n";
    if (method == "POST") {
        req += "Content-Type: application/json\r\nContent-Length: " +
               std::to_string(body.size()) + "\r\n";
    }
    req += "\r\n" + body;
    size_t off = 0;
    while (off < req.size()) {
        ssize_t n = ::send(fd, req.data() + off, req.size() - off, MSG_NOSIGNAL);
        if (n > 0) { off += size_t(n); continue; }
        if (n < 0 && errno == EINTR) continue;
        ::close(fd);
        return false;
    }
    std::string raw;
    char buf[8192];
    while (raw.size() < 4u * 1024 * 1024) {
        ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n > 0) { raw.append(buf, size_t(n)); continue; }
        if (n < 0 && errno == EINTR) continue;
        break;
    }
    ::close(fd);
    size_t he = raw.find("\r\n\r\n");
    if (he == std::string::npos) return false;
    const std::string head = raw.substr(0, he);
    size_t sp = head.find(' ');
    int sc = 0;
    if (sp != std::string::npos) sc = std::atoi(head.c_str() + sp + 1);
    if (status) *status = sc;
    if (resp) *resp = raw.substr(he + 4);
    return true;
}

// 从 open 位置找到匹配的 '}'（字符串内的花括号忽略）
size_t MatchBrace(const std::string &s, size_t open)
{
    int depth = 0;
    bool in_str = false, esc = false;
    for (size_t i = open; i < s.size(); ++i) {
        char ch = s[i];
        if (in_str) {
            if (esc) esc = false;
            else if (ch == '\\') esc = true;
            else if (ch == '"') in_str = false;
            continue;
        }
        if (ch == '"') { in_str = true; continue; }
        if (ch == '{') ++depth;
        else if (ch == '}') { if (--depth == 0) return i; }
    }
    return std::string::npos;
}

bool RosReady()
{
    if (!ProcessRunning("rosbridge_websocket")) return false;
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    timeval tv{0, 200 * 1000};
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(9090);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bool ok = ::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0;
    ::close(fd);
    return ok;
}

}  // namespace

class SlamSupervisor
{
public:
    static constexpr const char *kLabel = "SLAM · Point-LIO 导航 / 可选彩色重建";

    SlamSupervisor()
    {
        home_ = jxg_paths::Home();
        log_path_ = home_ + "/logs/slam.log";
        pid_path_ = home_ + "/logs/slam.pid";
        script_ = jxg_paths::Scripts() + "/pointlio_run.sh";
        safety_py_ = jxg_paths::Install() + "/lib/core_2026/start_local_safety.py";
    }

    std::string StateJson()
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        Status s = CurrentStatusLocked();
        std::ostringstream os;
        os << "{\"running\":" << (s.running ? "true" : "false")
           << ",\"ready\":" << (s.running ? "true" : "false")
           << ",\"source\":";
        if (s.source.empty()) os << "null";
        else os << "\"" << s.source << "\"";
        os << ",\"pid\":";
        if (s.pid > 0) os << s.pid; else os << "null";
        os << ",\"started_at\":\"" << JsonEscape(rec_.started_at) << "\""
           << ",\"stopping\":" << ((stopping_ || restarting_) ? "true" : "false")
           << ",\"phase\":\"" << PhaseLocked(s) << "\""
           << ",\"error\":\"" << JsonEscape(ErrorLocked(s)) << "\""
           << ",\"log_size\":" << LogSize()
           << ",\"reconstruction\":" << (rec_.reconstruction ? "true" : "false")
           << ",\"slam_mapping\":" << (rec_.slam_mapping ? "true" : "false")
           << ",\"label\":\"" << JsonEscape(kLabel) << "\"}";
        return os.str();
    }

    // 取 8080 的 ros/dog/shutdown，把 targets.slam 换成我们的对象
    std::string MergedStateJson()
    {
        int st = 0;
        std::string body;
        if (!HttpLocal("GET", "/api/debug/state", "", 1500, &st, &body) || st != 200)
            return "";
        size_t tp = body.find("\"targets\"");
        if (tp == std::string::npos) return "";
        size_t sp = body.find("\"slam\"", tp);
        if (sp == std::string::npos) return "";
        size_t colon = body.find(':', sp + 6);
        if (colon == std::string::npos) return "";
        size_t ob = body.find('{', colon);
        if (ob == std::string::npos) return "";
        size_t oe = MatchBrace(body, ob);
        if (oe == std::string::npos) return "";
        body.replace(ob, oe - ob + 1, StateJson());
        return body;
    }

    slam_bridge::OpResult Start(bool reconstruction, bool slam_mapping)
    {
        return StartInternal(reconstruction, slam_mapping, false);
    }

    slam_bridge::OpResult Stop()
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        Status s = CurrentStatusLocked();
        if (!s.running)
            return {200, "{\"ok\":true,\"stopping\":false}"};
        if (s.source != "page")
            return {409, ErrJson("由外部启动或身份不可确认，请在原终端停止；保留 ROS 通信")};
        if (stopping_ || restarting_)
            return {200, "{\"ok\":true,\"stopping\":true}"};
        stopping_ = true;
        error_.clear();
        const int pgid = s.pid;
        const bool recon = rec_.reconstruction, mapping = rec_.slam_mapping;
        std::thread([this, pgid, recon, mapping] {
            std::string err;
            StopSync(pgid, recon, mapping, true, &err);
            std::lock_guard<std::recursive_mutex> g(mu_);
            stopping_ = false;
            if (!err.empty()) error_ = err;
        }).detach();
        return {200, "{\"ok\":true,\"stopping\":true}"};
    }

    slam_bridge::OpResult Restart()
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        if (stopping_ || restarting_)
            return {409, ErrJson("SLAM 正在停止/重启，请等待完成")};
        Status s = CurrentStatusLocked();
        if (!s.running || s.source != "page")
            return {409, ErrJson("SLAM 未由本页启动，无法代为重启")};
        if (!RosReady())
            return {409, ErrJson("ROS 通信尚未就绪，不能重启 SLAM")};
        if (ProcessRunning("dog_node"))
            return {409, ErrJson("dog 执行器正在运行，请先停止任务及执行器，再重启 SLAM")};
        const std::string hb = LocalApi::Instance().RecordStateJson();
        if (hb.empty())
            return {409, ErrJson("无法核验录图状态，拒绝重启 SLAM")};
        std::string rec_state;
        JsGetString(hb, "state", rec_state);
        if (rec_state == "starting" || rec_state == "recording" || rec_state == "saving")
            return {409, ErrJson("正在录图或保存，请结束录图后重启 SLAM")};
        if (!mission_bridge::get_mission_state)
            return {409, ErrJson("无法核验任务状态，拒绝重启 SLAM")};
        const std::string ms = mission_bridge::get_mission_state();
        const bool no_mission = ms.find("\"status\":null") != std::string::npos;
        std::string phase;
        JsGetString(ms, "phase", phase);
        if (!no_mission) {
            if (phase.empty())
                return {409, ErrJson("任务状态无效，拒绝重启 SLAM")};
            if (!(phase == "idle" || phase == "done" || phase == "failed" ||
                  phase == "aborted" || phase == "rejected"))
                return {409, ErrJson("有活动任务或任务状态不明，请先结束任务，再重启 SLAM")};
        }

        const bool recon = rec_.reconstruction, mapping = rec_.slam_mapping;
        const int pgid = s.pid;
        restarting_ = true;
        stopping_ = true;
        error_.clear();
        std::thread([this, pgid, recon, mapping] {
            std::string err;
            StopSync(pgid, recon, mapping, false, &err);
            bool ok = err.empty();
            if (ok) {
                auto r = StartInternal(recon, mapping, true);
                if (r.status != 200) {
                    ok = false;
                    std::string e;
                    JsGetString(r.body, "error", e);
                    err = "重启失败: " + (e.empty() ? "未知错误" : e);
                }
            }
            std::lock_guard<std::recursive_mutex> g(mu_);
            restarting_ = false;
            stopping_ = false;
            if (!ok) error_ = err;
        }).detach();
        return {200, "{\"ok\":true,\"target\":\"slam\","
                     "\"slam_restart\":{\"active\":true,\"phase\":\"queued\",\"error\":\"\"}}"};
    }

    std::string LogJson(size_t offset)
    {
        size_t size = LogSize();
        if (offset > size) offset = 0;
        const size_t want = std::min<size_t>(64 * 1024, size - offset);
        std::string text;
        if (want) {
            text.resize(want);
            std::ifstream f(log_path_, std::ios::binary);
            if (f) {
                f.seekg(static_cast<std::streamoff>(offset));
                f.read(&text[0], static_cast<std::streamsize>(want));
                text.resize(static_cast<size_t>(f.gcount()));
            } else {
                text.clear();
            }
        }
        std::ostringstream os;
        os << "{\"ok\":true,\"text\":\"" << JsonEscape(text)
           << "\",\"offset\":" << (offset + text.size())
           << ",\"size\":" << size << "}";
        return os.str();
    }

private:
    struct SlamRecord
    {
        bool valid = false;
        int pid = -1;
        std::string ticks, boot;
        std::string started_at;
        double started_epoch = 0.0;
        bool reconstruction = false;
        bool slam_mapping = false;
        bool stopped = false;
        std::string safety_snapshot, safety_revision;
    };

    struct Status
    {
        bool running = false;
        std::string source;   // page / external / 空
        int pid = -1;
    };

    std::recursive_mutex mu_;
    std::string home_, log_path_, pid_path_, script_, safety_py_;
    SlamRecord rec_;
    bool stopping_ = false;
    bool restarting_ = false;
    std::string error_;

    static double NowSec()
    {
        return std::chrono::duration<double>(
                   std::chrono::system_clock::now().time_since_epoch()).count();
    }

    size_t LogSize() const
    {
        struct stat st{};
        return (::stat(log_path_.c_str(), &st) == 0) ? size_t(st.st_size) : 0;
    }

    std::string ErrJson(const std::string &msg) const
    {
        return "{\"ok\":false,\"error\":\"" + JsonEscape(msg) + "\"}";
    }

    void LoadRecordLocked()
    {
        rec_ = SlamRecord{};
        std::ifstream f(pid_path_);
        std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (text.empty()) return;
        double pid = -1;
        if (JsGetNumber(text, "pid", pid)) rec_.pid = static_cast<int>(pid);
        JsGetString(text, "ticks", rec_.ticks);
        JsGetString(text, "boot", rec_.boot);
        JsGetString(text, "started_at", rec_.started_at);
        JsGetNumber(text, "started_epoch", rec_.started_epoch);
        JsGetBool(text, "reconstruction", rec_.reconstruction);
        JsGetBool(text, "slam_mapping", rec_.slam_mapping);
        JsGetBool(text, "stopped", rec_.stopped);
        JsGetString(text, "safety_snapshot", rec_.safety_snapshot);
        JsGetString(text, "safety_revision", rec_.safety_revision);
        rec_.valid = rec_.pid > 0 && !rec_.ticks.empty();
    }

    void SaveRecordLocked(const SlamRecord &r) const
    {
        std::ostringstream os;
        os << "{\"pid\":" << r.pid
           << ",\"identity\":{\"pid\":" << r.pid
           << ",\"ticks\":\"" << r.ticks << "\",\"boot\":\"" << r.boot << "\"}"
           << ",\"members\":[],\"started_at\":\"" << JsonEscape(r.started_at) << "\""
           << ",\"started_epoch\":" << std::fixed << std::setprecision(3) << r.started_epoch
           << ",\"reconstruction\":" << (r.reconstruction ? "true" : "false")
           << ",\"slam_mapping\":" << (r.slam_mapping ? "true" : "false");
        if (!r.safety_snapshot.empty())
            os << ",\"safety_snapshot\":\"" << JsonEscape(r.safety_snapshot) << "\"";
        if (!r.safety_revision.empty())
            os << ",\"safety_revision\":\"" << JsonEscape(r.safety_revision) << "\"";
        if (r.stopped) os << ",\"stopped\":true";
        os << "}";
        const std::string tmp = pid_path_ + ".tmp";
        {
            std::ofstream f(tmp, std::ios::trunc);
            if (!f) return;
            f << os.str();
            if (!f) return;
        }
        std::rename(tmp.c_str(), pid_path_.c_str());
    }

    Status CurrentStatusLocked()
    {
        LoadRecordLocked();
        Status s;
        bool owned = false;
        if (rec_.valid) {
            ProcIdent id = Identify(rec_.pid);
            owned = id.ok && id.ticks == rec_.ticks && id.boot == rec_.boot;
            if (!id.ok) {
                int st = 0;
                ::waitpid(rec_.pid, &st, WNOHANG);   // 回收已退出子进程(zombie)
            }
        }
        int external_pid = -1;
        for (const auto &e : SnapshotProcs()) {
            if (e.exe == "pointlio_mapping" || e.exe == "fastlivo_mapping" ||
                e.exe2 == "pointlio_mapping" || e.exe2 == "fastlivo_mapping") {
                if (owned && e.pgid == rec_.pid) continue;
                if (external_pid < 0 && e.state != 'Z') external_pid = e.pid;
            }
        }
        s.running = owned || external_pid > 0;
        s.source = owned ? "page" : (external_pid > 0 ? "external" : "");
        s.pid = owned ? rec_.pid : external_pid;
        return s;
    }

    std::string PhaseLocked(const Status &s) const
    {
        if (stopping_ || restarting_) return "stopping";
        if (!s.running) return ErrorLocked(s).empty() ? "stopped" : "failed";
        if (s.source == "external") return "external";
        return "ready";
    }

    std::string ErrorLocked(const Status &s) const
    {
        if (!error_.empty()) return error_;
        if (stopping_ || restarting_) return "";
        if (!s.running && rec_.valid && !rec_.stopped) return "进程已退出，请查看日志";
        return "";
    }

    void StopSync(int pgid, bool recon, bool mapping, bool force, std::string *err);
    slam_bridge::OpResult StartInternal(bool recon, bool mapping, bool allow_busy);
};

void SlamSupervisor::StopSync(int pgid, bool recon, bool mapping, bool force, std::string *err)
{
    if (pgid <= 0) return;
    if (::killpg(pgid, SIGINT) != 0 && errno == ESRCH) {
        std::lock_guard<std::recursive_mutex> g(mu_);
        rec_.stopped = true;
        SaveRecordLocked(rec_);
        return;
    }
    const double grace = (recon || mapping) ? 180.0 : 15.0;
    double deadline = NowSec() + grace;
    bool forced = false;
    while (GroupAlive(pgid)) {
        if (NowSec() >= deadline) {
            if (!force) {
                if (err) *err = "SLAM 停止超时；未强制结束，也未启动新实例，请检查日志";
                return;
            }
            if (forced) {
                if (err) *err = "强制停止后仍有残留进程；保留 ROS 通信";
                return;
            }
            ::killpg(pgid, SIGKILL);
            forced = true;
            deadline = NowSec() + 5.0;
        }
        ::usleep(200 * 1000);
    }
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        rec_.stopped = true;
        SaveRecordLocked(rec_);
        int st = 0;
        ::waitpid(pgid, &st, WNOHANG);
    }
    if (forced && err)
        *err = "启动超时已强制结束；不能确认正常收尾/地图保存，请检查日志";
}

slam_bridge::OpResult SlamSupervisor::StartInternal(bool recon, bool mapping, bool allow_busy)
{
    std::lock_guard<std::recursive_mutex> g(mu_);
    Status s = CurrentStatusLocked();
    if (s.running) return {409, ErrJson("目标已在运行；手工启动的进程请在原终端管理")};
    if (!allow_busy && (stopping_ || restarting_))
        return {409, ErrJson("SLAM 正在停止/重启，请等待完成")};
    if (!RosReady()) return {409, ErrJson("请先在左侧启动 ROS，等待通信就绪")};
    if (ProcessRunning("dog_node"))
        return {409, ErrJson("dog 执行器正在运行，请先停止任务及执行器")};

    // 避障启动快照（与 pointlio_run.sh 使用同一份冻结配置）
    std::string out;
    const int rc = RunShell({"python3", safety_py_, "--prepare"}, &out);
    const std::string snapshot = Trim(out);
    if (rc != 0 || snapshot.empty())
        return {409, ErrJson("避障启动配置: " + (out.empty() ? std::string("无法生成启动快照") : out))};
    std::string revision;
    const std::string base = BaseName(snapshot);
    if (base.rfind("safety-", 0) == 0 && base.size() > 12 &&
        base.compare(base.size() - 5, 5, ".json") == 0)
        revision = base.substr(7, base.size() - 12);

    int fd = ::open(log_path_.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return {500, ErrJson("无法创建 SLAM 日志文件")};
    {
        const std::string head = std::string("=== ") + kLabel + " · 网页启动 · " +
                                 std::to_string(std::time(nullptr)) + " ===\n";
        ssize_t n = ::write(fd, head.data(), head.size());
        (void)n;
    }

    // 在 fork 前准备好环境变量, 避免子进程里 setenv(多线程 fork 后不安全)
    extern char **environ;
    std::vector<std::string> envs;
    for (char **e = environ; e && *e; ++e) {
        if (std::strncmp(*e, "ROBODOG_SAFETY_SNAPSHOT=", 25) == 0) continue;
        envs.emplace_back(*e);
    }
    envs.push_back("ROBODOG_SAFETY_SNAPSHOT=" + snapshot);
    std::vector<char *> envp;
    envp.reserve(envs.size() + 1);
    for (auto &s : envs) envp.push_back(const_cast<char *>(s.c_str()));
    envp.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid == 0) {
        ::setsid();
        ::dup2(fd, STDOUT_FILENO);
        ::dup2(fd, STDERR_FILENO);
        if (fd > 2) ::close(fd);
        int devnull = ::open("/dev/null", O_RDONLY);
        if (devnull >= 0) {
            ::dup2(devnull, STDIN_FILENO);
            if (devnull > 2) ::close(devnull);
        }
        // 关闭从 web_server 继承的全部 fd（尤其是 8088 监听 socket）。
        // 否则 SLAM 会一直占着端口，网页服务重启后新实例无法 bind。
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 34))
        ::close_range(3, ~0U, 0);
#else
        {
            long maxfd = ::sysconf(_SC_OPEN_MAX);
            if (maxfd < 0 || maxfd > 65536) maxfd = 65536;
            for (int i = 3; i < maxfd; ++i) ::close(i);
        }
#endif
        ::chdir(home_.c_str());
        std::vector<char *> argv;
        argv.push_back(const_cast<char *>("/bin/bash"));
        argv.push_back(const_cast<char *>(script_.c_str()));
        argv.push_back(const_cast<char *>(recon ? "--reconstruction" : "--navigation"));
        if (mapping) argv.push_back(const_cast<char *>("--slam-mapping"));
        argv.push_back(nullptr);
        ::execve("/bin/bash", argv.data(), envp.data());
        ::_exit(127);
    }
    ::close(fd);
    if (pid < 0) return {500, ErrJson("进程创建失败")};

    ProcIdent id = Identify(pid);
    if (!id.ok) {
        ::killpg(pid, SIGINT);
        return {409, ErrJson("进程启动后立即退出，请查看日志")};
    }
    SlamRecord r;
    r.valid = true;
    r.pid = pid;
    r.ticks = id.ticks;
    r.boot = id.boot;
    r.started_epoch = NowSec();
    {
        std::time_t t = std::time(nullptr);
        std::tm tm{};
        localtime_r(&t, &tm);
        char buf[32];
        std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
        r.started_at = buf;
    }
    r.reconstruction = recon;
    r.slam_mapping = mapping;
    r.safety_snapshot = snapshot;
    r.safety_revision = revision;
    rec_ = r;
    SaveRecordLocked(rec_);
    error_.clear();

    std::ostringstream os;
    os << "{\"ok\":true,\"target\":\"slam\",\"pid\":" << pid
       << ",\"identity\":{\"pid\":" << pid << ",\"ticks\":\"" << id.ticks
       << "\",\"boot\":\"" << id.boot << "\"},\"members\":[]"
       << ",\"started_at\":\"" << JsonEscape(r.started_at) << "\""
       << ",\"started_epoch\":" << std::fixed << std::setprecision(3) << r.started_epoch
       << ",\"reconstruction\":" << (recon ? "true" : "false")
       << ",\"slam_mapping\":" << (mapping ? "true" : "false")
       << ",\"safety_snapshot\":\"" << JsonEscape(snapshot) << "\""
       << ",\"safety_revision\":\"" << JsonEscape(revision) << "\"}";
    return {200, os.str()};
}

// ════════════════════════════════════════════════════════════════════════════
//  EnsureDdsConfig —— 按"当前实际在线的网卡"生成 CycloneDDS 配置
//
//  背景: 配置里显式列出的网卡若不存在/无载波(雷达断电、相机拔线、USB 网卡
//  重新枚举), CycloneDDS 会直接拒绝创建 participant:
//      "end1: does not match an available interface"
//  rclcpp 随即抛异常, web_server abort —— 传感器不在线把整个页面拖离线。
//
//  做法: 在 rclcpp::init() 之前扫描 /sys/class/net, 只把 operstate=up 的
//  物理网卡写进配置(保留大点云用的 FragmentSize 与对端 Peer)。这样缺哪个
//  传感器都只是收不到它的话题, HTTP/WS 服务照常起来。
//  环境里已显式给了 CYCLONEDDS_URI 时不覆盖(留给调试/特殊部署)。
// ════════════════════════════════════════════════════════════════════════════
static void EnsureDdsConfig()
{
    if (const char *cur = std::getenv("CYCLONEDDS_URI"); cur && *cur) {
        std::cout << "[web] DDS 配置(环境指定): " << cur << std::endl;
        return;
    }

    std::vector<std::string> ifaces;
    std::error_code ec;
    for (const auto &e : std::filesystem::directory_iterator("/sys/class/net", ec)) {
        const std::string name = e.path().filename().string();
        // 回环/容器/无线/虚拟网卡不参与: 绑定它们只会放大发现流量
        if (name == "lo" || name.rfind("docker", 0) == 0 || name.rfind("veth", 0) == 0 ||
            name.rfind("br-", 0) == 0 || name.rfind("wlan", 0) == 0 ||
            name.rfind("tun", 0) == 0 || name.rfind("tap", 0) == 0)
            continue;
        std::ifstream f(e.path() / "operstate");
        std::string state;
        if (!(f >> state) || state != "up") continue;   // 无载波/未接线
        ifaces.push_back(name);
    }

    std::ostringstream x;
    x << "<CycloneDDS><Domain><General>";
    if (!ifaces.empty()) {
        x << "<Interfaces>";
        for (const auto &n : ifaces)
            x << "<NetworkInterface name=\"" << n << "\"/>";
        x << "</Interfaces>";
    }
    x << "<MaxMessageSize>65000B</MaxMessageSize>"
         "<FragmentSize>65000B</FragmentSize>"
         "</General><Discovery><Peers>"
         "<Peer address=\"192.168.1.3\"/>"
         "<Peer address=\"169.254.10.1\"/>"
         "<Peer address=\"127.0.0.1\"/>"
         "</Peers></Discovery></Domain></CycloneDDS>";

    const std::string path = "/tmp/jxg-web-dds-" + std::to_string(::getuid()) + ".xml";
    {
        std::ofstream f(path, std::ios::binary | std::ios::trunc);
        f << x.str();
        if (!f) {
            std::cerr << "[web] 警告: 写 DDS 配置失败(" << path
                      << "), 交给 CycloneDDS 自动选网卡" << std::endl;
            return;
        }
    }
    const std::string uri = "file://" + path;
    setenv("CYCLONEDDS_URI", uri.c_str(), 1);
    std::cout << "[web] DDS 配置(按在线网卡生成):";
    if (ifaces.empty()) std::cout << " (无在线网卡, 自动选择)";
    else for (const auto &n : ifaces) std::cout << ' ' << n;
    std::cout << std::endl;
}

// ════════════════════════════════════════════════════════════════════════════
//  VoiceLibrary —— 网页「语音生成」页签的数据与生成任务
//
//  元数据: ~/.local/state/jxg-voice/voices.tsv（转义的分隔文本，不引第三方 JSON 库）
//  音频:   ~/briefing_audio/voice_<id>.wav（放在播报节点同一个 audio_dir，
//          生成完直接复用 rl_briefing 的播放/增益/状态链路）
//  生成:   fork+exec scripts/voice_gen.py（edge-tts），状态由 reaper 线程回收
// ════════════════════════════════════════════════════════════════════════════
static std::string VEsc(const std::string &s)
{
    std::string o;
    o.reserve(s.size() + 8);
    for (char c : s) {
        if (c == '\\') o += "\\\\";
        else if (c == '\t') o += "\\t";
        else if (c == '\n') o += "\\n";
        else if (c == '\r') o += "\\r";
        else o += c;
    }
    return o;
}

// UTF-8 码点数（中文按“字”算，而不是按字节）
static size_t Utf8Chars(const std::string &s)
{
    size_t n = 0;
    for (unsigned char c : s)
        if ((c & 0xC0) != 0x80) ++n;
    return n;
}

// 取前 n 个 UTF-8 字（自动命名用）
static std::string Utf8Head(const std::string &s, size_t n)
{
    size_t chars = 0, i = 0;
    for (; i < s.size(); ++i) {
        if ((static_cast<unsigned char>(s[i]) & 0xC0) != 0x80) {
            if (chars == n) break;
            ++chars;
        }
    }
    return s.substr(0, i);
}

// 播报自动名：播报 <前 12 字>
static std::string SpeechName(const std::string &text)
{
    const std::string head = Utf8Head(text, 12);
    return Utf8Chars(text) > 12 ? "播报 " + head + "…" : "播报 " + head;
}

static std::string VUnesc(const std::string &s)
{
    std::string o;
    o.reserve(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) {
            char n = s[++i];
            if (n == 't') o += '\t';
            else if (n == 'n') o += '\n';
            else if (n == 'r') o += '\r';
            else o += n;
        } else {
            o += s[i];
        }
    }
    return o;
}

class VoiceLibrary
{
public:
    VoiceLibrary(std::string dir, std::string audio, std::string py, std::string script)
        : dir_(std::move(dir)), audio_(std::move(audio)),
          py_(std::move(py)), script_(std::move(script))
    {
        std::error_code ec;
        std::filesystem::create_directories(dir_, ec);
        std::filesystem::create_directories(audio_, ec);
        Load();
    }

    void SetPlayer(std::function<std::string(const std::string &)> play,
                   std::function<std::string()> stop)
    {
        play_ = std::move(play);
        stop_ = std::move(stop);
    }

    /** 后台回收生成进程（1s 一次），更新状态并落盘 */
    void StartReaper()
    {
        std::thread([this] {
            while (!g_shutdown.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                Reap();
            }
        }).detach();
    }

    std::string ListJson()
    {
        std::lock_guard<std::mutex> g(mu_);
        std::ostringstream os;
        os << "{\"ok\":true,\"items\":[";
        for (size_t i = 0; i < items_.size(); ++i) {
            if (i) os << ',';
            os << ItemJson(items_[i]);
        }
        os << "]}";
        return os.str();
    }

    std::string Save(const std::string &id, std::string name, std::string text)
    {
        name = Trim(name);
        text = Trim(text);
        if (name.empty()) return Err("语音名称不能为空");
        if (text.empty()) return Err("语音内容不能为空");
        if (Utf8Chars(name) > 60) return Err("语音名称最长 60 字");
        if (Utf8Chars(text) > 5000) return Err("语音内容最长 5000 字");

        std::lock_guard<std::mutex> g(mu_);
        const double now = NowWall();
        if (id.empty()) {
            Item it;
            it.id = NewIdLocked();
            it.name = name;
            it.text = text;
            it.file = "voice_" + it.id + ".wav";
            it.status = "pending";
            it.created_at = it.updated_at = now;
            items_.push_back(it);
            PersistLocked();
            return "{\"ok\":true,\"id\":\"" + JsonEscape(it.id) + "\"}";
        }
        Item *it = FindLocked(id);
        if (!it) return Err("语音不存在");
        const bool text_changed = (it->text != text);
        it->name = name;
        it->text = text;
        it->updated_at = now;
        if (text_changed) {
            // 文案变了，旧音频作废：回到“待生成”，删掉旧文件避免播到过期内容
            auto rt = running_.find(it->id);
            if (rt != running_.end()) {
                ::kill(rt->second, SIGTERM);   // 正在生成的旧文案直接作废
                running_.erase(rt);
            }
            it->status = "pending";
            it->error.clear();
            it->gen_started = 0;
            it->gen_seconds = 0;
            std::error_code ec;
            std::filesystem::remove(AudioPathLocked(*it), ec);
        }
        PersistLocked();
        return "{\"ok\":true,\"id\":\"" + JsonEscape(it->id) + "\"}";
    }

    std::string Remove(const std::string &id)
    {
        std::lock_guard<std::mutex> g(mu_);
        auto rt = running_.find(id);
        if (rt != running_.end()) {
            ::kill(rt->second, SIGTERM);
            running_.erase(rt);
        }
        for (auto it = items_.begin(); it != items_.end(); ++it) {
            if (it->id != id) continue;
            std::error_code ec;
            std::filesystem::remove(AudioPathLocked(*it), ec);
            std::filesystem::remove(TextPathLocked(*it), ec);
            std::filesystem::remove(LogPathLocked(*it), ec);
            items_.erase(it);
            PersistLocked();
            return "{\"ok\":true}";
        }
        return Err("语音不存在");
    }

    std::string Generate(const std::string &id)
    {
        pid_t pid = -1;
        {
            std::lock_guard<std::mutex> g(mu_);
            Item *it = FindLocked(id);
            if (!it) return Err("语音不存在");
            if (running_.count(id)) return Err("正在生成中，请稍候");
            if (::access(py_.c_str(), X_OK) != 0)
                return Err("TTS 环境未安装: " + py_);
            if (::access(script_.c_str(), R_OK) != 0)
                return Err("生成脚本缺失: " + script_);

            // 文本单独落盘：避免长文本塞进 argv
            {
                std::ofstream f(TextPathLocked(*it), std::ios::binary | std::ios::trunc);
                f << it->text;
                if (!f) return Err("写文本文件失败");
            }
            const std::string log = LogPathLocked(*it);
            int fd = ::open(log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (fd < 0) return Err("无法创建生成日志");
            const std::string out = AudioPathLocked(*it);
            const std::string text = TextPathLocked(*it);
            pid = ::fork();
            if (pid == 0) {
                ::setsid();
                ::dup2(fd, STDOUT_FILENO);
                ::dup2(fd, STDERR_FILENO);
                if (fd > 2) ::close(fd);
                int devnull = ::open("/dev/null", O_RDONLY);
                if (devnull >= 0) {
                    ::dup2(devnull, STDIN_FILENO);
                    if (devnull > 2) ::close(devnull);
                }
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 34))
                ::close_range(3, ~0U, 0);
#else
                {
                    long maxfd = ::sysconf(_SC_OPEN_MAX);
                    if (maxfd < 0 || maxfd > 65536) maxfd = 65536;
                    for (int i = 3; i < maxfd; ++i) ::close(i);
                }
#endif
                std::vector<std::string> args = {py_, script_,
                                                 "--text-file", text,
                                                 "--out", out};
                std::vector<char *> argv;
                for (auto &a : args) argv.push_back(const_cast<char *>(a.c_str()));
                argv.push_back(nullptr);
                ::execv(py_.c_str(), argv.data());
                ::_exit(127);
            }
            ::close(fd);
            if (pid < 0) return Err("生成进程启动失败");
            running_[id] = pid;
            it->status = "generating";
            it->error.clear();
            it->gen_started = NowWall();
            it->gen_seconds = 0;
            it->updated_at = it->gen_started;
            PersistLocked();
        }
        std::cout << "[voice] generate start id=" << id << " pid=" << pid << std::endl;
        return "{\"ok\":true,\"pid\":" + std::to_string(pid) + "}";
    }

    /** ROS /voice/play 用：按文案播报。id=文案 md5，语音库里已有同一条目直接复用，
     *  没有就登记一条并生成，生成完成后自动播报（列表里可见）。 */
    std::string Speak(const std::string &id, std::string text)
    {
        text = Trim(text);
        if (text.empty()) return Err("播报内容不能为空");
        if (Utf8Chars(text) > 5000) return Err("语音内容最长 5000 字");

        bool need_gen = false;
        std::string use_id = id;   // 实际复用的条目 id(可能与传入 md5 不同)
        {
            std::lock_guard<std::mutex> g(mu_);
            Item *it = FindLocked(id);
            if (!it) {
                // 网页「语音生成」新建的条目 id 是随机串, 不是文案 md5; 这里按文案
                // 兜底匹配已有条目并复用, 避免 /voice/play 再登记一条重复记录、
                // 重复跑 TTS(离线时明明有音频却重新生成失败也播不出来)。
                for (auto &cand : items_) {
                    if (cand.text != text) continue;
                    const bool ready = cand.status == "done" &&
                        ::access(AudioPathLocked(cand).c_str(), R_OK) == 0;
                    if (!it || ready) it = &cand;
                    if (ready) break;
                }
                if (it) use_id = it->id;
            }
            if (!it) {
                Item item;
                item.id = id;
                item.name = SpeechName(text);
                item.text = text;
                item.file = "voice_" + id + ".wav";
                item.status = "pending";
                item.created_at = item.updated_at = NowWall();
                items_.push_back(item);
                PersistLocked();
                it = &items_.back();
                use_id = it->id;
            } else if (it->text != text) {
                // md5 相同而文案不同（异常情况）：按新文案重新生成
                it->text = text;
                it->name = SpeechName(text);
                it->status = "pending";
                it->error.clear();
                it->updated_at = NowWall();
                PersistLocked();
            } else if (it->status == "done" &&
                       ::access(AudioPathLocked(*it).c_str(), R_OK) != 0) {
                it->status = "pending";   // 音频文件被清理，重新生成
                it->error.clear();
                PersistLocked();
            }
            need_gen = (it->status != "done") && !running_.count(use_id);
        }
        if (need_gen) {
            const std::string r = Generate(use_id);
            if (r.find("\"ok\":false") != std::string::npos) return r;
        }
        std::string state;
        for (int i = 0; i < 160; ++i) {   // 最多等 48s
            {
                std::lock_guard<std::mutex> g(mu_);
                Item *it = FindLocked(use_id);
                if (!it) return Err("语音记录丢失");
                state = it->status;
                if (state == "failed")
                    return Err(it->error.empty() ? "语音生成失败" : it->error);
                if (state == "done" && !running_.count(use_id)) break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
        if (state != "done") return Err("语音生成超时");
        return Play(use_id);
    }

    /** 交底预生成：按文案复用/登记语音库条目并等生成完成（不播放）。 */
    std::string PrepareSync(std::string text, double timeout_s = 90.0)
    {
        text = Trim(text);
        if (text.empty()) return "{\"ok\":true}";
        std::string use_id;
        bool need_gen = false;
        {
            std::lock_guard<std::mutex> g(mu_);
            Item *it = nullptr;
            for (auto &cand : items_) {
                if (cand.text != text) continue;
                const bool ready = cand.status == "done" &&
                    ::access(AudioPathLocked(cand).c_str(), R_OK) == 0;
                if (!it || ready) it = &cand;
                if (ready) break;
            }
            if (!it) {
                Item item;
                item.id = NewIdLocked();
                item.name = SpeechName(text);
                item.text = text;
                item.file = "voice_" + item.id + ".wav";
                item.status = "pending";
                item.created_at = item.updated_at = NowWall();
                items_.push_back(item);
                PersistLocked();
                it = &items_.back();
            } else if (it->status == "done" &&
                       ::access(AudioPathLocked(*it).c_str(), R_OK) != 0) {
                it->status = "pending";
                it->error.clear();
                PersistLocked();
            }
            use_id = it->id;
            need_gen = it->status != "done" && !running_.count(use_id);
        }
        if (need_gen) {
            const std::string r = Generate(use_id);
            if (r.find("\"ok\":false") != std::string::npos) return r;
        }
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(static_cast<long long>(timeout_s * 1000));
        while (std::chrono::steady_clock::now() < deadline) {
            {
                std::lock_guard<std::mutex> g(mu_);
                Item *it = FindLocked(use_id);
                if (!it) return Err("语音记录丢失");
                if (it->status == "failed")
                    return Err(it->error.empty() ? "语音生成失败" : it->error);
                if (it->status == "done" && !running_.count(use_id))
                    return "{\"ok\":true,\"id\":\"" + JsonEscape(use_id) + "\"}";
            }
            if (g_shutdown.load()) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(400));
        }
        return Err("语音生成超时");
    }

    std::string Play(const std::string &id)
    {
        std::string base;
        {
            std::lock_guard<std::mutex> g(mu_);
            const Item *it = FindLocked(id);
            if (!it) return Err("语音不存在");
            if (it->status != "done") return Err("尚未生成完成，请先生成");
            if (::access(AudioPathLocked(*it).c_str(), R_OK) != 0)
                return Err("音频文件缺失，请重新生成");
            base = "voice_" + it->id;   // 播报节点按 <audio_dir>/<name>.wav 查找
        }
        if (!play_) return Err("播报通道未就绪");
        return play_(base);
    }

    std::string Stop()
    {
        if (!stop_) return Err("播报通道未就绪");
        return stop_();
    }

private:
    struct Item {
        std::string id, name, text, status, file, error;
        double created_at = 0, updated_at = 0;
        double gen_started = 0;   // 本次生成开始时刻（0=未生成过）
        double gen_seconds = 0;   // 最近一次生成耗时（秒）
    };

    static double NowWall()
    {
        return std::chrono::duration<double>(
                   std::chrono::system_clock::now().time_since_epoch())
            .count();
    }

    std::string Err(const std::string &msg) const
    {
        return "{\"ok\":false,\"error\":\"" + JsonEscape(msg) + "\"}";
    }

    std::string MetaPathLocked() const { return dir_ + "/voices.tsv"; }
    std::string AudioPathLocked(const Item &it) const { return audio_ + "/" + it.file; }
    std::string TextPathLocked(const Item &it) const { return dir_ + "/text_" + it.id + ".txt"; }
    std::string LogPathLocked(const Item &it) const { return dir_ + "/gen_" + it.id + ".log"; }

    Item *FindLocked(const std::string &id)
    {
        for (auto &it : items_) if (it.id == id) return &it;
        return nullptr;
    }

    std::string NewIdLocked()
    {
        static const char *hex = "0123456789abcdef";
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_int_distribution<int> d(0, 15);
        std::string id;
        for (int i = 0; i < 8; ++i) id += hex[d(gen)];
        return id;
    }

    std::string ItemJson(const Item &it) const
    {
        std::ostringstream os;
        os << "{\"id\":\"" << JsonEscape(it.id) << "\""
           << ",\"name\":\"" << JsonEscape(it.name) << "\""
           << ",\"text\":\"" << JsonEscape(it.text) << "\""
           << ",\"status\":\"" << JsonEscape(it.status) << "\""
           << ",\"error\":\"" << JsonEscape(it.error) << "\""
           << ",\"has_audio\":" << (it.status == "done" ? "true" : "false")
           << ",\"created_at\":" << std::fixed << std::setprecision(3) << it.created_at
           << ",\"updated_at\":" << it.updated_at
           << ",\"gen_seconds\":" << it.gen_seconds << "}";
        return os.str();
    }

    void Load()
    {
        std::ifstream f(MetaPathLocked());
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty()) continue;
            std::vector<std::string> cols;
            std::string cur;
            for (size_t i = 0; i < line.size(); ++i) {
                if (line[i] == '\t') { cols.push_back(cur); cur.clear(); }
                else cur += line[i];
            }
            cols.push_back(cur);
            if (cols.size() < 7) continue;
            Item it;
            it.id = VUnesc(cols[0]);
            it.name = VUnesc(cols[1]);
            it.status = VUnesc(cols[2]);
            it.file = VUnesc(cols[3]);
            it.created_at = std::atof(cols[4].c_str());
            it.updated_at = std::atof(cols[5].c_str());
            it.text = VUnesc(cols[6]);
            it.error = cols.size() > 7 ? VUnesc(cols[7]) : "";
            it.gen_started = cols.size() > 8 ? std::atof(cols[8].c_str()) : 0.0;
            it.gen_seconds = cols.size() > 9 ? std::atof(cols[9].c_str()) : 0.0;
            if (it.id.empty()) continue;
            // 上次进程退出时正在生成的，统一回到“待生成”（任务已经不在）
            if (it.status == "generating") {
                it.status = "pending";
                it.gen_started = 0;
            }
            items_.push_back(std::move(it));
        }
    }

    void PersistLocked()
    {
        std::ofstream f(MetaPathLocked() + ".tmp", std::ios::binary | std::ios::trunc);
        if (!f) return;
        for (const auto &it : items_) {
            f << VEsc(it.id) << '\t' << VEsc(it.name) << '\t' << VEsc(it.status) << '\t'
              << VEsc(it.file) << '\t' << std::fixed << std::setprecision(3)
              << it.created_at << '\t' << it.updated_at << '\t' << VEsc(it.text)
              << '\t' << VEsc(it.error)
              << '\t' << it.gen_started << '\t' << it.gen_seconds << '\n';
        }
        f.close();
        std::error_code ec;
        std::filesystem::rename(MetaPathLocked() + ".tmp", MetaPathLocked(), ec);
    }

    void Reap()
    {
        std::lock_guard<std::mutex> g(mu_);
        bool changed = false;
        for (auto it = running_.begin(); it != running_.end();) {
            int st = 0;
            const pid_t r = ::waitpid(it->second, &st, WNOHANG);
            if (r == 0) { ++it; continue; }
            Item *item = FindLocked(it->first);
            if (item) {
                const bool ok = (r == it->second) && WIFEXITED(st) &&
                                WEXITSTATUS(st) == 0 &&
                                ::access(AudioPathLocked(*item).c_str(), R_OK) == 0;
                if (ok) {
                    item->status = "done";
                    item->error.clear();
                } else {
                    item->status = "failed";
                    std::ostringstream e;
                    e << "生成失败";
                    if (WIFEXITED(st)) e << "（exit " << WEXITSTATUS(st) << "）";
                    e << "，详见 " << LogPathLocked(*item);
                    item->error = e.str();
                }
                item->updated_at = NowWall();
                if (item->gen_started > 0)
                    item->gen_seconds = item->updated_at - item->gen_started;
                changed = true;
                std::cout << "[voice] generate " << (ok ? "done" : "failed")
                          << " id=" << item->id << std::endl;
            }
            it = running_.erase(it);
        }
        if (changed) PersistLocked();
    }

    std::mutex mu_;
    std::vector<Item> items_;
    std::map<std::string, pid_t> running_;
    std::string dir_, audio_, py_, script_;
    std::function<std::string(const std::string &)> play_;
    std::function<std::string()> stop_;
};

// ════════════════════════════════════════════════════════════════════════════
//  交底播报调度（原 briefing_director.py 并入本进程）
//
//  平台任务里的 /briefing/play 步骤只负责「触发」，真正逐条播报在这里：
//    GET  {platform}/api/robot/briefings/{id}           拉逐条脚本
//    逐条：语音库复用/生成 → /rl_briefing/play 播放 → 按 wav 时长等
//          POST {platform}/api/robot/briefings/{id}/progress 回报进度
//  状态统一发 /rl_briefing/status（playing: / done: 交底 … / interrupted:）
//  「stop」由任务取消或平台取消时发到 /briefing/play，整轮立即停下。
// ════════════════════════════════════════════════════════════════════════════

struct BriefingScriptItem
{
    std::string key;
    std::string section;
    std::string text;
};

static const char *BriefSkipWs(const char *p, const char *end)
{
    while (p < end && std::isspace(static_cast<unsigned char>(*p))) ++p;
    return p;
}

static void BriefAppendUtf8(std::string *out, unsigned int cp)
{
    if (cp <= 0x7F) {
        out->push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
        out->push_back(static_cast<char>(0xC0 | (cp >> 6)));
        out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0xFFFF) {
        out->push_back(static_cast<char>(0xE0 | (cp >> 12)));
        out->push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        out->push_back(static_cast<char>(0xF0 | (cp >> 18)));
        out->push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
        out->push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    }
}

/** 解析 JSON 字符串（含 \uXXXX 转义），指针停在收尾引号之后。 */
static bool BriefParseString(const char **pp, const char *end, std::string *out)
{
    const char *p = BriefSkipWs(*pp, end);
    if (p >= end || *p != '"') return false;
    ++p;
    out->clear();
    while (p < end) {
        const char ch = *p++;
        if (ch == '"') {
            *pp = p;
            return true;
        }
        if (ch != '\\') {
            out->push_back(ch);
            continue;
        }
        if (p >= end) return false;
        const char esc = *p++;
        switch (esc) {
        case '"': out->push_back('"'); break;
        case '\\': out->push_back('\\'); break;
        case '/': out->push_back('/'); break;
        case 'b': out->push_back('\b'); break;
        case 'f': out->push_back('\f'); break;
        case 'n': out->push_back('\n'); break;
        case 'r': out->push_back('\r'); break;
        case 't': out->push_back('\t'); break;
        case 'u': {
            auto hex4 = [&](unsigned int *v) -> bool {
                if (p + 4 > end) return false;
                unsigned int x = 0;
                for (int i = 0; i < 4; ++i) {
                    const char c = *p++;
                    x <<= 4;
                    if (c >= '0' && c <= '9') x |= static_cast<unsigned int>(c - '0');
                    else if (c >= 'a' && c <= 'f') x |= static_cast<unsigned int>(c - 'a' + 10);
                    else if (c >= 'A' && c <= 'F') x |= static_cast<unsigned int>(c - 'A' + 10);
                    else return false;
                }
                *v = x;
                return true;
            };
            unsigned int cp = 0;
            if (!hex4(&cp)) return false;
            // 代理对（emoji 等）：\uD83D\uDE00 → 单个码点
            if (cp >= 0xD800 && cp <= 0xDBFF && p + 6 <= end && p[0] == '\\' && p[1] == 'u') {
                const char *save = p;
                p += 2;
                unsigned int lo = 0;
                if (hex4(&lo) && lo >= 0xDC00 && lo <= 0xDFFF)
                    cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                else
                    p = save;
            }
            BriefAppendUtf8(out, cp);
            break;
        }
        default: out->push_back(esc); break;
        }
    }
    return false;
}

/** 跳过一个任意 JSON 值，指针移到值之后。 */
static bool BriefSkipValue(const char **pp, const char *end)
{
    const char *p = BriefSkipWs(*pp, end);
    if (p >= end) return false;
    if (*p == '"') {
        std::string tmp;
        if (!BriefParseString(&p, end, &tmp)) return false;
        *pp = p;
        return true;
    }
    if (*p == '{' || *p == '[') {
        const char open = *p;
        const char close = (open == '{') ? '}' : ']';
        int depth = 0;
        bool in_str = false, esc = false;
        for (; p < end; ++p) {
            const char c = *p;
            if (in_str) {
                if (esc) esc = false;
                else if (c == '\\') esc = true;
                else if (c == '"') in_str = false;
                continue;
            }
            if (c == '"') in_str = true;
            else if (c == open) ++depth;
            else if (c == close && --depth == 0) {
                *pp = p + 1;
                return true;
            }
        }
        return false;
    }
    const char *q = p;
    while (q < end && *q != ',' && *q != '}' && *q != ']' &&
           !std::isspace(static_cast<unsigned char>(*q))) ++q;
    if (q == p) return false;
    *pp = q;
    return true;
}

/** 取顶层对象的某个字段原始文本。 */
static bool BriefTopField(const std::string &json, const std::string &key,
                          std::string *raw)
{
    const char *p = json.c_str();
    const char *end = p + json.size();
    p = BriefSkipWs(p, end);
    if (p >= end || *p != '{') return false;
    ++p;
    while (p < end) {
        p = BriefSkipWs(p, end);
        if (p >= end || *p == '}') return false;
        std::string k;
        if (!BriefParseString(&p, end, &k)) return false;
        p = BriefSkipWs(p, end);
        if (p >= end || *p != ':') return false;
        ++p;
        const char *vs = BriefSkipWs(p, end);
        const char *ve = vs;
        if (!BriefSkipValue(&ve, end)) return false;
        if (k == key) {
            *raw = std::string(vs, ve);
            return true;
        }
        p = BriefSkipWs(ve, end);
        if (p < end && *p == ',') ++p;
    }
    return false;
}

/** 兼容纯数字 / JSON / 内嵌一层 JSON 的 data 字段。 */
/// 从消息中取出 "script": {...} 的完整对象（字符串感知的括号配对）
static bool BriefExtractObject(const std::string &raw, const std::string &key,
                               std::string *out)
{
    if (!out) return false;
    const std::string pat = "\"" + key + "\"";
    size_t pos = raw.find(pat);
    if (pos == std::string::npos) return false;
    pos = raw.find('{', pos + pat.size());
    if (pos == std::string::npos) return false;
    int depth = 0;
    bool in_str = false, esc = false;
    for (size_t i = pos; i < raw.size(); ++i) {
        const char c = raw[i];
        if (in_str) {
            if (esc) esc = false;
            else if (c == '\\') esc = true;
            else if (c == '"') in_str = false;
            continue;
        }
        if (c == '"') { in_str = true; continue; }
        if (c == '{') ++depth;
        else if (c == '}' && --depth == 0) {
            *out = raw.substr(pos, i - pos + 1);
            return true;
        }
    }
    return false;
}

static int BriefParseIdRaw(const std::string &raw)
{
    const std::string t = Trim(raw);
    if (t.empty()) return 0;
    if (t.front() == '"') {
        const char *p = t.c_str();
        std::string inner;
        if (BriefParseString(&p, t.c_str() + t.size(), &inner))
            return BriefParseIdRaw(inner);
        return 0;
    }
    bool digits = true;
    for (char c : t) {
        if (!std::isdigit(static_cast<unsigned char>(c))) { digits = false; break; }
    }
    if (digits) {
        const long v = std::strtol(t.c_str(), nullptr, 10);
        return v > 0 ? static_cast<int>(v) : 0;
    }
    if (t.front() == '{') {
        for (const char *key : {"briefing_id", "briefingId", "id", "data"}) {
            std::string sub;
            if (!BriefTopField(t, key, &sub)) continue;
            const int v = BriefParseIdRaw(sub);
            if (v > 0) return v;
        }
    }
    return 0;
}

/** 解析平台返回的交底脚本：code + items[{key,section,text}]。 */
static bool BriefParseScript(const std::string &json, std::string *code,
                             std::vector<BriefingScriptItem> *items)
{
    const char *p = json.c_str();
    const char *end = p + json.size();
    p = BriefSkipWs(p, end);
    if (p >= end || *p != '{') return false;
    ++p;
    bool have_items = false;
    while (p < end) {
        p = BriefSkipWs(p, end);
        if (p >= end || *p == '}') break;
        std::string k;
        if (!BriefParseString(&p, end, &k)) return false;
        p = BriefSkipWs(p, end);
        if (p >= end || *p != ':') return false;
        ++p;
        p = BriefSkipWs(p, end);
        if (k == "code") {
            if (!BriefParseString(&p, end, code)) return false;
        } else if (k == "items" && p < end && *p == '[') {
            ++p;
            while (p < end) {
                p = BriefSkipWs(p, end);
                if (p < end && *p == ']') { ++p; break; }
                if (p >= end || *p != '{') return false;
                ++p;
                BriefingScriptItem item;
                while (p < end) {
                    p = BriefSkipWs(p, end);
                    if (p < end && *p == '}') { ++p; break; }
                    std::string ik;
                    if (!BriefParseString(&p, end, &ik)) return false;
                    p = BriefSkipWs(p, end);
                    if (p >= end || *p != ':') return false;
                    ++p;
                    p = BriefSkipWs(p, end);
                    if (ik == "key" || ik == "section" || ik == "text") {
                        std::string v;
                        if (!BriefParseString(&p, end, &v)) return false;
                        if (ik == "key") item.key = v;
                        else if (ik == "section") item.section = v;
                        else item.text = v;
                    } else if (!BriefSkipValue(&p, end)) {
                        return false;
                    }
                    p = BriefSkipWs(p, end);
                    if (p < end && *p == ',') ++p;
                }
                items->push_back(item);
                p = BriefSkipWs(p, end);
                if (p < end && *p == ',') ++p;
            }
            have_items = true;
        } else if (!BriefSkipValue(&p, end)) {
            return false;
        }
        p = BriefSkipWs(p, end);
        if (p < end && *p == ',') ++p;
    }
    return have_items;
}

/** 章节标题口语化：下面播报<章节>。 */
static std::string BriefSectionSpeech(const std::string &section)
{
    const std::string text = Trim(section);
    std::string out;
    for (size_t i = 0; i < text.size();) {
        if (text.compare(i, 2, "·") == 0) {
            out += "，";
            i += 2;
            continue;
        }
        out.push_back(text[i++]);
    }
    return out.empty() ? std::string() : ("下面播报" + out);
}

static unsigned long long BriefTextHash(const std::string &text)
{
    unsigned long long h = 1469598103934665603ULL;
    for (unsigned char c : text) {
        h ^= c;
        h *= 1099511628211ULL;
    }
    return h;
}

static bool BriefParseHttpBase(const std::string &url, std::string *host, int *port)
{
    std::string rest = Trim(url);
    if (rest.rfind("http://", 0) == 0) rest = rest.substr(7);
    const size_t slash = rest.find('/');
    if (slash != std::string::npos) rest = rest.substr(0, slash);
    if (rest.empty()) return false;
    const size_t colon = rest.rfind(':');
    if (colon == std::string::npos) {
        *host = rest;
        *port = 80;
    } else {
        *host = rest.substr(0, colon);
        *port = std::atoi(rest.c_str() + colon + 1);
    }
    return !host->empty() && *port > 0;
}

struct BriefHttpResult
{
    int status = 0;
    std::string body;
    std::string error;
};

/** 一次性的平台 HTTP 请求（阻塞式，带超时）。 */
static bool BriefHttpCall(const std::string &host, int port,
                          const std::string &method, const std::string &path,
                          const std::string &token, const std::string &body,
                          int timeout_ms, BriefHttpResult *out)
{
    struct addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *ai = nullptr;
    if (::getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &ai) != 0 || !ai) {
        out->error = "平台地址解析失败: " + host;
        return false;
    }
    int fd = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
    if (fd < 0) {
        ::freeaddrinfo(ai);
        out->error = "创建套接字失败";
        return false;
    }
    timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    if (::connect(fd, ai->ai_addr, ai->ai_addrlen) != 0) {
        out->error = "连接平台失败: " + host + ":" + std::to_string(port);
        ::close(fd);
        ::freeaddrinfo(ai);
        return false;
    }
    ::freeaddrinfo(ai);
    std::string req = method + " " + path + " HTTP/1.1\r\nHost: " + host + ":" +
                      std::to_string(port) + "\r\nConnection: close\r\n";
    if (!token.empty()) req += "X-Robot-Token: " + token + "\r\n";
    if (method == "POST") {
        req += "Content-Type: application/json\r\nContent-Length: " +
               std::to_string(body.size()) + "\r\n";
    }
    req += "\r\n";
    if (method == "POST") req += body;
    size_t off = 0;
    while (off < req.size()) {
        const ssize_t n = ::send(fd, req.data() + off, req.size() - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        out->error = "发送请求失败";
        ::close(fd);
        return false;
    }
    std::string raw;
    char buf[8192];
    while (raw.size() < 8u * 1024 * 1024) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n > 0) {
            raw.append(buf, static_cast<size_t>(n));
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        break;
    }
    ::close(fd);
    const size_t he = raw.find("\r\n\r\n");
    if (he == std::string::npos) {
        out->error = "响应格式错误";
        return false;
    }
    const std::string head = raw.substr(0, he);
    const size_t sp = head.find(' ');
    out->status = (sp == std::string::npos) ? 0 : std::atoi(head.c_str() + sp + 1);
    out->body = raw.substr(he + 4);
    return true;
}

/** 读 wav 头算时长（拿不到返回 0，调用方按字数估算）。 */
static double BriefWavSeconds(const std::string &path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return 0.0;
    auto le32 = [](const char *p) -> unsigned int {
        return static_cast<unsigned int>(static_cast<unsigned char>(p[0])) |
               (static_cast<unsigned int>(static_cast<unsigned char>(p[1])) << 8) |
               (static_cast<unsigned int>(static_cast<unsigned char>(p[2])) << 16) |
               (static_cast<unsigned int>(static_cast<unsigned char>(p[3])) << 24);
    };
    char hdr[12];
    f.read(hdr, 12);
    if (f.gcount() != 12 || std::memcmp(hdr, "RIFF", 4) != 0 ||
        std::memcmp(hdr + 8, "WAVE", 4) != 0) return 0.0;
    unsigned int byte_rate = 0;
    while (f) {
        char ck[8];
        f.read(ck, 8);
        if (f.gcount() != 8) break;
        const unsigned int size = le32(ck + 4);
        if (std::memcmp(ck, "fmt ", 4) == 0) {
            char fmt[16] = {0};
            const unsigned int want = std::min<unsigned int>(
                size, static_cast<unsigned int>(sizeof(fmt)));
            f.read(fmt, static_cast<std::streamsize>(want));
            if (want >= 12) byte_rate = le32(fmt + 8);
            if (size > want)
                f.seekg(static_cast<std::streamoff>(size - want), std::ios::cur);
        } else if (std::memcmp(ck, "data", 4) == 0) {
            if (byte_rate)
                return static_cast<double>(size) / static_cast<double>(byte_rate);
            break;
        } else {
            f.seekg(static_cast<std::streamoff>(size), std::ios::cur);
        }
        if (size & 1u) f.seekg(1, std::ios::cur);
    }
    return 0.0;
}

/** 交底播报调度：单线程逐条播报，新请求打断旧的。 */
class BriefingDirector
{
public:
    using StatusFn = std::function<void(const std::string &)>;

    BriefingDirector(std::string base, std::string token, std::string audio_dir,
                     VoiceLibrary *voice, StatusFn status)
        : base_(std::move(base)), token_(std::move(token)),
          audio_dir_(std::move(audio_dir)), voice_(voice), status_(std::move(status))
    {
        BriefParseHttpBase(base_, &host_, &port_);
    }

    void Start()
    {
        if (voice_ == nullptr) {
            std::cout << "[briefing] 语音库未就绪，播报调度停用" << std::endl;
            return;
        }
        std::thread([this] { Loop(); }).detach();
        // 平台地址可缺省：脚本随 /briefing/play 消息下发，缺省时只是不回报进度
        std::cout << "[briefing] 播报调度已并入 web_server: platform="
                  << (host_.empty() ? std::string("未配置（仅本地播报）") : base_)
                  << "（/briefing/play、/briefing/prepare）" << std::endl;
    }

    void RequestPlay(int id)
    {
        if (id <= 0) return;
        {
            std::lock_guard<std::mutex> g(mu_);
            script_body_.clear();
            pending_ = id;
            stop_.store(false);
        }
        cv_.notify_all();
    }

    /// 平台把交底脚本直接放进 /briefing/play 消息，省掉回连平台取脚本
    void RequestPlayScript(int id, const std::string &script_json)
    {
        if (id <= 0 || script_json.empty()) { RequestPlay(id); return; }
        {
            std::lock_guard<std::mutex> g(mu_);
            script_body_ = script_json;
            pending_ = id;
            stop_.store(false);
        }
        cv_.notify_all();
    }

    void RequestPrepare(int id)
    {
        if (id <= 0) return;
        {
            std::lock_guard<std::mutex> g(mu_);
            if (!preparing_.insert(id).second) return;
        }
        std::thread([this, id] {
            Prepare(id);
            std::lock_guard<std::mutex> g(mu_);
            preparing_.erase(id);
        }).detach();
    }

    void RequestStop()
    {
        stop_.store(true);
        {
            std::lock_guard<std::mutex> g(mu_);
            pending_ = 0;
        }
        cv_.notify_all();
        // voice_->Stop() 会再回到 briefing_bridge::play("stop")，这里加锁避免递归
        if (!in_stop_.exchange(true)) {
            if (voice_) voice_->Stop();
            in_stop_.store(false);
        }
        if (playing_.load() > 0)
            Status("interrupted: 交底 " + std::to_string(playing_.load()));
        else
            Status("stopped");
    }

private:
    void Loop()
    {
        while (!g_shutdown.load()) {
            int id = 0;
            {
                std::unique_lock<std::mutex> lk(mu_);
                cv_.wait_for(lk, std::chrono::milliseconds(500), [this] {
                    return pending_ != 0 || g_shutdown.load();
                });
                id = pending_;
                pending_ = 0;
            }
            if (!id || g_shutdown.load()) continue;
            Play(id);
        }
    }

    void Status(const std::string &text) const
    {
        if (status_) status_(text);
    }

    bool Wait(double seconds)
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(
                static_cast<long long>(std::max(0.2, seconds) * 1000));
        while (std::chrono::steady_clock::now() < deadline) {
            if (stop_.load() || g_shutdown.load()) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        return true;
    }

    bool Speak(const std::string &text)
    {
        if (text.empty()) return true;
        if (stop_.load() || g_shutdown.load()) return false;
        const std::string id = "bd_" + std::to_string(BriefTextHash(text));
        const std::string r = voice_->Speak(id, text);
        if (r.find("\"ok\":false") != std::string::npos) {
            std::cerr << "[briefing] 播报失败: " << r << std::endl;
            return false;
        }
        std::string cmd;
        if (!BriefTopField(r, "cmd", &cmd)) return Wait(0.5);
        std::string base = Trim(cmd);
        if (!base.empty() && base.front() == '"') {
            const char *p = base.c_str();
            std::string inner;
            if (BriefParseString(&p, base.c_str() + base.size(), &inner)) base = inner;
        }
        double sec = BriefWavSeconds(audio_dir_ + "/" + base + ".wav");
        if (sec <= 0.0) {
            size_t chars = 0;
            for (size_t i = 0; i < text.size();) {
                const unsigned char c = static_cast<unsigned char>(text[i]);
                i += (c < 0x80) ? 1 : ((c >> 5) == 0x6 ? 2 : ((c >> 4) == 0xE ? 3 : 4));
                ++chars;
            }
            sec = std::max(0.6, static_cast<double>(chars) * 0.22);
        }
        return Wait(sec + 0.3);
    }

    void Report(int id, const std::string &key, const std::string &state)
    {
        // 桥已连接：直接经桥回报，零配置，也不会因为平台地址不通把播报卡住
        if (platform_bridge::Connected())
        {
            platform_bridge::SendBriefingProgress(id, key, state);
            return;
        }
        if (host_.empty() || port_ <= 0 || token_.empty()) return;  // 未配置平台：不回报
        std::string body = "{\"state\":\"" + state + "\"";
        if (!key.empty()) body += ",\"key\":\"" + JsonEscape(key) + "\"";
        body += "}";
        BriefHttpResult res;
        if (!BriefHttpCall(host_, port_, "POST",
                           "/api/robot/briefings/" + std::to_string(id) + "/progress",
                           token_, body, 2000, &res) ||
            res.status / 100 != 2) {
            std::cerr << "[briefing] 进度回报失败: 交底 " << id << " key=" << key
                      << " state=" << state << std::endl;
        }
    }

    void Play(int id)
    {
        std::string inline_body;
        {
            std::lock_guard<std::mutex> g(mu_);
            inline_body.swap(script_body_);
        }
        // 平台经桥推送并缓存的脚本优先（零配置路径）
        if (inline_body.empty()) inline_body = platform_bridge::BriefingScript(id);
        playing_.store(id);
        Status("playing: 交底 " + std::to_string(id));
        BriefHttpResult res;
        if (!inline_body.empty()) {
            // 脚本随消息下发：不需要平台地址与设备令牌
            res.status = 200;
            res.body = inline_body;
        } else if (!BriefHttpCall(host_, port_, "GET",
                           "/api/robot/briefings/" + std::to_string(id),
                           token_, "", 15000, &res) ||
            res.status / 100 != 2) {
            const std::string why = res.error.empty()
                ? ("HTTP " + std::to_string(res.status)) : res.error;
            std::cerr << "[briefing] 拉取交底 " << id << " 失败: " << why << std::endl;
            Status("nothing played: 交底 " + std::to_string(id) + " 拉取失败");
            Report(id, "", "failed");
            playing_.store(0);
            return;
        }
        std::vector<BriefingScriptItem> items;
        std::string code;
        if (!BriefParseScript(res.body, &code, &items)) {
            Status("nothing played: 交底 " + std::to_string(id) + " 脚本为空");
            Report(id, "", "failed");
            playing_.store(0);
            return;
        }
        std::cout << "[briefing] 开始播报交底 "
                  << (code.empty() ? std::to_string(id) : code)
                  << "，共 " << items.size() << " 条" << std::endl;
        std::string last_section;
        auto abort_play = [&](bool stopped) {
            if (stopped) Report(id, "", "stopped");
            Status("interrupted: 交底 " + std::to_string(id));
            playing_.store(0);
        };
        for (const auto &it : items) {
            if (stop_.load() || g_shutdown.load()) { abort_play(stop_.load()); return; }
            if (!it.section.empty() && it.section != last_section) {
                if (!Speak(BriefSectionSpeech(it.section))) { abort_play(false); return; }
                last_section = it.section;
            }
            if (!Speak(it.text)) { abort_play(false); return; }
            if (!it.key.empty()) Report(id, it.key, "playing");
        }
        if (stop_.load() || g_shutdown.load()) { abort_play(stop_.load()); return; }
        Report(id, "", "done");
        const std::string label = code.empty() ? std::to_string(id) : code;
        Status("done: 交底 " + label);
        std::cout << "[briefing] 交底 " << label << " 播报完成" << std::endl;
        playing_.store(0);
    }

    void Prepare(int id)
    {
        BriefHttpResult res;
        if (!BriefHttpCall(host_, port_, "GET",
                           "/api/robot/briefings/" + std::to_string(id),
                           token_, "", 15000, &res) ||
            res.status / 100 != 2) {
            std::cerr << "[briefing] 预生成拉取交底 " << id << " 失败" << std::endl;
            return;
        }
        std::vector<BriefingScriptItem> items;
        std::string code;
        if (!BriefParseScript(res.body, &code, &items)) return;
        std::set<std::string> seen;
        int done = 0, total = 0;
        for (const auto &it : items) {
            const std::string raw[2] = {BriefSectionSpeech(it.section), it.text};
            for (const std::string &value : raw) {
                const std::string text = Trim(value);
                if (text.empty() || !seen.insert(text).second) continue;
                ++total;
                const std::string r = voice_->PrepareSync(text);
                if (r.find("\"ok\":false") != std::string::npos)
                    std::cerr << "[briefing] 预生成失败（跳过）：" << r << std::endl;
                else
                    ++done;
                if (g_shutdown.load()) return;
            }
        }
        std::cout << "[briefing] 预生成完成 " << done << "/" << total << "：交底 "
                  << (code.empty() ? std::to_string(id) : code) << std::endl;
    }

    std::string base_, token_, audio_dir_, host_;
    std::string script_body_;   // /briefing/play 随消息下发的脚本
    int port_ = 0;
    VoiceLibrary *voice_ = nullptr;
    StatusFn status_;
    std::mutex mu_;
    std::condition_variable cv_;
    int pending_ = 0;
    std::atomic<bool> stop_{false};
    std::atomic<bool> in_stop_{false};
    std::atomic<int> playing_{0};
    std::set<int> preparing_;
};

int main(int argc, char **argv)
{
    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);
    std::signal(SIGPIPE, SIG_IGN);

    std::cout << "[version] jxg-web v" << APP_VERSION
              << " build " << BUILD_NUMBER
              << " built " << BUILD_TIMESTAMP << std::endl;

    const bool brain_role = IsBrainRole();
    std::cout << "[web] role=" << (brain_role ? "brain" : "cerebellum") << std::endl;
    // 必须在 rclcpp::init() 之前: CycloneDDS 只在创建 participant 时读一次配置
    EnsureDdsConfig();
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(brain_role ? "brain_web_bridge_node" : "rl_web_bridge_node");

    // 与 rl_real 发布端一致: reliable + volatile, KeepLast(10)
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    // 高频状态话题: 订阅端只要最新值。best_effort + 深度 1, 执行器忙时丢旧帧,
    // 避免 reliable 重传/排队放大 DDS 反序列化成本; reliable 发布端与 best_effort 订阅兼容.
    const auto qos_fast = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    // ---- 上行: 浏览器 -> ROS ----
    // 浏览器速度走「独占话题」/rl_real/web_cmd_vel:rl_real 据此区分来源,实现 Web 对
    // ROS 大脑(/rl_real/cmd_vel)的事件触发式速度独占。行为命令等仍走原话题。
    auto pub_cmd_vel  = node->create_publisher<geometry_msgs::msg::Twist>("/rl_real/web_cmd_vel", qos);
    auto pub_command  = node->create_publisher<std_msgs::msg::String>("/rl_real/web_command", qos);
    // 管控平台指令走 rl_real_JXG 的通用命令话题(与 ros_bridge_client.py 行为一致)
    auto pub_ros_command = node->create_publisher<std_msgs::msg::String>("/rl_real/command", qos);
    auto pub_imu      = node->create_publisher<std_msgs::msg::Bool>("/rl_real/imu_stream_enable", qos);
    auto pub_ack      = node->create_publisher<std_msgs::msg::String>("/rl_real/notify_ack", qos);
    auto pub_check    = node->create_publisher<std_msgs::msg::String>("/rl_real/check_stand", qos);
    // BMS 电池状态:1Hz 发布给 rl_real_JXG 做低电量判断
    // data=[soc%, voltage_V, current_A, alarm_bits, online(0/1)]
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_bms;
    if (!brain_role) pub_bms = node->create_publisher<std_msgs::msg::Float32MultiArray>("/rl_real/bms_state", qos);

    // 订阅 shared_ptr 必须持有到进程结束,否则 create_subscription 返回值析构即退订
    // 提前声明, brain_role 块里就可以用了
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;

    // ---- 大脑独有: 任务执行链路, 省掉 relay 9101 ----
    // webserver 本身就是 ROS2 节点, 直接 pub /dog/mission + /dog/mission_cmd,
    // 直接 sub /dog/mission_status 缓存给 GET /api/mission/state.
    // 回调注入 mission_bridge 命名空间, 供 web_bridge.cpp 的 HTTP handler 调用.
    static std::mutex mission_mu;
    static std::string mission_status_cache;
    static double mission_status_ts = 0.0;
    static std::string navigation_origin_cache;
    static double navigation_origin_ts = 0.0;

    // ---- 大脑独有: 点云链路 (Livox + 里程计 -> 世界系体素快照) ----
    static std::shared_ptr<CloudBuffer> cloud_buf;
    static std::shared_ptr<NavPoseBuffer> nav_pose_buf;
    if (brain_role) {
        auto pub_mission     = node->create_publisher<std_msgs::msg::String>("/dog/mission", qos);
        auto pub_mission_cmd = node->create_publisher<std_msgs::msg::String>("/dog/mission_cmd", qos);

        mission_bridge::pub_mission = [pub_mission](const std::string &body) {
            std_msgs::msg::String m; m.data = body; pub_mission->publish(m);
        };
        mission_bridge::pub_mission_cmd = [pub_mission_cmd](const std::string &cmd) {
            std_msgs::msg::String m; m.data = cmd; pub_mission_cmd->publish(m);
        };
        mission_bridge::get_mission_state = [&]() -> std::string {
            std::lock_guard<std::mutex> g(mission_mu);
            // origin 与 status 各自独立: /dog/mission_status 可能无发布者(任务链路未启动),
            // 但 /navigation_origin 已由定位链路发布, 不能让 status 缺失吞掉 origin.
            const double ts = std::max(mission_status_ts, navigation_origin_ts);
            std::string ts_str = std::to_string(ts);
            std::string origin_str = navigation_origin_cache.empty() ? "null" : navigation_origin_cache;
            std::string status_str = mission_status_cache.empty()
                ? "null"
                : "{\"ts\":" + std::to_string(mission_status_ts) + ",\"data\":" + mission_status_cache + "}";
            return "{\"ts\":" + ts_str + ",\"origin\":" + origin_str + ",\"status\":" + status_str + "}";
        };

        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/dog/mission_status", qos,
            [&](const std_msgs::msg::String::SharedPtr m) {
                std::lock_guard<std::mutex> g(mission_mu);
                mission_status_cache = m->data;
                mission_status_ts = node->now().seconds();
            }));
        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/navigation_origin", qos,
            [&](const std_msgs::msg::String::SharedPtr m) {
                std::lock_guard<std::mutex> g(mission_mu);
                navigation_origin_cache = m->data;
                navigation_origin_ts = node->now().seconds();
            }));

        // ── 点云: 订阅 Livox 原始帧 + 里程计, 回调注入 mission_bridge ──
        cloud_buf = std::make_shared<CloudBuffer>();
        cloud_buf->SetNode(node);
        const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(5))
                                    .best_effort().durability_volatile();
        auto pc2_buf = std::make_shared<Pc2Buffer>();
        subs.push_back(node->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lidar_points", cloud_qos,
            [pc2_buf](sensor_msgs::msg::PointCloud2::SharedPtr m) { pc2_buf->OnPc2(m); }));
        subs.push_back(node->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered", cloud_qos,
            [cloud_buf](sensor_msgs::msg::PointCloud2::SharedPtr m) { cloud_buf->OnCloud(m); }));
        subs.push_back(node->create_subscription<nav_msgs::msg::Odometry>(
            "/aft_mapped_to_init", qos,
            [cloud_buf](const nav_msgs::msg::Odometry::SharedPtr m) {
                cloud_buf->OnOdom(m);
            }));

        mission_bridge::get_cloud_bin = [cloud_buf]() { return cloud_buf->GetBin(); };
        mission_bridge::get_cloud_bin_packed = [cloud_buf](int mode) {
            return cloud_buf->GetBinPacked(mode);
        };
        mission_bridge::get_cloud_meta = [cloud_buf]() { return cloud_buf->GetMeta(); };
        mission_bridge::reset_cloud = [cloud_buf]() { cloud_buf->Reset(); };
        mission_bridge::set_accum = [cloud_buf](bool on) { cloud_buf->SetAccum(on); };

        // ── 导航位姿: 直接订阅 /lidar_data (best_effort), 供页面 HUD 拉取 ──
        // 页面不再经 rosbridge 订阅该话题: rosbridge 的 RELIABLE 读端会在
        // 长时间不确认时把发布端的 KEEP_LAST 队列堵死, 表现为位姿突然不更新。
        nav_pose_buf = std::make_shared<NavPoseBuffer>();
        subs.push_back(node->create_subscription<ros2_tools::msg::LidarPose>(
            "/lidar_data", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
            [nav_pose_buf](const ros2_tools::msg::LidarPose::SharedPtr m) {
                nav_pose_buf->OnPose(m);
            }));
        mission_bridge::get_slam_pose = [nav_pose_buf]() { return nav_pose_buf->Json(); };

        // ── 原始雷达帧: 已在上面的 /livox/lidar 回调里同步写入 Pc2Buffer ──
        mission_bridge::get_pc2_bin  = [pc2_buf]() { return pc2_buf->GetBin(); };
        mission_bridge::get_pc2_meta = [pc2_buf]() { return pc2_buf->GetMeta(); };
        std::cout << "[web] brain lidar pc2 bridge ready (sub /lidar_points)" << std::endl;

        // ── 相机采集 (替代 web/camera_stream.py): 彩色 JPEG + 两路红外 ──
        static std::shared_ptr<CameraBuffer> cam_buf = std::make_shared<CameraBuffer>();
        const auto cam_qos = rclcpp::QoS(rclcpp::KeepLast(2))
                                 .best_effort().durability_volatile();
        // 彩色订阅单独持有: 相机重新枚举后旧订阅可能匹配不上新的 publisher,
        // 由自愈线程调用 SetColorResubscribe 原地重建 (不进 subs, 避免旧对象累积)
        static std::shared_ptr<rclcpp::SubscriptionBase> color_sub;
        auto make_color_sub = [node, cam_qos, cam_buf]() {
            return node->create_subscription<sensor_msgs::msg::CompressedImage>(
                "/camera/camera/color/image_rect_raw/compressed", cam_qos,
                [cam_buf](const sensor_msgs::msg::CompressedImage::SharedPtr m) {
                    cam_buf->OnColor(m);
                });
        };
        color_sub = make_color_sub();
        cam_buf->SetColorResubscribe([make_color_sub]() { color_sub = make_color_sub(); });
        subs.push_back(node->create_subscription<sensor_msgs::msg::Image>(
            "/camera/camera/infra1/image_rect_raw", cam_qos,
            [cam_buf](const sensor_msgs::msg::Image::SharedPtr m) {
                cam_buf->OnIr(m, 1);
            }));
        subs.push_back(node->create_subscription<sensor_msgs::msg::Image>(
            "/camera/camera/infra2/image_rect_raw", cam_qos,
            [cam_buf](const sensor_msgs::msg::Image::SharedPtr m) {
                cam_buf->OnIr(m, 2);
            }));
        camera_bridge::get_frame = [cam_buf](int cam) { return cam_buf->GetFrame(cam); };
        camera_bridge::get_state = [cam_buf](int cam) { return cam_buf->GetState(cam); };
        cam_buf->StartWatchdog();
        StartCameraNicWatchdog();   // 相机 USB 网卡重新枚举后自动重启(重建 DDS)
        std::cout << "[web] brain camera capture ready (sub color + infra1/2)"
                  << std::endl;

        // ── YOLO 裁剪画面: 供 /api/yolo/frame 对外展示 ──
        // 订阅本身就是开关: 没有订阅者时 yolo_node 不会编码 JPEG。
        for (int i = 0; i < yolo_frame_bridge::kSlotCount; ++i) {
            const std::string yolo_topic =
                "/yolo/s" + std::to_string(i + 1) + "/frame/compressed";
            subs.push_back(node->create_subscription<sensor_msgs::msg::CompressedImage>(
                yolo_topic, rclcpp::QoS(rclcpp::KeepLast(2)).best_effort(),
                [i](const sensor_msgs::msg::CompressedImage::SharedPtr m) {
                    if (!m || m->data.empty()) return;
                    const double ts = std::chrono::duration<double>(
                        std::chrono::system_clock::now().time_since_epoch()).count();
                    yolo_frame_bridge::Put(
                        i,
                        std::string(reinterpret_cast<const char *>(m->data.data()),
                                    m->data.size()),
                        ts);
                }));
        }
        yolo_frame_bridge::get_frame = [](int i) { return yolo_frame_bridge::Get(i); };
        std::cout << "[web] brain yolo frame bridge ready "
                     "(sub /yolo/s1..s4/frame/compressed)" << std::endl;

        // ── SLAM 生命周期(并入本进程, Point-LIO 仍是独立进程) ──
        static SlamSupervisor slam_sup;
        slam_bridge::get_debug_state = [] { return slam_sup.MergedStateJson(); };
        slam_bridge::start_slam = [](bool, bool) {
            auto result = decltype(slam_sup.Start(false, false)){};
            result.status = 409;
            result.body = R"({"ok":false,"error":"JT16 lifecycle is managed by the existing JT16 control page on port 8080"})";
            return result;
        };
        slam_bridge::stop_slam = [] { return slam_sup.Stop(); };
        slam_bridge::restart_slam = [] { return slam_bridge::start_slam(false, false); };
        slam_bridge::get_slam_log = [](size_t off) { return slam_sup.LogJson(off); };
        std::cout << "[web] brain slam lifecycle ready (in-process supervisor, "
                     "Point-LIO child process)" << std::endl;

        // ── 原 8080(web/webserver.py) 的接口收进本进程 ──
        // 地图/ros·dog 生命周期/录图由 LocalApi 直接处理; 定时任务/避障/头盔
        // 复用 scripts/ 下的 Python 领域逻辑(Unix socket 辅助进程, 不占端口)。
        {
            auto &local = LocalApi::Instance();
            local.SetSlamState([] { return slam_sup.StateJson(); });
            local.SetSlamStop([](std::string *body) {
                auto r = slam_sup.Stop();
                if (body) *body = r.body;
                return r.status == 200;
            });
            local_api::handler = [](const std::string &method, const std::string &path,
                                    const std::string &query,
                                    const std::map<std::string, std::string> &hdr,
                                    const std::string &body, local_api::Response *out) {
                return LocalApi::Instance().Handle(method, path, query, hdr, body, out);
            };
            slam_bridge::get_debug_state = [] { return LocalApi::Instance().MergedStateJson(); };
            local.StartHelper();
            local.StartWatchdog();
        }
        std::cout << "[web] local api ready (maps/debug/record/schedules/avoidance/helmet)"
                  << std::endl;

        // ── 作业交底语音播报: 播放器已并入本进程(原 rl_briefing/briefing_player) ──
        // /rl_briefing/play 仍保留为对外契约(dog_node 会直接发), 本进程订阅后本地播放;
        // /rl_briefing/status 由播放器回调发布, 页面继续读缓存。
        static std::mutex brief_mu;
        static std::string brief_status = "idle";
        static double brief_ts = 0.0;
        static auto brief_now = [] {
            return std::chrono::duration<double>(
                       std::chrono::system_clock::now().time_since_epoch()).count();
        };
        // 交底播报调度的状态回报(与被并入的 briefing_director 使用同一话题)
        static auto pub_brief_status = node->create_publisher<std_msgs::msg::String>(
            "/rl_briefing/status", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
        static BriefingDirector *g_brief_dir = nullptr;

        const std::string brief_home = jxg_paths::Home();
        const char *brief_gain_env = std::getenv("JXG_BRIEFING_GAIN");
        const double brief_gain = (brief_gain_env && *brief_gain_env)
                                      ? std::atof(brief_gain_env) : 4.0;
        static BriefingAudioPlayer brief_player(
            brief_home + "/briefing_audio", "plughw:CARD=A311,DEV=0", 48000, 2, brief_gain,
            [](const std::string &s) {
                {
                    std::lock_guard<std::mutex> g(brief_mu);
                    brief_status = s;
                    brief_ts = brief_now();
                }
                std_msgs::msg::String m;
                m.data = s;
                pub_brief_status->publish(m);
            });

        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/rl_briefing/status", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
            [](const std_msgs::msg::String::SharedPtr m) {
                std::lock_guard<std::mutex> g(brief_mu);
                brief_status = m->data;
                brief_ts = brief_now();
            }));
        // 外部发布者(dog_node 任务步骤)通过话题触发播放
        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/rl_briefing/play", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
            [](const std_msgs::msg::String::SharedPtr m) {
                brief_player.HandleCommand(m->data);
            }));
        static auto brief_heartbeat = node->create_wall_timer(
            std::chrono::milliseconds(500), [] {
                if (brief_player.Playing()) return;
                std_msgs::msg::String m;
                m.data = "idle";
                pub_brief_status->publish(m);
            });

        briefing_bridge::get_state = []() -> std::string {
            std::lock_guard<std::mutex> g(brief_mu);
            std::ostringstream os;
            os << "{\"ok\":true,\"running\":true"
               << ",\"status\":\"" << JsonEscape(brief_status) << "\""
               << ",\"ts\":" << std::fixed << std::setprecision(3) << brief_ts << "}";
            return os.str();
        };
        briefing_bridge::play = [](const std::string &raw) -> std::string {
            std::string cmd = Trim(raw);
            if (cmd.size() >= 2 && cmd.front() == '"' && cmd.back() == '"')
                cmd = Trim(cmd.substr(1, cmd.size() - 2));
            if (cmd.empty()) return "{\"ok\":false,\"error\":\"缺少播报场景\"}";
            // 网页/平台的「停止播报」同时打断交底逐条播报
            if (cmd == "stop" && g_brief_dir) g_brief_dir->RequestStop();
            brief_player.HandleCommand(cmd);
            std::cout << "[web] briefing play: " << cmd << std::endl;
            return "{\"ok\":true,\"cmd\":\"" + JsonEscape(cmd) + "\",\"started\":true}";
        };
        std::cout << "[web] brain briefing player ready (in-process, A311)" << std::endl;

        // ── 离线语音转写: 原 rl_briefing/asr_node.py 已并入本进程 ──
        // 话题契约不变: /rl_asr/control 控制, text/partial/status 回报。
        static auto asr_text_pub = node->create_publisher<std_msgs::msg::String>(
            "/rl_asr/text", 10);
        static auto asr_partial_pub = node->create_publisher<std_msgs::msg::String>(
            "/rl_asr/partial", 10);
        static auto asr_status_pub = node->create_publisher<std_msgs::msg::String>(
            "/rl_asr/status", 10);
        const std::string asr_model = brief_home + "/asr_models/vosk-model-small-cn-0.22";
        static AsrEngine asr_engine(
            asr_model, "plughw:CARD=A311,DEV=0", 16000, 2, true, "A311", "Mic", 100,
            AsrEngine::Callbacks{
                [](const std::string &s) {
                    std_msgs::msg::String m;
                    m.data = s;
                    asr_text_pub->publish(m);
                },
                [](const std::string &s) {
                    std_msgs::msg::String m;
                    m.data = s;
                    asr_partial_pub->publish(m);
                },
                [](const std::string &s) {
                    std_msgs::msg::String m;
                    m.data = s;
                    asr_status_pub->publish(m);
                }});
        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/rl_asr/control", 10,
            [](const std_msgs::msg::String::SharedPtr m) {
                std::string cmd = Trim(m->data);
                std::transform(cmd.begin(), cmd.end(), cmd.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if (cmd == "start" || cmd == "listen" || cmd == "on") {
                    asr_engine.Start("web");
                } else if (cmd == "stop" || cmd == "off") {
                    asr_engine.Stop();
                } else if (cmd == "status" || cmd == "info" || cmd == "list") {
                    asr_engine.PublishStatus();
                } else if (!cmd.empty()) {
                    std::cerr << "[asr] 未知控制命令: " << m->data << std::endl;
                }
            }));
        static auto asr_heartbeat = node->create_wall_timer(
            std::chrono::milliseconds(500), [] { asr_engine.PublishStatus(); });
        asr_engine.Start("auto_start");
        std::cout << "[web] brain asr ready (in-process, vosk " << asr_model << ")"
                  << std::endl;

        // ── 语音生成（TTS 语音库）：网页增删改 + 生成 + 播到板端喇叭 ──
        // 生成走 scripts/voice_gen.py(edge-tts)，音频落在 briefing_audio 下，
        // 播放复用上面的 /rl_briefing/play（同一套增益与状态）。
        const std::string voice_home = jxg_paths::Home();
        static VoiceLibrary voice_lib(
            voice_home + "/.local/state/jxg-voice",
            voice_home + "/briefing_audio",
            voice_home + "/.local/share/jxg-voice/venv/bin/python",
            jxg_paths::Scripts() + "/voice_gen.py");
        voice_lib.SetPlayer(
            [](const std::string &base) -> std::string {
                if (!briefing_bridge::play)
                    return "{\"ok\":false,\"error\":\"播报通道未就绪\"}";
                return briefing_bridge::play(base);
            },
            []() -> std::string {
                if (!briefing_bridge::play)
                    return "{\"ok\":false,\"error\":\"播报通道未就绪\"}";
                return briefing_bridge::play("stop");
            });
        voice_lib.StartReaper();
        voice_bridge::list = [] { return voice_lib.ListJson(); };
        voice_bridge::save = [](const std::string &id, const std::string &name,
                                const std::string &text) { return voice_lib.Save(id, name, text); };
        voice_bridge::remove = [](const std::string &id) { return voice_lib.Remove(id); };
        voice_bridge::generate = [](const std::string &id) { return voice_lib.Generate(id); };
        voice_bridge::play = [](const std::string &id) { return voice_lib.Play(id); };
        voice_bridge::stop = [] {
            if (g_brief_dir) g_brief_dir->RequestStop();
            return voice_lib.Stop();
        };
        voice_bridge::speak = [](const std::string &id, const std::string &text) {
            return voice_lib.Speak(id, text);
        };
        std::cout << "[web] brain voice library ready (tts: edge-tts, dir ~/briefing_audio)" << std::endl;

        // ── 交底播报调度（原 briefing_director.py 并入本进程）──
        // /briefing/play 触发逐条播报：拉脚本 → 语音库播放 → 按 wav 时长等 → 回报进度。
        // 平台地址与设备令牌由 web_env.conf 的 JXG_PLATFORM_URL / JXG_ROBOT_TOKEN 提供。
        const char *platform_env = std::getenv("JXG_PLATFORM_URL");
        const char *token_env = std::getenv("JXG_ROBOT_TOKEN");
        static BriefingDirector brief_dir(
            platform_env ? platform_env : "",
            token_env ? token_env : "",
            voice_home + "/briefing_audio",
            &voice_lib,
            [](const std::string &text) {
                std_msgs::msg::String m;
                m.data = text;
                pub_brief_status->publish(m);
            });
        brief_dir.Start();
        g_brief_dir = &brief_dir;
        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/briefing/play", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
            [](const std_msgs::msg::String::SharedPtr m) {
                const std::string raw = Trim(m->data);
                std::string lower = raw;
                for (char &c : lower)
                    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                if (lower == "stop" || lower == "cancel" || lower == "off") {
                    if (g_brief_dir) g_brief_dir->RequestStop();
                    return;
                }
                const int id = BriefParseIdRaw(raw);
                if (id > 0) {
                    std::string script;
                    const bool inline_script = BriefExtractObject(raw, "script", &script);
                    if (g_brief_dir) {
                        if (inline_script) g_brief_dir->RequestPlayScript(id, script);
                        else g_brief_dir->RequestPlay(id);
                    }
                } else {
                    std::cerr << "[briefing] 无法解析交底 id: " << raw << std::endl;
                }
            }));
        subs.push_back(node->create_subscription<std_msgs::msg::String>(
            "/briefing/prepare", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
            [](const std_msgs::msg::String::SharedPtr m) {
                const int id = BriefParseIdRaw(m->data);
                if (id > 0 && g_brief_dir) g_brief_dir->RequestPrepare(id);
            }));

        // ── 外设状态（扬声器 / 麦克风 / 雷达 / 摄像头）: GET /api/peripherals/state ──
        // 全部在本进程已持有的数据源上聚合: ALSA /proc、点云缓冲统计、相机缓冲、进程表。
        peripheral_bridge::get_state = [cloud_buf, cam_buf]() -> std::string {
            const double wall = std::chrono::duration<double>(
                                    std::chrono::system_clock::now().time_since_epoch()).count();
            const auto cards = ReadAsoundCards();
            const AsoundCard *a311 = nullptr;
            for (const auto &c : cards) {
                if (c.id.find("A311") != std::string::npos ||
                    c.desc.find("A31") != std::string::npos ||
                    c.desc.find("Yundea") != std::string::npos) {
                    a311 = &c;
                    break;
                }
            }
            auto pcm_state = [](const std::string &st) -> std::string {
                if (st == "RUNNING") return "running";
                if (st == "PREPARED" || st == "SETUP") return "prepared";
                if (st == "PAUSED" || st == "SUSPENDED") return "paused";
                return "idle";
            };

            std::ostringstream os;
            os << std::fixed << std::setprecision(3);
            os << "{\"ok\":true,\"ts\":" << wall;

            // 扬声器: A311 USB 音频卡播放子流 + 播报节点
            const bool spk_present = a311 != nullptr;
            const std::string spk_alsa = spk_present ? AlsaPcmState(a311->index, 'p') : "";
            std::string brief_raw;
            double brief_at = 0.0;
            {
                std::lock_guard<std::mutex> g(brief_mu);
                brief_raw = brief_status;
                brief_at = brief_ts;
            }
            os << ",\"speaker\":{"
               << "\"present\":" << (spk_present ? "true" : "false")
               << ",\"device\":\""
               << JsonEscape(spk_present ? (a311->desc.empty() ? a311->id : a311->desc) : "")
               << "\""
               << ",\"card\":" << (spk_present ? a311->index : -1)
               << ",\"alsa\":\"" << spk_alsa << "\""
               << ",\"state\":\"" << pcm_state(spk_alsa) << "\""
               << ",\"playing\":" << (spk_alsa == "RUNNING" ? "true" : "false")
               << ",\"player\":" << (ProcessRunning("briefing_player") ? "true" : "false")
               << ",\"briefing\":\"" << JsonEscape(brief_raw) << "\""
               << ",\"briefing_age_s\":";
            if (brief_at > 0.0) os << (wall - brief_at);
            else os << "null";
            os << "}";

            // 麦克风: 同一张卡的录音子流 + ASR 节点
            const std::string mic_alsa = spk_present ? AlsaPcmState(a311->index, 'c') : "";
            os << ",\"microphone\":{"
               << "\"present\":" << (spk_present ? "true" : "false")
               << ",\"device\":\""
               << JsonEscape(spk_present ? (a311->desc.empty() ? a311->id : a311->desc) : "")
               << "\""
               << ",\"card\":" << (spk_present ? a311->index : -1)
               << ",\"alsa\":\"" << mic_alsa << "\""
               << ",\"state\":\"" << pcm_state(mic_alsa) << "\""
               << ",\"capturing\":" << (mic_alsa == "RUNNING" ? "true" : "false")
               << ",\"asr\":" << (ProcessRunning("asr_node") ? "true" : "false")
               << "}";

            // 雷达: 点云帧率/时效 + end1 网口载波
            const CloudBuffer::LinkStatus link =
                cloud_buf ? cloud_buf->GetLinkStatus() : CloudBuffer::LinkStatus{};
            const int carrier = NetCarrier("end1");
            os << ",\"lidar\":{"
               << "\"hz\":" << link.hz
               << ",\"frames\":" << link.frames
               << ",\"cloud_age_s\":";
            if (link.has_cloud) os << link.cloud_age;
            else os << "null";
            os << ",\"pose_age_s\":";
            if (link.pose_age >= 0.0) os << link.pose_age;
            else os << "null";
            os << ",\"link\":\"end1\""
               << ",\"carrier\":" << (carrier < 0 ? "null" : (carrier ? "true" : "false")) << "}";

            // 摄像头: 彩色 + 两路红外（直接复用相机采集的状态 JSON）
            os << ",\"cameras\":[";
            const char *labels[3] = {"彩色", "红外 1", "红外 2"};
            for (int i = 0; i < 3; ++i) {
                if (i) os << ",";
                os << "{\"cam\":" << i << ",\"label\":\"" << labels[i] << "\",\"detail\":"
                   << (cam_buf ? cam_buf->GetState(i)
                               : "{\"ok\":false,\"error\":\"相机采集未就绪\"}")
                   << "}";
            }
            os << "]}";
            return os.str();
        };
        std::cout << "[web] brain peripheral state ready (speaker/mic/lidar/camera)" << std::endl;

        std::cout << "[web] brain mission bridge ready (pub /dog/mission, sub /dog/mission_status)" << std::endl;
        std::cout << "[web] brain cloud bridge ready (sub /cloud_registered + /aft_mapped_to_init)" << std::endl;
    } else {
        mission_bridge::Ready();
        camera_bridge::Ready();
        briefing_bridge::Reset();
        voice_bridge::Reset();
        peripheral_bridge::Reset();
        slam_bridge::Ready();
    }

    WebBridge bridge;
    g_rc_bridge.store(&bridge);

    // ---- 大脑独有: H.265 硬编推流(彩色 + 两路红外, 每通道独立编码实例) ----
    // 配置: JXG_H265_ENABLE / JXG_H265_BPS / JXG_H265_GOP
    static std::shared_ptr<H265Encoder> g_h265;
    static std::shared_ptr<H265Encoder> g_h265_ir[2];
    if (brain_role) {
        bool h265_on = true;
        if (const char *e = std::getenv("JXG_H265_ENABLE"))
            h265_on = !(e[0] == '0' && e[1] == '\0');
        if (h265_on) {
            H265Encoder::Config hcfg;
            if (const char *e = std::getenv("JXG_H265_BPS")) hcfg.bps = std::atoi(e);
            if (const char *e = std::getenv("JXG_H265_GOP")) hcfg.gop = std::atoi(e);
            g_h265 = std::make_shared<H265Encoder>();
            auto enc = g_h265;
            if (enc->start(hcfg, [&bridge](const uint8_t *d, size_t n, uint32_t pts, bool idr) {
                    // 平台经 TCP 桥拉流(h265_pull)用的增量缓冲
                    h265_bridge::PushRecent("color", d, n, pts, idr);
                    h265_bridge::PushLive("color", d, n, pts, idr);   // 平台实时推送面
                    bridge.publishH265(d, n, pts, idr);
                })) {
                subs.push_back(node->create_subscription<sensor_msgs::msg::CompressedImage>(
                    "/camera/camera/color/image_rect_raw/compressed",
                    rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
                    [enc](const sensor_msgs::msg::CompressedImage::SharedPtr m) {
                        // WebRTC/WHIP 正在出流时暂停彩色 H.265 硬编: MPP 只有一套硬件,
                        // 两路编码并发会把 H.264 帧饿死(浏览器 3 秒无新帧即判失败降级)。
                        if (webrtc_stream::Wanted("color")
                            || whip_stream::Wanted("color"))
                            return;
                        // 静止时 5fps, 有变化 15fps(彩色 HEVC 只用于兜底预览)
                        static auto last = std::chrono::steady_clock::now();
                        static auto last_motion = std::chrono::steady_clock::time_point{};
                        static bool was_still = true;
                        const auto now = std::chrono::steady_clock::now();
                        const int motion = g_color_motion.load();
                        // 检出运动后保持 1.5s 高帧率, 避免帧间抖动频繁降速
                        if (motion >= 6) last_motion = now;
                        const bool still = last_motion == std::chrono::steady_clock::time_point{}
                            || now - last_motion >= std::chrono::milliseconds(1500);
                        if (still != was_still) {
                            was_still = still;
                            std::cout << "[cam] color h265 motion=" << motion
                                      << (still ? " -> 5fps" : " -> 15fps") << std::endl;
                        }
                        const int min_ms = still ? 200 : 66;   // 5fps / 15fps
                        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last).count() < min_ms)
                            return;
                        last = now;
                        enc->feedJpeg(m->data.data(), m->data.size());
                    }));
                h265_bridge::SetEnabled("color", [enc] { return enc->ready(); });
                h265_bridge::SetLatestIdr("color", [enc] { return enc->latestIdr(); });
                h265_bridge::SetForceIdr("color", [enc] { enc->forceIdr(); });
                std::cout << "[web] brain h265 encoder ready (sub color compressed, "
                             "ws /api/camera/h265/ws)" << std::endl;
            } else {
                std::cerr << "[web] h265 encoder init failed, camera stays on MJPEG"
                          << std::endl;
                g_h265.reset();
                h265_bridge::Ready("color");
            }
            // 两路红外 H.265: 复用 OnIr 已编码的 JPEG, 无订阅者时不编码
            for (int i = 0; i < 2; ++i) {
                const std::string stream = i == 0 ? "ir1" : "ir2";
                H265Encoder::Config icfg;
                icfg.width = 544;
                icfg.height = 640;
                icfg.fps = 15;
                icfg.bps = 800000;
                icfg.gop = 45;
                if (const char *e = std::getenv("JXG_IR_H265_BPS")) icfg.bps = std::atoi(e);
                auto enc = std::make_shared<H265Encoder>();
                if (enc->start(icfg, [stream](const uint8_t *d, size_t n, uint32_t pts, bool idr) {
                        h265_bridge::PushRecent(stream, d, n, pts, idr);
                        h265_bridge::PushLive(stream, d, n, pts, idr);
                    })) {
                    g_h265_ir[i] = enc;
                    h265_bridge::SetEnabled(stream, [enc] { return enc->ready(); });
                    h265_bridge::SetLatestIdr(stream, [enc] { return enc->latestIdr(); });
                    h265_bridge::SetForceIdr(stream, [enc] { enc->forceIdr(); });
                    std::cout << "[web] brain " << stream
                              << " h265 encoder ready" << std::endl;
                } else {
                    std::cerr << "[web] " << stream
                              << " h265 encoder init failed" << std::endl;
                    h265_bridge::Ready(stream);
                }
            }
            g_ir_h265_feed = [](int cam, const std::string &jpeg) {
                if (cam < 1 || cam > 2) return;
                auto enc = g_h265_ir[cam - 1];
                if (!enc) return;
                if (!h265_bridge::State(cam == 1 ? "ir1" : "ir2").live_on.load()) return;
                enc->feedJpeg(reinterpret_cast<const uint8_t *>(jpeg.data()), jpeg.size());
            };
        } else {
            h265_bridge::ReadyAll();
        }
    } else {
        h265_bridge::ReadyAll();
    }

    // ---- 大脑独有: WebRTC 低延迟通道(H.264 独立编码实例, 与 H.265 并行) ----
    // 多路会话: color / ir1 / ir2 各自一条 webrtcbin, 无观看者时不喂帧。
    // 配置: JXG_H264_ENABLE / JXG_H264_BPS / JXG_H264_FPS / JXG_H264_GOP
    //       JXG_IR_H264_ENABLE / JXG_IR_H264_BPS / JXG_IR_H264_FPS
    static std::shared_ptr<H265Encoder> g_h264;
    static std::shared_ptr<H265Encoder> g_h264_ir[2];
    if (brain_role) {
        std::string werr;
        if (webrtc_stream::Start(&werr)) {
            std::string whip_err;
            if (!whip_stream::Start(&whip_err)) {
                std::cerr << "[web] whip init failed: " << whip_err << std::endl;
            }
            bool h264_on = true;
            if (const char *e = std::getenv("JXG_H264_ENABLE"))
                h264_on = !(e[0] == '0' && e[1] == '\0');
            H265Encoder::Config wcfg;
            wcfg.avc = true;
            wcfg.width = 1088;
            wcfg.height = 1920;
            wcfg.fps = 30;
            wcfg.bps = 3000000;
            wcfg.gop = 60;
            if (const char *e = std::getenv("JXG_H264_BPS")) wcfg.bps = std::atoi(e);
            if (const char *e = std::getenv("JXG_H264_FPS")) wcfg.fps = std::atoi(e);
            if (const char *e = std::getenv("JXG_H264_GOP")) wcfg.gop = std::atoi(e);
            // 彩色 WebRTC 默认半分辨率(1088x1920 -> 544x960): 帧/IDR 减半, 减少
            // Wi-Fi 丢包导致的绿屏。JXG_H264_SCALE_HALF=0 可恢复全分辨率。
            bool color_half = true;
            if (const char *e = std::getenv("JXG_H264_SCALE_HALF"))
                color_half = std::atoi(e) != 0;
            const int color_w = color_half ? wcfg.width / 2 : wcfg.width;
            const int color_h = color_half ? wcfg.height / 2 : wcfg.height;
            if (color_half) {
                wcfg.out_width = color_w;
                wcfg.out_height = color_h;
            }
            webrtc_stream::SetVideoConfig("color", color_w, color_h, wcfg.fps);
            whip_stream::SetVideoConfig("color", color_w, color_h, wcfg.fps);
            if (h264_on) {
                g_h264 = std::make_shared<H265Encoder>();
                auto enc = g_h264;
                if (enc->start(wcfg, [](const uint8_t *d, size_t n, uint32_t, bool idr) {
                        webrtc_stream::Push("color", d, n, idr);
                        whip_stream::Push("color", d, n, idr);
                    })) {
                    subs.push_back(node->create_subscription<sensor_msgs::msg::CompressedImage>(
                        "/camera/camera/color/image_rect_raw/compressed",
                        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile(),
                        [enc](const sensor_msgs::msg::CompressedImage::SharedPtr m) {
                            // 起播先 5fps 建立参考链, 稳定 5 秒后再升到 30fps;
                            // 之后画面静止 >1.5s 自动降到 5fps, 一有变化立即回 30fps。
                            static auto warm_start = std::chrono::steady_clock::now();
                            static bool warming = false;
                            static auto last = std::chrono::steady_clock::now();
                            static auto last_motion = std::chrono::steady_clock::time_point{};
                            static bool was_still = true;
                            // 没有观看者时不解码/编码 H.264, 保证 H.265 不受影响
                            if (!webrtc_stream::Wanted("color")
                                && !whip_stream::Wanted("color")) {
                                warming = false;
                                last_motion = std::chrono::steady_clock::time_point{};
                                was_still = true;
                                return;
                            }
                            const auto now = std::chrono::steady_clock::now();
                            if (!warming) { warming = true; warm_start = now; last = now; }
                            const int motion = g_color_motion.load();
                            // 检出运动后保持 1.5s 高帧率, 避免帧间抖动频繁降速
                            if (motion >= 6) last_motion = now;
                            const bool still = last_motion == std::chrono::steady_clock::time_point{}
                                || now - last_motion >= std::chrono::milliseconds(1500);
                            if (still != was_still) {
                                was_still = still;
                                std::cout << "[cam] color webrtc motion=" << motion
                                          << (still ? " -> 5fps" : " -> 30fps") << std::endl;
                            }
                            const bool warm = now - warm_start < std::chrono::seconds(5);
                            const int min_ms = (warm || still) ? 200 : 33;   // 5fps / 30fps
                            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last).count() < min_ms)
                                return;
                            last = now;
                            enc->feedJpeg(m->data.data(), m->data.size());
                        }));
                    webrtc_stream::SetKeyframeHook("color", [enc] { enc->forceIdr(); });
                    whip_stream::SetKeyframeHook("color", [enc] { enc->forceIdr(); });
                    std::cout << "[web] brain webrtc h264 encoder ready" << std::endl;
                } else {
                    std::cerr << "[web] webrtc h264 encoder init failed" << std::endl;
                    g_h264.reset();
                }
            }
            // 两路红外: 复用 OnIr 已编码的 JPEG, 仅在有人看该路时喂编码器
            bool ir_on = true;
            if (const char *e = std::getenv("JXG_IR_H264_ENABLE"))
                ir_on = !(e[0] == '0' && e[1] == '\0');
            for (int i = 0; ir_on && i < 2; ++i) {
                const std::string stream = i == 0 ? "ir1" : "ir2";
                H265Encoder::Config icfg;
                icfg.avc = true;
                icfg.width = 544;
                icfg.height = 640;
                icfg.fps = 15;
                icfg.bps = 1000000;
                icfg.gop = 45;
                if (const char *e = std::getenv("JXG_IR_H264_BPS")) icfg.bps = std::atoi(e);
                if (const char *e = std::getenv("JXG_IR_H264_FPS")) icfg.fps = std::atoi(e);
                webrtc_stream::SetVideoConfig(stream, icfg.width, icfg.height, icfg.fps);
                whip_stream::SetVideoConfig(stream, icfg.width, icfg.height, icfg.fps);
                auto enc = std::make_shared<H265Encoder>();
                if (enc->start(icfg, [stream](const uint8_t *d, size_t n, uint32_t, bool idr) {
                        webrtc_stream::Push(stream, d, n, idr);
                        whip_stream::Push(stream, d, n, idr);
                    })) {
                    g_h264_ir[i] = enc;
                    webrtc_stream::SetKeyframeHook(stream, [enc] { enc->forceIdr(); });
                    whip_stream::SetKeyframeHook(stream, [enc] { enc->forceIdr(); });
                    std::cout << "[web] brain " << stream
                              << " webrtc h264 encoder ready" << std::endl;
                } else {
                    std::cerr << "[web] " << stream
                              << " webrtc h264 encoder init failed" << std::endl;
                }
            }
            g_ir_webrtc_feed = [](int cam, const std::string &jpeg) {
                if (cam < 1 || cam > 2) return;
                auto enc = g_h264_ir[cam - 1];
                if (!enc) return;
                const std::string stream = cam == 1 ? "ir1" : "ir2";
                if (!webrtc_stream::Wanted(stream) && !whip_stream::Wanted(stream)) return;
                enc->feedJpeg(reinterpret_cast<const uint8_t *>(jpeg.data()), jpeg.size());
            };
        } else {
            std::cerr << "[web] webrtc init failed: " << werr << std::endl;
        }
    }

    // ---- 下行: ROS -> 浏览器 ----
    // 高频状态话题用「序列化订阅」: DDS 只交出 CDR 原始字节(不按类型反序列化),
    // 回调里先按周期丢弃, 真正需要的 20Hz 才反序列化。这样省掉高频帧的
    // 类型支持反序列化 + 容器分配, 是这条链路上最有效的一刀。
    using SerializedMsg = rclcpp::SerializedMessage;
    static rclcpp::Serialization<std_msgs::msg::Float32MultiArray> ser;
    subs.push_back(node->create_generic_subscription(
        "/rl_real/motor_state", "std_msgs/msg/Float32MultiArray", qos_fast,
        [&bridge](std::shared_ptr<SerializedMsg> raw) {
            static RateGate gate;
            if (!gate.ok(20)) return;
            std_msgs::msg::Float32MultiArray msg;
            ser.deserialize_message(raw.get(), &msg);
            bridge.publishMotorState(msg.data);
            platform_bridge::UpdateMotorState(msg.data);
        }));
    subs.push_back(node->create_generic_subscription(
        "/rl_real/imu_state", "std_msgs/msg/Float32MultiArray", qos_fast,
        [&bridge](std::shared_ptr<SerializedMsg> raw) {
            static RateGate gate;
            if (!gate.ok(20)) return;
            std_msgs::msg::Float32MultiArray msg;
            ser.deserialize_message(raw.get(), &msg);
            bridge.publishImuState(msg.data);
            platform_bridge::UpdateImu(msg.data);
        }));
    subs.push_back(node->create_generic_subscription(
        "/rl_real/pose2d", "std_msgs/msg/Float32MultiArray", qos_fast,
        [&bridge](std::shared_ptr<SerializedMsg> raw) {
            static RateGate gate;
            if (!gate.ok(20)) return;
            std_msgs::msg::Float32MultiArray msg;
            ser.deserialize_message(raw.get(), &msg);
            bridge.publishPose2D(msg.data);
            platform_bridge::UpdatePose(msg.data);
        }));
    subs.push_back(node->create_generic_subscription(
        "/rl_real/foot_force", "std_msgs/msg/Float32MultiArray", qos_fast,
        [&bridge](std::shared_ptr<SerializedMsg> raw) {
            static RateGate gate;
            if (!gate.ok(10)) return;
            std_msgs::msg::Float32MultiArray msg;
            ser.deserialize_message(raw.get(), &msg);
            bridge.publishFootForce(msg.data);
            platform_bridge::UpdateFootForce(msg.data);
        }));
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/feedback", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.publishFeedback(m->data);
        }));
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/notify", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.publishNotify(m->data);
        }));
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/check_stand_result", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.publishCheckStandResult(m->data);
        }));
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/posture", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.publishPosture(m->data);
            platform_bridge::UpdatePosture(m->data);
        }));
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/check_standing_result", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.publishCheckStandingResult(m->data);
        }));
    // cmd_state / heartbeat 的 String 载荷本身就是完整 WS JSON 帧, 原样广播
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/cmd_state", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.broadcastFrame(m->data);
        }));
    subs.push_back(node->create_subscription<std_msgs::msg::String>(
        "/rl_real/heartbeat", qos,
        [&bridge](const std_msgs::msg::String::SharedPtr m) {
            bridge.broadcastFrame(m->data);
        }));

    int port = 8088;
    if (const char *p = std::getenv("JXG_WEB_PORT")) {
        int v = std::atoi(p);
        if (v > 0 && v < 65536) port = v;
    }
    std::string web_root =
#ifdef WEB_ROOT
        WEB_ROOT;
#else
        jxg_paths::Root() + "/web";
#endif
    if (const char *r = std::getenv("WEB_ROOT")) {
        if (*r) web_root = r;
    }

    // 遥控学习:码文件放在项目根(config 目录),即 WEB_ROOT 静态页目录的上一级
    if (!brain_role) {
        std::string root = web_root;
        while (root.size() > 1 && root.back() == '/') root.pop_back();
        auto slash = root.rfind('/');
        std::string proj = (slash == std::string::npos) ? std::string(".") : root.substr(0, slash);
        g_rc_codes_path = proj + kRcCodesRel;
        std::lock_guard<std::mutex> lk(g_rc_mutex);
        RcLoadFileLocked();
        std::fprintf(stderr, "[rc] codes=%s entries=%zu\n", g_rc_codes_path.c_str(), g_rc_entries.size());
    }

    // ---- 设备标识(SN)/ 平台地址: 配置文件(config/device.json)优先于环境变量,
    //      首次启动按硬件指纹生成唯一 SN;Web「关于」页可编辑并热重连 ----
    {
        std::string root = web_root;
        while (root.size() > 1 && root.back() == '/') root.pop_back();
        auto slash = root.rfind('/');
        std::string proj = (slash == std::string::npos) ? std::string(".") : root.substr(0, slash);
        g_dev_path = proj + kDeviceCfgRel;
    }
    {  // 大脑也运行平台桥:独立 SN 接入平台(与小脑双卡片共存)
        platform_bridge::Config cfg;
        cfg.version = APP_VERSION;
        bool env_sn = false;
        if (const char *h = std::getenv("JXG_BRIDGE_HOST"); h && *h) cfg.host = h;
        if (const char *p = std::getenv("JXG_BRIDGE_PORT"))
        {
            int v = std::atoi(p);
            if (v > 0 && v < 65536) cfg.port = v;
        }
        if (const char *s = std::getenv("JXG_BRIDGE_SN"); s && *s) { cfg.sn = s; env_sn = true; }
        if (const char *n = std::getenv("JXG_BRIDGE_NAME"); n && *n) cfg.name = n;
        if (const char *m = std::getenv("JXG_BRIDGE_MODEL"); m && *m) cfg.model = m;
        if (const char *lh = std::getenv("JXG_LIDAR_HOST")) cfg.lidar_host = lh;  // 空=关闭
        if (const char *lp = std::getenv("JXG_LIDAR_PORT"))
        {
            int v = std::atoi(lp);
            if (v > 0 && v < 65536) cfg.lidar_port = v;
        }
        const char *en = std::getenv("JXG_BRIDGE_ENABLE");
        g_bridge_enabled = !(en && std::string(en) == "0");

        // 双板互备:对端中继地址与本板中继监听端口
        if (const char *pr = std::getenv("JXG_BRIDGE_PEER"); pr && *pr) cfg.peer = pr;
        if (const char *rp = std::getenv("JXG_BRIDGE_RELAY_PORT"))
        {
            int v = std::atoi(rp);
            if (v > 0 && v < 65536) cfg.relay_port = v;
        }
        if (const char *re = std::getenv("JXG_BRIDGE_RELAY"))
            cfg.relay_enabled = !(std::string(re) == "0");

        ResolveDeviceCfg(cfg, env_sn);

        // 取消“参数保底回退”:配置不完整就明确报错并停用桥接
        if (cfg.host.empty() || cfg.port <= 0)
        {
            g_bridge_enabled = false;
            std::printf("[platform] 平台参数无效(host=%s port=%d)，桥接未启动；"
                        "请填写正确的平台地址与端口\n",
                        cfg.host.c_str(), cfg.port);
        }

        g_bridge_vel = [&pub_cmd_vel](double vx, double wz) {
            geometry_msgs::msg::Twist t;
            t.linear.x = vx;
            t.angular.z = wz;
            pub_cmd_vel->publish(t);
        };
        g_bridge_cmd = [&pub_ros_command](const std::string &name) {
            std_msgs::msg::String m;
            m.data = name;
            pub_ros_command->publish(m);
        };
        {
            std::lock_guard<std::mutex> lk(g_dev_mu);
            g_bridge_cfg = cfg;
            g_dev_cfg = DeviceCfg{cfg.sn, cfg.host, cfg.port};
        }
        if (g_bridge_enabled)
            std::printf("[platform] 平台桥目标 %s:%d sn=%s peer=%s relay=%d\n",
                        cfg.host.c_str(), cfg.port, cfg.sn.c_str(),
                        cfg.peer.c_str(), cfg.relay_port);
    }

    // 大脑与小脑同 SN 双链路接入平台;设备配置接口大小脑均启用,
    // 但 SN 生成(gen)在大脑侧被拒绝(见 DevCfgGen),防止破坏同 SN 双链路。
    bridge.setDeviceConfigApi(DevCfgJson, DevCfgSave, DevCfgGen);

    // 平台管理页: 平台参数与中继状态/切换(设备自身 Web 控制台)
    bridge.setPlatformApi(
        []() { return platform_bridge::PlatformCfgJson(); },
        [](const std::string &host, const std::string &port) {
            const int p = std::atoi(port.c_str());
            std::string err;
            if (!platform_bridge::SetPlatformTarget(host, p, &err))
                return std::string("{\"ok\":false,\"error\":\"")
                    + JsonEscape(err.empty() ? std::string("设置失败") : err) + "\"}";
            if (!g_bridge_enabled) {
                // 参数补全后从“未启用”状态拉起桥接
                platform_bridge::Config cfg;
                {
                    std::lock_guard<std::mutex> lk(g_dev_mu);
                    g_bridge_cfg.host = host;
                    g_bridge_cfg.port = p;
                    g_dev_cfg = DeviceCfg{g_bridge_cfg.sn, host, p};
                    cfg = g_bridge_cfg;
                }
                g_bridge_enabled = true;
                std::thread([cfg] {
                    std::lock_guard<std::mutex> lk(g_bridge_apply_mu);
                    platform_bridge::Stop();
                    platform_bridge::Start(cfg, g_bridge_vel, g_bridge_cmd);
                }).detach();
            }
            return platform_bridge::PlatformCfgJson();
        },
        [](const std::string &mode) {
            std::string err;
            if (!platform_bridge::SetRelayMode(mode, &err))
                return std::string("{\"ok\":false,\"error\":\"")
                    + JsonEscape(err.empty() ? std::string("切换失败") : err) + "\"}";
            return platform_bridge::RelayStateJson();
        },
        [](int limit) { return platform_bridge::ConnectionLogsJson(limit); });

    if (!bridge.start(
            port, web_root,
            [&pub_cmd_vel](const WebBridge::CmdVel &v) {
                geometry_msgs::msg::Twist t;
                t.linear.x = v.x;
                t.linear.y = v.y;
                t.angular.z = v.yaw;
                pub_cmd_vel->publish(t);
            },
            [&pub_command, &bridge, brain_role](const std::string &text, int /*seq*/) {
                if (brain_role && IsCerebellumCommand(text)) {
                    bridge.publishFeedback("该功能为小脑专属，大脑未提供: " + text);
                    return;
                }
                // 服务管理命令在本进程执行(可安全 stop/restart rl_real),
                // 系统信息/进程管理也在本进程执行,
                // 遥控学习/克隆同样在本进程执行(独占串口),
                // 其余控制命令转发 ROS /rl_real/command。
                if (HandleServiceCommand(bridge, text)) return;
                if (HandleSysCommand(bridge, text)) return;
                if (HandleRcCommand(bridge, text)) return;
                // 电池 BMS 蓝牙直读(独立线程,不阻塞控制环)
                if (bms_ble::HandleCommand(text, [&bridge](const std::string &f) {
                        bridge.broadcastFrame(f);
                    })) return;
                std_msgs::msg::String m;
                m.data = text;
                pub_command->publish(m);
            },
            [&pub_imu](bool flag) {
                std_msgs::msg::Bool m;
                m.data = flag;
                pub_imu->publish(m);
            },
            [&pub_ack](const std::string &text) {
                std_msgs::msg::String m;
                m.data = text;
                pub_ack->publish(m);
            },
            [&pub_check]() {
                std_msgs::msg::String m;  // rl_real 不解析载荷
                pub_check->publish(m);
            }))
    {
        std::cerr << "[web_server] FATAL: failed to bind port " << port
                  << " (another web server running?)" << std::endl;
        rclcpp::shutdown();
        return 1;
    }

    std::cout << "[web_server] standalone web console on 0.0.0.0:" << port
              << " root=" << web_root << std::endl;
    std::cout << "[web_server] bridging ROS2 <-> WebSocket; rl_real_JXG may restart freely"
              << std::endl;

    // 遥控学习串口线程(独占设备,与 200Hz 控制环无关;设备缺失时降级不崩溃)
    if (!brain_role) {
        g_rc_run.store(true);
        g_rc_thread = std::thread([&bridge] { RcSerialThread(&bridge); });

        // 电池 BMS 蓝牙线程(独占 BlueZ D-Bus;默认关闭,由前端「电池」页签 on/off)
        bms_ble::Start([&bridge](const std::string &f) { bridge.broadcastFrame(f); });
    }

    // ---- 管控平台 TCP 桥(合并自 ros_bridge_client.py,不再需要单独的 Python 进程) ----
    {  // 大脑同样启动平台桥(独立 SN)
        platform_bridge::Config cfg;
        {
            std::lock_guard<std::mutex> lk(g_dev_mu);
            cfg = g_bridge_cfg;
        }
        platform_bridge::SetDeviceCfgPath(g_dev_path);
        platform_bridge::PrimeConfig(cfg);
        if (g_bridge_enabled)
        {
            platform_bridge::Start(cfg, g_bridge_vel, g_bridge_cmd);
            std::cout << "[platform] TCP 桥目标 " << cfg.host << ":" << cfg.port
                      << " sn=" << cfg.sn << std::endl;
        }
        else
        {
            std::cout << "[platform] 桥接未启用（JXG_BRIDGE_ENABLE=0 或平台参数无效）"
                      << std::endl;
        }
    }

    // ROS 回调在独立 executor 线程; WebBridge 内部自带网络/分发线程。
    // 跨线程调用 publisher/subscription 与 bridge 广播均为线程安全。
    std::thread spin_thread([&node] {
        rclcpp::executors::SingleThreadedExecutor exec;
        exec.add_node(node);
        // 必须用阻塞式 spin(): spin_some(50ms) 在没有就绪消息时会立即返回, 外层
        // while 反复调用就退化成 140us/次 × 7kHz 的忙循环(实测吃满一个核)。
        // spin() 由 DDS waitset 阻塞唤醒, 空闲时 CPU≈0; 退出由 rclcpp::shutdown() 唤醒。
        exec.spin();
    });

    // DDS 看门狗(自愈):实测网络接口 flap(netplan apply/插拔网线)或对端重启后,
    // FastDDS(UDP-only)可能不重新建立发现关系——表现为本进程 HTTP/WS 仍正常,
    // 但本节点已从 DDS 发现图消失、订阅收不到任何数据且不自愈。
    // 判据:rl_real_JXG 进程确实在运行,但本节点 DDS 图里连续 kMissLimit 秒看不到
    // "/rl_real_node" → 判定 DDS 桥僵死 → 直接退出(非0码),由 systemd Restart=always
    // 拉起干净进程;浏览器 WS 侧自动重连。rl_real 停止/重启窗口(进程不存在)不检测,
    // 避免误杀。启动后先给 30s 宽限,等待自身首轮发现完成。
    std::thread wd_thread;
    if (!brain_role) wd_thread = std::thread([&node] {
        constexpr int kGraceSec = 30;
        constexpr int kMissLimit = 20;
        std::this_thread::sleep_for(std::chrono::seconds(kGraceSec));
        int miss = 0;
        while (!g_shutdown.load()) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            if (!IsRlRealProcessAlive()) { miss = 0; continue; }  // 主程序停止/重启中
            bool seen = false;
            try {
                for (const auto &n : node->get_node_names()) {
                    if (n.find("rl_real_node") != std::string::npos) { seen = true; break; }
                }
            } catch (...) {
                seen = false;
            }
            if (seen) {
                miss = 0;
            } else if (++miss >= kMissLimit) {
                std::cerr << "[web_server] FATAL watchdog: rl_real_JXG 在运行但本进程 DDS 连续 "
                          << kMissLimit << "s 发现不到它(网络变化/对端重启后未自愈),退出码 42 "
                             "以触发 systemd 自动重启" << std::endl;
                std::fflush(nullptr);
                std::_Exit(42);
            }
        }
    });

    // BMS 状态 1Hz 发布给 rl_real_JXG(主循环 200ms tick,用计数器分频到 1s)
    int bms_tick = 0;
    while (!g_shutdown.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (!brain_role && ++bms_tick >= 5) {  // 5 × 200ms = 1s
            bms_tick = 0;
            bms_ble::Snapshot s = bms_ble::GetSnapshot();
            std_msgs::msg::Float32MultiArray bms_msg;
            bms_msg.data = {
                static_cast<float>(s.soc),
                static_cast<float>(s.voltage),
                static_cast<float>(s.current),
                static_cast<float>(s.alarm),
                s.online ? 1.0f : 0.0f
            };
            pub_bms->publish(bms_msg);
        }
    }

    std::cout << "[web_server] shutting down ..." << std::endl;
    if (g_h265) { g_h265->stop(); g_h265.reset(); }   // 先停编码器(其回调仍可能调 bridge)
    platform_bridge::Stop();                              // 先停平台 TCP 桥(其仍会调用 publisher)
    bms_ble::Stop();                                      // 先停 BMS 蓝牙线程(其仍会调用 bridge)
    g_rc_run.store(false);                                // 再停串口线程(其仍会调用 bridge)
    if (g_rc_thread.joinable()) g_rc_thread.join();
    bridge.stop();
    rclcpp::shutdown();
    if (spin_thread.joinable()) spin_thread.join();
    if (wd_thread.joinable()) wd_thread.join();
    return 0;
}
