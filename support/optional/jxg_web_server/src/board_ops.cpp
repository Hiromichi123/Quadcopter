// ============================================================================
// board_ops —— 板端运维能力实现
//
// 命令执行:fork/execv + pipe 合并 stdout/stderr + poll 读 + waitpid,
//           超时用 SIGKILL 终止;所有阻塞调用均处理 EINTR。
// 日志跟随:journalctl -f 子进程逐行读取,LogStreamStop() 发 SIGTERM 终止。
// ============================================================================
#include "board_ops.hpp"
#include "paths.hpp"

// 策略模型根目录(与 web_bridge target 的 POLICY_DIR 保持一致)
const std::string &PolicyDir()
{
    static const std::string dir =
#ifdef POLICY_DIR
        POLICY_DIR;
#else
        jxg_paths::Root() + "/policy";
#endif
    return dir;
}

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits.h>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <grp.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <poll.h>
#include <pty.h>
#include <pwd.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/sysmacros.h>
#include <sys/types.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

namespace board_ops
{
namespace
{
// ---------------------------------------------------------------- JSON 工具
std::string JsonEsc(const std::string &s)
{
    std::string out;
    out.reserve(s.size() + 8);
    for (const char ch : s)
    {
        const unsigned char c = static_cast<unsigned char>(ch);
        switch (c)
        {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if (c < 0x20)
                {
                    char b[8];
                    std::snprintf(b, sizeof b, "\\u%04x", c);
                    out += b;
                }
                else
                {
                    out += ch;
                }
        }
    }
    return out;
}

// 数字格式化:非有限值回落 0,避免产出非法 JSON
std::string Num(double v)
{
    if (!std::isfinite(v)) v = 0.0;
    char b[32];
    std::snprintf(b, sizeof b, "%.6g", v);
    return b;
}

// ---------------------------------------------------------------- 文件/字符串工具
bool ReadFile(const std::string &path, std::string &out)
{
    out.clear();
    const int fd = ::open(path.c_str(), O_RDONLY);
    if (fd < 0) return false;
    char    tmp[4096];
    ssize_t n = 0;
    while ((n = ::read(fd, tmp, sizeof tmp)) > 0) out.append(tmp, static_cast<size_t>(n));
    ::close(fd);
    return !out.empty();
}

std::vector<std::string> SplitLines(const std::string &s)
{
    std::vector<std::string> out;
    size_t start = 0;
    while (start < s.size())
    {
        const size_t pos = s.find('\n', start);
        std::string  ln  = s.substr(start, pos == std::string::npos ? std::string::npos : pos - start);
        if (!ln.empty() && ln.back() == '\r') ln.pop_back();
        out.push_back(ln);
        if (pos == std::string::npos) break;
        start = pos + 1;
    }
    return out;
}

bool HasNoise(const std::string &line)
{
    return line.find("libselinux") != std::string::npos;
}

// ---------------------------------------------------------------- fork/exec
// 执行外部命令,合并 stdout/stderr;返回退出码(超时/失败返回 -1)
int RunCmd(const std::vector<std::string> &args, std::string &out, int timeout_ms)
{
    out.clear();
    if (args.empty()) return -1;

    int pfd[2];
    if (::pipe(pfd) != 0) return -1;

    std::vector<char *> argv;
    argv.reserve(args.size() + 1);
    for (const auto &a : args) argv.push_back(const_cast<char *>(a.c_str()));
    argv.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid < 0)
    {
        ::close(pfd[0]);
        ::close(pfd[1]);
        return -1;
    }
    if (pid == 0)
    {
        ::close(pfd[0]);
        ::dup2(pfd[1], STDOUT_FILENO);
        ::dup2(pfd[1], STDERR_FILENO);
        if (pfd[1] != STDOUT_FILENO && pfd[1] != STDERR_FILENO) ::close(pfd[1]);
        ::execv(argv[0], argv.data());
        ::_exit(127);
    }

    ::close(pfd[1]);

    bool        timed_out = false;
    const auto  deadline  = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true)
    {
        pollfd p{pfd[0], POLLIN, 0};
        const int prc = ::poll(&p, 1, 100);
        if (prc < 0)
        {
            if (errno == EINTR) continue;
            break;
        }
        if (prc > 0 && (p.revents & (POLLIN | POLLHUP)))
        {
            char    tmp[4096];
            const ssize_t n = ::read(pfd[0], tmp, sizeof tmp);
            if (n > 0)
            {
                if (out.size() < 65536) out.append(tmp, static_cast<size_t>(n));
                continue;
            }
            if (n == 0) break;                 // 子进程关闭管道
            if (errno == EINTR) continue;
            break;
        }
        if (std::chrono::steady_clock::now() >= deadline)
        {
            timed_out = true;
            ::kill(pid, SIGKILL);
            break;
        }
    }
    ::close(pfd[0]);

    int  status  = 0;
    bool reaped  = false;
    while (true)
    {
        const pid_t r = ::waitpid(pid, &status, 0);
        if (r == pid) { reaped = true; break; }
        if (r < 0 && errno == EINTR) continue;
        break;
    }
    if (timed_out || !reaped || !WIFEXITED(status)) return -1;
    return WEXITSTATUS(status);
}

// ---------------------------------------------------------------- 系统信息
std::string DiskJson(const std::string &path)
{
    struct statvfs st {};
    if (::statvfs(path.c_str(), &st) != 0) return std::string();
    const unsigned long long bsize = st.f_frsize > 0 ? st.f_frsize : st.f_bsize;
    const unsigned long long total = bsize * static_cast<unsigned long long>(st.f_blocks);
    const unsigned long long freeb = bsize * static_cast<unsigned long long>(st.f_bavail);
    const unsigned long long used  = total > freeb ? total - freeb : 0;
    const double percent = total > 0 ? 100.0 * static_cast<double>(used) / static_cast<double>(total) : 0.0;
    std::string j = "{\"path\":\"" + JsonEsc(path) + "\"";
    j += ",\"total\":" + std::to_string(total);
    j += ",\"used\":" + std::to_string(used);
    j += ",\"free\":" + std::to_string(freeb);
    j += ",\"percent\":" + Num(percent);
    j += "}";
    return j;
}

// 读取 /sys/class/thermal/thermal_zone*/temp 的最大值(毫摄氏度转摄氏度)
bool CpuTemp(double &out)
{
    DIR *d = ::opendir("/sys/class/thermal");
    if (d == nullptr) return false;
    long long best = 0;
    bool      found = false;
    while (const dirent *e = ::readdir(d))
    {
        if (std::strncmp(e->d_name, "thermal_zone", 12) != 0) continue;
        const std::string path = std::string("/sys/class/thermal/") + e->d_name + "/temp";
        std::string       s;
        if (!ReadFile(path, s)) continue;
        char     *end = nullptr;
        const long long v = std::strtoll(s.c_str(), &end, 10);
        if (end == s.c_str()) continue;
        if (!found || v > best) best = v;
        found = true;
    }
    ::closedir(d);
    if (!found) return false;
    out = static_cast<double>(best) / 1000.0;
    return true;
}

// ---------------------------------------------------------------- systemd 单元
struct UnitInfo
{
    std::string active;
    std::string sub;
    std::string desc;
    int         pid = 0;
    bool        has_started = false;
    long long   started_epoch = 0;
};

// 解析 "Wed 2026-10-29 10:00:00 CST" 形式的时间戳为 epoch(本地时区)
bool ParseTimestamp(const std::string &s, long long &epoch)
{
    if (s.empty() || s == "n/a") return false;
    std::tm tm{};
    const char *rest = ::strptime(s.c_str(), "%a %Y-%m-%d %H:%M:%S", &tm);
    if (rest == nullptr) return false;
    tm.tm_isdst = -1;
    const time_t t = ::mktime(&tm);
    if (t <= 0) return false;
    epoch = static_cast<long long>(t);
    return true;
}

UnitInfo QueryUnit(const std::string &unit)
{
    UnitInfo info;
    const std::vector<std::string> args = {
        "/usr/bin/systemctl", "show", unit,
        "-p", "ActiveState", "-p", "SubState", "-p", "MainPID",
        "-p", "Description", "-p", "ActiveEnterTimestamp"};
    std::string out;
    RunCmd(args, out, 5000);  // 单元不存在时退出码非 0,仍尝试解析已有字段

    for (const auto &ln : SplitLines(out))
    {
        const size_t eq = ln.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = ln.substr(0, eq);
        const std::string val = ln.substr(eq + 1);
        if (key == "ActiveState") info.active = val;
        else if (key == "SubState") info.sub = val;
        else if (key == "MainPID") info.pid = std::atoi(val.c_str());
        else if (key == "Description") info.desc = val;
        else if (key == "ActiveEnterTimestamp") info.has_started = ParseTimestamp(val, info.started_epoch);
    }
    return info;
}

std::string UnitJson(const std::string &unit)
{
    const UnitInfo info = QueryUnit(unit);
    std::string j = "{\"unit\":\"" + JsonEsc(unit) + "\"";
    j += ",\"active\":\"" + JsonEsc(info.active) + "\"";
    j += ",\"sub\":\"" + JsonEsc(info.sub) + "\"";
    j += ",\"pid\":" + std::to_string(info.pid);
    j += ",\"desc\":\"" + JsonEsc(info.desc) + "\"";

    long long uptime = -1;
    std::string started_at;
    if (info.has_started)
    {
        const long long now = static_cast<long long>(::time(nullptr));
        uptime = now > info.started_epoch ? now - info.started_epoch : 0;
        std::tm tm{};
        const time_t t = static_cast<time_t>(info.started_epoch);
        ::localtime_r(&t, &tm);
        char b[32];
        std::strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &tm);
        started_at = b;
    }
    j += ",\"uptime_seconds\":";
    j += uptime >= 0 ? std::to_string(uptime) : "null";
    j += ",\"started_at\":";
    j += info.has_started ? "\"" + JsonEsc(started_at) + "\"" : "null";
    j += "}";
    return j;
}

// 目标板服务单元集合:大脑(137)无 rl-real-jxg,运维对象改为感知/Web 栈。
// 两板同一份源码,用「仅大脑安装的 jxg-unified-web」作为角色判据。
const std::vector<std::string> &Units()
{
    static const std::vector<std::string> brain = {
        "jxg-unified-web", "jxg-web", "jxg-camera",
        "jxg-lidar", "jxg-ros-autostart", "jxg-slam-autostart"};
    static const std::vector<std::string> body = {"rl-real-jxg", "jxg-web"};
    static const bool is_brain =
        ::access("/etc/systemd/system/jxg-unified-web.service", F_OK) == 0;
    return is_brain ? brain : body;
}

// ---------------------------------------------------------------- 日志跟随状态
std::mutex        g_stream_mu;
pid_t             g_stream_pid = -1;
std::atomic<bool> g_stream_stop{false};

// 启动 journalctl 子进程,返回 pid(-1 失败),读取端经 pipe_fd 返回
pid_t SpawnJournal(const std::string &unit, int lines, bool follow, int &pipe_fd)
{
    int pfd[2];
    if (::pipe(pfd) != 0) return -1;

    std::vector<std::string> args = {"/usr/bin/journalctl", "-u", unit};
    if (follow) args.push_back("-f");
    args.push_back("-n");
    args.push_back(std::to_string(lines));
    args.push_back("--no-pager");
    args.push_back("-o");
    args.push_back("cat");

    std::vector<char *> argv;
    argv.reserve(args.size() + 1);
    for (const auto &a : args) argv.push_back(const_cast<char *>(a.c_str()));
    argv.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid < 0)
    {
        ::close(pfd[0]);
        ::close(pfd[1]);
        return -1;
    }
    if (pid == 0)
    {
        ::close(pfd[0]);
        ::dup2(pfd[1], STDOUT_FILENO);
        ::dup2(pfd[1], STDERR_FILENO);
        if (pfd[1] != STDOUT_FILENO && pfd[1] != STDERR_FILENO) ::close(pfd[1]);
        ::execv(argv[0], argv.data());
        ::_exit(127);
    }
    ::close(pfd[1]);
    pipe_fd = pfd[0];
    return pid;
}

// ---------------------------------------------------------------- base64
const char kB64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

// ---------------------------------------------------------------- FS 白名单
const std::string kFsRootStorage = jxg_paths::Home();
const char *kFsRoot = kFsRootStorage.c_str();

bool UnderRoot(const std::string &p)
{
    const size_t n = std::strlen(kFsRoot);
    if (p == kFsRoot) return true;
    return p.size() > n && p.compare(0, n, kFsRoot) == 0 && p[n] == '/';
}

// 拒绝任何 ".." 路径段(realpath 之外再兜一层,避免解析歧义)
bool HasDotDot(const std::string &p)
{
    size_t start = 0;
    while (start <= p.size())
    {
        const size_t pos = p.find('/', start);
        const std::string seg = p.substr(start, pos == std::string::npos ? std::string::npos : pos - start);
        if (seg == "..") return true;
        if (pos == std::string::npos) break;
        start = pos + 1;
    }
    return false;
}

// 绝对化并校验白名单:存在则 realpath(自动解析符号链接目标),不存在则校验父目录。
// 成功返回 true 并写 out;失败写 err。
bool ResolvePath(const std::string &in, bool allow_missing, std::string &out, std::string &err)
{
    out.clear();
    if (in.empty())
    {
        err = "缺少 path";
        return false;
    }
    if (in[0] != '/')
    {
        err = "路径必须为绝对路径";
        return false;
    }
    if (HasDotDot(in))
    {
        err = "路径非法(含 ..)";
        return false;
    }

    struct stat st {};
    if (::lstat(in.c_str(), &st) == 0)
    {
        char real[PATH_MAX];
        if (::realpath(in.c_str(), real) == nullptr)
        {
            err = "路径解析失败";
            return false;
        }
        out = real;
        if (!UnderRoot(out))
        {
            err = "路径越界(仅允许 " + kFsRootStorage + " 下)";
            return false;
        }
        return true;
    }
    if (!allow_missing)
    {
        err = "路径不存在";
        return false;
    }

    // 目标不存在:解析父目录,拼接末段(末段只允许普通名字)
    const size_t slash = in.find_last_of('/');
    const std::string parent = slash == 0 ? std::string("/") : in.substr(0, slash);
    const std::string name   = in.substr(slash + 1);
    if (name.empty() || name == "." || name == ".." || name.find('/') != std::string::npos)
    {
        err = "路径非法";
        return false;
    }
    struct stat ps {};
    if (::lstat(parent.c_str(), &ps) != 0)
    {
        err = "父目录不存在";
        return false;
    }
    char real[PATH_MAX];
    if (::realpath(parent.c_str(), real) == nullptr)
    {
        err = "父目录解析失败";
        return false;
    }
    const std::string rp = real;
    if (!UnderRoot(rp))
    {
        err = "路径越界(仅允许 " + kFsRootStorage + " 下)";
        return false;
    }
    out = rp + "/" + name;
    return true;
}

std::string FsOk(const std::string &data)
{
    return "{\"ok\":true,\"data\":" + data + "}";
}

std::string FsErr(const std::string &error)
{
    return "{\"ok\":false,\"error\":\"" + JsonEsc(error) + "\"}";
}

std::string TypeOf(mode_t m)
{
    if (S_ISDIR(m)) return "dir";
    if (S_ISLNK(m)) return "link";
    return "file";
}

// ---------------------------------------------------------------- PTY 会话
struct PtySession
{
    std::string       id;
    int               master = -1;
    pid_t             pid    = -1;
    std::mutex        mu;                  // 保护 master fd 的读写
    std::atomic<bool> stop{false};
    std::atomic<bool> exited{false};
    int               code = -1;
    std::thread       reader;              // 仅由 PtyClose 回收
};

std::mutex g_pty_mu;
std::unordered_map<std::string, std::shared_ptr<PtySession>> g_pty_sessions;

std::mutex g_pty_exit_mu;
std::function<void(const std::string &, int)> g_pty_exit;

void PtyChildLog(const char *msg)
{
    const int fd = ::open("/tmp/board_ops_pty.log", O_WRONLY | O_APPEND | O_CREAT, 0644);
    if (fd < 0) return;
    ::write(fd, msg, std::strlen(msg));
    ::write(fd, "\n", 1);
    ::close(fd);
}

void PtyReadLoop(std::shared_ptr<PtySession> s, std::function<void(const std::string &)> on_data)
{
    while (!s->stop.load())
    {
        pollfd p{s->master, POLLIN, 0};
        const int prc = ::poll(&p, 1, 100);
        if (prc < 0)
        {
            if (errno == EINTR) continue;
            break;
        }
        if (prc == 0) continue;
        if (!(p.revents & (POLLIN | POLLHUP | POLLERR))) continue;

        char     tmp[4096];
        const ssize_t n = ::read(s->master, tmp, sizeof tmp);
        if (n > 0)
        {
            if (on_data) on_data(Base64Encode(std::string(tmp, static_cast<size_t>(n))));
            continue;
        }
        if (n == 0) break;             // 子进程关闭终端
        if (errno == EINTR) continue;
        break;                         // EIO 等:子进程已退出
    }

    // 收尾:回收子进程、关 master,再回调退出码
    int status = 0;
    int code   = -1;
    while (true)
    {
        const pid_t r = ::waitpid(s->pid, &status, 0);
        if (r == s->pid)
        {
            if (WIFEXITED(status)) code = WEXITSTATUS(status);
            else if (WIFSIGNALED(status)) code = 128 + WTERMSIG(status);
            break;
        }
        if (r < 0 && errno == EINTR) continue;
        break;
    }
    {
        std::lock_guard<std::mutex> lk(s->mu);
        if (s->master >= 0)
        {
            ::close(s->master);
            s->master = -1;
        }
    }
    s->code = code;
    s->exited.store(true);

    std::function<void(const std::string &, int)> cb;
    {
        std::lock_guard<std::mutex> lk(g_pty_exit_mu);
        cb = g_pty_exit;
    }
    if (cb) cb(s->id, code);
}

// ---------------------------------------------------------------- SLAM 地图(~/lidar_maps)
const std::string kMapRootStorage = jxg_paths::Data() + "/lidar_maps";
const char *kMapRoot = kMapRootStorage.c_str();

// 文件名白名单:[A-Za-z0-9_.-]+\.pcd,拒绝含 ".." 的名字
bool ValidMapName(const std::string &name)
{
    if (name.size() <= 4 || name.compare(name.size() - 4, 4, ".pcd") != 0) return false;
    if (name.find("..") != std::string::npos) return false;
    for (size_t i = 0; i + 4 < name.size(); ++i)
    {
        const char c = name[i];
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')
              || c == '_' || c == '.' || c == '-'))
            return false;
    }
    return true;
}

// 拼路径 + realpath:必须是 kMapRoot 下的普通文件(符号链接指向别处会被拒绝)
bool ResolveMapPath(const std::string &name, std::string &out, std::string &err)
{
    out.clear();
    if (!ValidMapName(name))
    {
        err = "非法地图名";
        return false;
    }
    const std::string path = std::string(kMapRoot) + "/" + name;
    struct stat st {};
    if (::lstat(path.c_str(), &st) != 0)
    {
        err = "地图不存在";
        return false;
    }
    if (!S_ISREG(st.st_mode))
    {
        err = "不是普通文件";
        return false;
    }
    char real[PATH_MAX];
    if (::realpath(path.c_str(), real) == nullptr)
    {
        err = "路径解析失败";
        return false;
    }
    const std::string rp   = real;
    const std::string root = kMapRoot;
    if (rp.size() <= root.size() || rp.compare(0, root.size(), root) != 0 || rp[root.size()] != '/')
    {
        err = "路径越界(仅允许 lidar_maps 下)";
        return false;
    }
    out = rp;
    return true;
}

// ---------------------------------------------------------------- PCD 解析
struct PcdField
{
    int  offset = 0;
    int  size   = 4;
    char type   = 'F';
    int  count  = 1;
};

struct PcdHeader
{
    std::vector<std::string>            names;
    std::vector<PcdField>               fields;
    std::unordered_map<std::string, int> index;
    int       point_step  = 0;
    long long total       = 0;
    long long data_offset = 0;   // 数据区起始的文件偏移
    bool      binary      = false;
    bool      ascii       = false;
};

std::vector<std::string> SplitSpaces(const std::string &s)
{
    std::vector<std::string> out;
    size_t i = 0;
    while (i < s.size())
    {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
        const size_t st = i;
        while (i < s.size() && s[i] != ' ' && s[i] != '\t') ++i;
        if (i > st) out.push_back(s.substr(st, i - st));
    }
    return out;
}

// 按 4KB 步长读到 DATA 行(最多累计 64KB,防御异常头);字段顺序与数量均按头解析
bool ParsePcdHeader(int fd, PcdHeader &h, std::string &err)
{
    std::string              buf;
    size_t                   parsed = 0;
    bool                     found  = false;
    std::vector<std::string> names, sizes, types, counts;
    int                      width = -1, height = -1;
    long long                points = -1;

    char tmp[4096];
    while (!found)
    {
        const ssize_t n = ::read(fd, tmp, sizeof tmp);
        if (n < 0)
        {
            if (errno == EINTR) continue;
            err = "读取 PCD 头失败";
            return false;
        }
        if (n == 0) break;
        buf.append(tmp, static_cast<size_t>(n));

        size_t pos = parsed;
        while (pos < buf.size())
        {
            const size_t nl = buf.find('\n', pos);
            if (nl == std::string::npos) break;      // 等待更多数据
            std::string line = buf.substr(pos, nl - pos);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            pos = nl + 1;

            const size_t      sp  = line.find(' ');
            const std::string key = sp == std::string::npos ? line : line.substr(0, sp);
            const std::string val = sp == std::string::npos ? std::string() : line.substr(sp + 1);
            if (key == "FIELDS")      names  = SplitSpaces(val);
            else if (key == "SIZE")   sizes  = SplitSpaces(val);
            else if (key == "TYPE")   types  = SplitSpaces(val);
            else if (key == "COUNT")  counts = SplitSpaces(val);
            else if (key == "WIDTH")  width  = std::atoi(val.c_str());
            else if (key == "HEIGHT") height = std::atoi(val.c_str());
            else if (key == "POINTS") points = static_cast<long long>(std::atoll(val.c_str()));
            else if (key == "DATA")
            {
                h.ascii  = val == "ascii";
                h.binary = val == "binary";
                h.data_offset = static_cast<long long>(pos);
                found = true;
                break;
            }
        }
        parsed = pos;
        if (!found && buf.size() > 65536)
        {
            err = "PCD 头异常(未找到 DATA)";
            return false;
        }
    }
    if (!found)
    {
        err = "PCD 头缺少 DATA 行";
        return false;
    }
    if (names.empty())
    {
        err = "PCD 头缺少 FIELDS";
        return false;
    }

    int off = 0;
    for (size_t i = 0; i < names.size(); ++i)
    {
        PcdField f;
        f.size  = i < sizes.size()  ? std::atoi(sizes[i].c_str())  : 4;
        f.type  = i < types.size() && !types[i].empty() ? types[i][0] : 'F';
        f.count = i < counts.size() ? std::atoi(counts[i].c_str()) : 1;
        if (f.size <= 0 || f.size > 8 || f.count <= 0)
        {
            err = "PCD 字段尺寸非法";
            return false;
        }
        f.offset = off;
        off += f.size * f.count;
        h.index[names[i]] = static_cast<int>(h.fields.size());
        h.fields.push_back(f);
    }
    h.names      = names;
    h.point_step = off;
    h.total      = points >= 0 ? points
                              : (width > 0 && height > 0 ? static_cast<long long>(width) * height : 0);
    return true;
}

const PcdField *FindField(const PcdHeader &h, const std::string &name)
{
    const auto it = h.index.find(name);
    if (it == h.index.end()) return nullptr;
    return &h.fields[static_cast<size_t>(it->second)];
}

// 按字段 TYPE/SIZE 取数值;不支持的类型返回 NaN
double ReadNum(const unsigned char *p, const PcdField &f)
{
    switch (f.type)
    {
        case 'F':
            if (f.size == 4) { float v;  std::memcpy(&v, p, 4); return static_cast<double>(v); }
            if (f.size == 8) { double v; std::memcpy(&v, p, 8); return v; }
            break;
        case 'U':
            if (f.size == 1) { return static_cast<double>(p[0]); }
            if (f.size == 2) { unsigned short v; std::memcpy(&v, p, 2); return static_cast<double>(v); }
            if (f.size == 4) { unsigned int v; std::memcpy(&v, p, 4); return static_cast<double>(v); }
            if (f.size == 8) { unsigned long long v; std::memcpy(&v, p, 8); return static_cast<double>(v); }
            break;
        case 'I':
            if (f.size == 1) { return static_cast<double>(static_cast<signed char>(p[0])); }
            if (f.size == 2) { short v; std::memcpy(&v, p, 2); return static_cast<double>(v); }
            if (f.size == 4) { int v; std::memcpy(&v, p, 4); return static_cast<double>(v); }
            if (f.size == 8) { long long v; std::memcpy(&v, p, 8); return static_cast<double>(v); }
            break;
        default: break;
    }
    return std::nan("");
}

// 打包色值:rgb 单字段(size 4 F/U 或 size 3/1×3 的字节型)
unsigned int ReadPacked(const unsigned char *p, const PcdField &f)
{
    if (f.size == 4)
    {
        unsigned int v = 0;
        std::memcpy(&v, p, 4);
        return v;
    }
    if (f.size == 3) return (static_cast<unsigned int>(p[0]) << 16)
                        | (static_cast<unsigned int>(p[1]) << 8)
                        | static_cast<unsigned int>(p[2]);
    if (f.size == 2)
    {
        unsigned short v = 0;
        std::memcpy(&v, p, 2);
        return v;
    }
    if (f.size == 1 && f.count >= 3)
        return (static_cast<unsigned int>(p[0]) << 16)
             | (static_cast<unsigned int>(p[1]) << 8)
             | static_cast<unsigned int>(p[2]);
    return 0;
}

// 只读头里的点数(map_list 用,不读数据区)
long long PcdPointsOfFile(const std::string &path)
{
    const int fd = ::open(path.c_str(), O_RDONLY);
    if (fd < 0) return 0;
    PcdHeader   h;
    std::string err;
    long long   total = 0;
    if (ParsePcdHeader(fd, h, err))
    {
        total = h.total;
        if (total <= 0 && h.point_step > 0)
        {
            struct stat st {};
            if (::fstat(fd, &st) == 0)
            {
                const long long dsz = static_cast<long long>(st.st_size) - h.data_offset;
                if (dsz > 0) total = dsz / h.point_step;
            }
        }
    }
    ::close(fd);
    return total;
}

// 边车 json 取数值(平铺结构,按 "key": value 匹配)
bool JsonNumByKey(const std::string &json, const std::string &key, double &out)
{
    const std::string needle = "\"" + key + "\"";
    const size_t      p      = json.find(needle);
    if (p == std::string::npos) return false;
    const size_t c = json.find(':', p + needle.size());
    if (c == std::string::npos) return false;
    const char *s   = json.c_str() + c + 1;
    char       *end = nullptr;
    const double v  = std::strtod(s, &end);
    if (end == s) return false;
    out = v;
    return true;
}

void PutF32(std::string &s, double v)
{
    const float   f = static_cast<float>(v);
    unsigned char b[4];
    std::memcpy(b, &f, 4);
    s.append(reinterpret_cast<const char *>(b), 4);
}
}  // namespace

// ------------------------------------------------------------------ 对外接口
bool ValidUnit(const std::string &unit)
{
    for (const auto &u : Units())
    {
        if (unit == u) return true;
    }
    return false;
}

bool ValidAction(const std::string &action)
{
    return action == "start" || action == "stop" || action == "restart";
}

std::string SystemJson()
{
    char     hostname[256] = {0};
    char     kernel[256]   = {0};
    utsname  un{};
    if (::uname(&un) == 0)
    {
        std::snprintf(hostname, sizeof hostname, "%s", un.nodename);
        std::snprintf(kernel, sizeof kernel, "%s", un.release);
    }

    double uptime = 0.0;
    {
        std::string s;
        if (ReadFile("/proc/uptime", s)) std::sscanf(s.c_str(), "%lf", &uptime);
    }

    double la[3] = {0.0, 0.0, 0.0};
    {
        std::string s;
        if (ReadFile("/proc/loadavg", s)) std::sscanf(s.c_str(), "%lf %lf %lf", &la[0], &la[1], &la[2]);
    }

    const long ncpu = ::sysconf(_SC_NPROCESSORS_ONLN);

    // /proc/meminfo:值单位为 kB,统一转换成字节
    unsigned long long mem_total = 0, mem_avail = 0, mem_free = 0;
    {
        std::string s;
        if (ReadFile("/proc/meminfo", s))
        {
            for (const auto &ln : SplitLines(s))
            {
                unsigned long long kb = 0;
                if (std::sscanf(ln.c_str(), "MemTotal: %llu", &kb) == 1)          mem_total = kb * 1024ULL;
                else if (std::sscanf(ln.c_str(), "MemAvailable: %llu", &kb) == 1)  mem_avail = kb * 1024ULL;
                else if (std::sscanf(ln.c_str(), "MemFree: %llu", &kb) == 1)       mem_free  = kb * 1024ULL;
            }
        }
    }
    if (mem_avail == 0) mem_avail = mem_free;  // 老内核无 MemAvailable 时降级

    double temp_c = 0.0;
    const bool has_temp = CpuTemp(temp_c);

    std::string j = "{\"hostname\":\"" + JsonEsc(hostname) + "\"";
    j += ",\"kernel\":\"" + JsonEsc(kernel) + "\"";
    j += ",\"uptime_seconds\":" + std::to_string(static_cast<long long>(uptime));
    j += ",\"loadavg\":[" + Num(la[0]) + "," + Num(la[1]) + "," + Num(la[2]) + "]";
    j += ",\"cpu_count\":" + std::to_string(ncpu);
    j += ",\"mem_total\":" + std::to_string(mem_total);
    j += ",\"mem_available\":" + std::to_string(mem_avail);

    j += ",\"disks\":[";
    bool first = true;
    for (const std::string &path : {std::string("/"), jxg_paths::Home()})
    {
        const std::string d = DiskJson(path);
        if (d.empty()) continue;
        if (!first) j += ",";
        j += d;
        first = false;
    }
    j += "]";

    j += ",\"cpu_temp_c\":";
    j += has_temp ? Num(temp_c) : "null";
    j += "}";
    return j;
}

std::string ServicesJson()
{
    std::string j = "{\"services\":[";
    bool first = true;
    for (const auto &u : Units())
    {
        if (!first) j += ",";
        j += UnitJson(u);
        first = false;
    }
    j += "]}";
    return j;
}

std::string ServiceActionJson(const std::string &unit, const std::string &action)
{
    std::string out;
    // 板端无 polkit:非 root 时经 sudo -n 提权(配合 /etc/sudoers.d/60-jxg-ops 的免密规则)
    const std::vector<std::string> cmd = (::geteuid() == 0)
        ? std::vector<std::string>{"/usr/bin/systemctl", action, unit}
        : std::vector<std::string>{"/usr/bin/sudo", "-n", "/usr/bin/systemctl", action, unit};
    const int code = RunCmd(cmd, out, 15000);

    // 合并输出截断 400 字符(按原始长度截断,再转义)
    std::string shown = out;
    if (shown.size() > 400) shown = shown.substr(0, 400);

    std::string j = "{\"unit\":\"" + JsonEsc(unit) + "\"";
    j += ",\"action\":\"" + JsonEsc(action) + "\"";
    j += ",\"ok\":";
    j += code == 0 ? "true" : "false";
    j += ",\"code\":" + std::to_string(code);
    j += ",\"output\":\"" + JsonEsc(shown) + "\"}";
    return j;
}

std::string LogTailJson(const std::string &unit, int lines)
{
    const int n = std::max(20, std::min(500, lines));
    std::string out;
    RunCmd({"/usr/bin/journalctl", "-u", unit, "-n", std::to_string(n),
            "--no-pager", "-o", "cat"}, out, 8000);

    std::string j = "{\"unit\":\"" + JsonEsc(unit) + "\",\"lines\":[";
    bool first = true;
    for (const auto &ln : SplitLines(out))
    {
        if (HasNoise(ln)) continue;
        if (!first) j += ",";
        j += "\"" + JsonEsc(ln) + "\"";
        first = false;
    }
    j += "]}";
    return j;
}

bool LogStreamStart(const std::string &unit, int lines, std::function<void(const std::string &)> emit)
{
    if (!emit) return false;
    const int n = std::max(20, std::min(500, lines));

    LogStreamStop();          // 先终止上一条流
    g_stream_stop.store(false);

    int   pipe_fd = -1;
    const pid_t pid = SpawnJournal(unit, n, true, pipe_fd);
    if (pid < 0) return false;
    {
        std::lock_guard<std::mutex> lk(g_stream_mu);
        g_stream_pid = pid;
    }

    std::string buf;
    while (true)
    {
        pollfd p{pipe_fd, POLLIN, 0};
        const int prc = ::poll(&p, 1, 200);
        if (prc < 0)
        {
            if (errno == EINTR) continue;
            break;
        }
        if (g_stream_stop.load()) break;
        if (prc == 0) continue;
        if (!(p.revents & (POLLIN | POLLHUP))) continue;

        char    tmp[4096];
        const ssize_t r = ::read(pipe_fd, tmp, sizeof tmp);
        if (r < 0)
        {
            if (errno == EINTR) continue;
            break;
        }
        if (r == 0) break;    // 子进程退出
        buf.append(tmp, static_cast<size_t>(r));

        size_t pos = 0;
        while ((pos = buf.find('\n')) != std::string::npos)
        {
            std::string ln = buf.substr(0, pos);
            buf.erase(0, pos + 1);
            if (!ln.empty() && ln.back() == '\r') ln.pop_back();
            if (ln.empty() || HasNoise(ln)) continue;
            emit(ln);
        }
        if (buf.size() > 65536) buf.clear();
    }

    ::close(pipe_fd);
    ::kill(pid, SIGTERM);     // 兜底:确保子进程退出
    int    status = 0;
    while (true)
    {
        const pid_t r = ::waitpid(pid, &status, 0);
        if (r == pid) break;
        if (r < 0 && errno == EINTR) continue;
        break;
    }
    {
        std::lock_guard<std::mutex> lk(g_stream_mu);
        if (g_stream_pid == pid) g_stream_pid = -1;
    }
    return true;
}

void LogStreamStop()
{
    g_stream_stop.store(true);
    std::lock_guard<std::mutex> lk(g_stream_mu);
    if (g_stream_pid > 0) ::kill(g_stream_pid, SIGTERM);
}

bool LogStreamStopRequested()
{
    return g_stream_stop.load();
}

// ------------------------------------------------------------------ base64
std::string Base64Encode(const std::string &s)
{
    std::string out;
    out.reserve((s.size() + 2) / 3 * 4);
    size_t i = 0;
    for (; i + 2 < s.size(); i += 3)
    {
        const unsigned int v = (static_cast<unsigned int>(s[i]) << 16)
                             | (static_cast<unsigned int>(s[i + 1]) << 8)
                             | static_cast<unsigned int>(s[i + 2]);
        out += kB64[(v >> 18) & 0x3F];
        out += kB64[(v >> 12) & 0x3F];
        out += kB64[(v >> 6) & 0x3F];
        out += kB64[v & 0x3F];
    }
    const size_t rest = s.size() - i;
    if (rest == 1)
    {
        const unsigned int v = static_cast<unsigned int>(s[i]) << 16;
        out += kB64[(v >> 18) & 0x3F];
        out += kB64[(v >> 12) & 0x3F];
        out += "==";
    }
    else if (rest == 2)
    {
        const unsigned int v = (static_cast<unsigned int>(s[i]) << 16)
                             | (static_cast<unsigned int>(s[i + 1]) << 8);
        out += kB64[(v >> 18) & 0x3F];
        out += kB64[(v >> 12) & 0x3F];
        out += kB64[(v >> 6) & 0x3F];
        out += '=';
    }
    return out;
}

bool Base64Decode(const std::string &in, std::string *out)
{
    if (out == nullptr) return false;
    out->clear();
    out->reserve(in.size() * 3 / 4 + 3);
    unsigned int acc = 0;
    int          bits = 0;
    for (const char ch : in)
    {
        if (ch == '=') break;
        if (ch == '\n' || ch == '\r' || ch == ' ' || ch == '\t') continue;
        int v = -1;
        if (ch >= 'A' && ch <= 'Z')      v = ch - 'A';
        else if (ch >= 'a' && ch <= 'z') v = ch - 'a' + 26;
        else if (ch >= '0' && ch <= '9') v = ch - '0' + 52;
        else if (ch == '+')              v = 62;
        else if (ch == '/')              v = 63;
        else return false;
        acc = (acc << 6) | static_cast<unsigned int>(v);
        bits += 6;
        if (bits >= 8)
        {
            bits -= 8;
            out->push_back(static_cast<char>((acc >> bits) & 0xFF));
        }
    }
    return true;
}

// ------------------------------------------------------------------ PTY 对外接口
bool PtyStart(const std::string &id, int cols, int rows,
              std::function<void(const std::string &)> on_data)
{
    if (id.empty() || !on_data) return false;
    PtyClose(id);  // 同 id 先关闭旧会话

    struct winsize ws {};
    ws.ws_col = static_cast<unsigned short>(std::max(20, std::min(500, cols)));
    ws.ws_row = static_cast<unsigned short>(std::max(5, std::min(200, rows)));

    int master = -1;
    const pid_t pid = ::forkpty(&master, nullptr, nullptr, &ws);
    if (pid < 0) return false;

    if (pid == 0)
    {
        // 子进程:环境 + 工作目录 + 降权到 jinjiao(1000:1000),失败仅记录日志
        ::setenv("TERM", "xterm-256color", 1);
        const std::string home = jxg_paths::Home();
        ::setenv("HOME", home.c_str(), 1);
        if (::chdir(home.c_str()) != 0) PtyChildLog("chdir HOME 失败");
        if (::initgroups("jinjiao", 1000) != 0)
            PtyChildLog("initgroups(jinjiao,1000) 失败,不降权继续");
        if (::setgid(1000) != 0)
            PtyChildLog("setgid(1000) 失败,不降权继续");
        if (::setuid(1000) != 0)
            PtyChildLog("setuid(1000) 失败,不降权继续");
        ::execl("/bin/bash", "bash", "-l", static_cast<char *>(nullptr));
        ::_exit(127);
    }

    auto s = std::make_shared<PtySession>();
    s->id     = id;
    s->master = master;
    s->pid    = pid;
    {
        std::lock_guard<std::mutex> lk(g_pty_mu);
        g_pty_sessions[id] = s;
    }
    s->reader = std::thread(PtyReadLoop, s, std::move(on_data));
    return true;
}

bool PtyInput(const std::string &id, const std::string &raw)
{
    std::shared_ptr<PtySession> s;
    {
        std::lock_guard<std::mutex> lk(g_pty_mu);
        const auto it = g_pty_sessions.find(id);
        if (it == g_pty_sessions.end()) return false;
        s = it->second;
    }
    std::lock_guard<std::mutex> lk(s->mu);
    if (s->master < 0) return false;
    size_t off = 0;
    while (off < raw.size())
    {
        const ssize_t n = ::write(s->master, raw.data() + off, raw.size() - off);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
        if (n < 0 && errno == EINTR) continue;
        return false;
    }
    return true;
}

bool PtyResize(const std::string &id, int cols, int rows)
{
    std::shared_ptr<PtySession> s;
    {
        std::lock_guard<std::mutex> lk(g_pty_mu);
        const auto it = g_pty_sessions.find(id);
        if (it == g_pty_sessions.end()) return false;
        s = it->second;
    }
    std::lock_guard<std::mutex> lk(s->mu);
    if (s->master < 0) return false;
    struct winsize ws {};
    ws.ws_col = static_cast<unsigned short>(std::max(20, std::min(500, cols)));
    ws.ws_row = static_cast<unsigned short>(std::max(5, std::min(200, rows)));
    return ::ioctl(s->master, TIOCSWINSZ, &ws) == 0;
}

void PtyClose(const std::string &id)
{
    std::shared_ptr<PtySession> s;
    {
        std::lock_guard<std::mutex> lk(g_pty_mu);
        const auto it = g_pty_sessions.find(id);
        if (it == g_pty_sessions.end()) return;
        s = it->second;
        g_pty_sessions.erase(it);
    }

    s->stop.store(true);
    if (s->pid > 0 && !s->exited.load())
    {
        ::kill(s->pid, SIGHUP);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        ::kill(s->pid, SIGTERM);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        ::kill(s->pid, SIGKILL);
    }

    if (s->reader.joinable())
    {
        // 在 on_data 回调(读线程自身)里关闭时不能 join,detach 让读线程自行收尾
        if (std::this_thread::get_id() == s->reader.get_id()) s->reader.detach();
        else s->reader.join();
    }
}

void PtyCloseAll()
{
    std::vector<std::string> ids;
    {
        std::lock_guard<std::mutex> lk(g_pty_mu);
        ids.reserve(g_pty_sessions.size());
        for (const auto &kv : g_pty_sessions) ids.push_back(kv.first);
    }
    for (const auto &id : ids) PtyClose(id);
}

void PtySetExitHandler(std::function<void(const std::string &, int)> cb)
{
    std::lock_guard<std::mutex> lk(g_pty_exit_mu);
    g_pty_exit = std::move(cb);
}

// ------------------------------------------------------------------ FS 对外接口
std::string FsListJson(const std::string &path)
{
    std::string abs, err;
    if (!ResolvePath(path, false, abs, err)) return FsErr(err);

    struct stat st {};
    if (::stat(abs.c_str(), &st) != 0) return FsErr("路径不存在");
    if (!S_ISDIR(st.st_mode)) return FsErr("不是目录");

    std::string entries;
    bool        first = true;
    DIR *d = ::opendir(abs.c_str());
    if (d == nullptr) return FsErr("无法打开目录");
    while (const dirent *e = ::readdir(d))
    {
        const std::string name = e->d_name;
        if (name == "." || name == "..") continue;
        struct stat es {};
        if (::lstat((abs + "/" + name).c_str(), &es) != 0) continue;
        if (!first) entries += ",";
        char perm[8];
        std::snprintf(perm, sizeof perm, "%04o", static_cast<unsigned int>(es.st_mode & 07777));
        entries += "{\"name\":\"" + JsonEsc(name) + "\"";
        entries += ",\"type\":\"" + TypeOf(es.st_mode) + "\"";
        entries += ",\"size\":" + std::to_string(static_cast<long long>(es.st_size));
        entries += ",\"perm\":\"" + std::string(perm) + "\"";
        entries += ",\"mtime\":" + std::to_string(static_cast<long long>(es.st_mtime));
        entries += "}";
        first = false;
    }
    ::closedir(d);

    std::string parent = "null";
    if (abs != std::string(kFsRoot))
    {
        const size_t slash = abs.find_last_of('/');
        const std::string p = slash == 0 ? std::string("/") : abs.substr(0, slash);
        parent = "\"" + JsonEsc(p) + "\"";
    }

    std::string data = "{\"path\":\"" + JsonEsc(abs) + "\"";
    data += ",\"parent\":" + parent;
    data += ",\"entries\":[" + entries + "]}";
    return FsOk(data);
}

std::string FsReadJson(const std::string &path)
{
    std::string abs, err;
    if (!ResolvePath(path, false, abs, err)) return FsErr(err);

    struct stat st {};
    if (::stat(abs.c_str(), &st) != 0) return FsErr("路径不存在");
    if (!S_ISREG(st.st_mode)) return FsErr("不是普通文件");

    const long long size = static_cast<long long>(st.st_size);
    if (size > 2LL * 1024 * 1024) return FsErr("文件过大(>2MB)");

    std::string content;
    const int fd = ::open(abs.c_str(), O_RDONLY);
    if (fd < 0) return FsErr("打开失败");
    char    tmp[4096];
    ssize_t n = 0;
    while ((n = ::read(fd, tmp, sizeof tmp)) > 0) content.append(tmp, static_cast<size_t>(n));
    ::close(fd);

    std::string data = "{\"path\":\"" + JsonEsc(abs) + "\"";
    data += ",\"size\":" + std::to_string(static_cast<long long>(content.size()));
    data += ",\"content\":\"" + Base64Encode(content) + "\"}";
    return FsOk(data);
}

std::string FsWriteJson(const std::string &path, const std::string &b64)
{
    std::string content;
    if (!Base64Decode(b64, &content)) return FsErr("content 不是合法 base64");
    if (content.size() > 8ULL * 1024 * 1024) return FsErr("文件过大(>8MB)");

    std::string abs, err;
    if (!ResolvePath(path, true, abs, err)) return FsErr(err);

    const int fd = ::open(abs.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return FsErr("写入失败(无法打开)");
    size_t off = 0;
    while (off < content.size())
    {
        const ssize_t n = ::write(fd, content.data() + off, content.size() - off);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
        if (n < 0 && errno == EINTR) continue;
        ::close(fd);
        return FsErr("写入失败");
    }
    ::close(fd);
    return FsOk("{\"path\":\"" + JsonEsc(abs) + "\",\"size\":" + std::to_string(static_cast<long long>(content.size())) + "}");
}

std::string FsMkdirJson(const std::string &path)
{
    std::string abs, err;
    if (!ResolvePath(path, true, abs, err)) return FsErr(err);

    if (::mkdir(abs.c_str(), 0755) != 0)
    {
        if (errno == EEXIST) return FsErr("已存在");
        return FsErr("创建目录失败");
    }
    return FsOk("{\"path\":\"" + JsonEsc(abs) + "\"}");
}

std::string FsDeleteJson(const std::string &path)
{
    std::string abs, err;
    if (!ResolvePath(path, false, abs, err)) return FsErr(err);

    struct stat st {};
    if (::lstat(abs.c_str(), &st) != 0) return FsErr("路径不存在");

    if (S_ISDIR(st.st_mode))
    {
        bool non_empty = false;
        DIR *d = ::opendir(abs.c_str());
        if (d == nullptr) return FsErr("无法打开目录");
        while (const dirent *e = ::readdir(d))
        {
            const std::string name = e->d_name;
            if (name == "." || name == "..") continue;
            non_empty = true;
            break;
        }
        ::closedir(d);
        if (non_empty) return FsErr("目录非空");
        if (::rmdir(abs.c_str()) != 0) return FsErr("删除目录失败");
    }
    else
    {
        if (::unlink(abs.c_str()) != 0) return FsErr("删除失败");
    }
    return FsOk("{\"path\":\"" + JsonEsc(abs) + "\",\"deleted\":true}");
}

// ------------------------------------------------------------------ SLAM 地图对外接口
std::string MapListJson()
{
    struct stat rst {};
    if (::stat(kMapRoot, &rst) != 0 || !S_ISDIR(rst.st_mode)) return FsErr("地图目录不存在");

    struct Item
    {
        std::string name;
        long long   size     = 0;
        double      mtime    = 0.0;
        long long   points   = 0;
        double      frames   = 0.0;
        double      elapsed  = 0.0;
        double      voxel    = 0.0;
        bool        has_elapsed = false;
        bool        has_voxel   = false;
    };

    std::vector<Item> items;
    DIR *d = ::opendir(kMapRoot);
    if (d == nullptr) return FsErr("无法打开地图目录");
    while (const dirent *e = ::readdir(d))
    {
        const std::string name = e->d_name;
        if (!ValidMapName(name)) continue;
        const std::string path = std::string(kMapRoot) + "/" + name;
        struct stat es {};
        if (::lstat(path.c_str(), &es) != 0 || !S_ISREG(es.st_mode)) continue;

        Item it;
        it.name  = name;
        it.size  = static_cast<long long>(es.st_size);
        it.mtime = static_cast<double>(es.st_mtim.tv_sec) + static_cast<double>(es.st_mtim.tv_nsec) / 1e9;
        it.points = PcdPointsOfFile(path);

        // 同名 .json 边车:frames / elapsed_s / voxel_size 缺省 0 / null
        std::string js;
        const std::string json_path = path.substr(0, path.size() - 4) + ".json";
        if (ReadFile(json_path, js))
        {
            double v = 0.0;
            if (JsonNumByKey(js, "frames", v))    it.frames = v;
            if (JsonNumByKey(js, "elapsed_s", v)) { it.elapsed = v; it.has_elapsed = true; }
            if (JsonNumByKey(js, "voxel_size", v)) { it.voxel = v; it.has_voxel = true; }
        }
        items.push_back(it);
    }
    ::closedir(d);

    std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) { return a.mtime > b.mtime; });

    std::string maps;
    bool        first = true;
    for (const auto &it : items)
    {
        if (!first) maps += ",";
        char mb[32];
        std::snprintf(mb, sizeof mb, "%.3f", it.mtime);
        maps += "{\"name\":\"" + JsonEsc(it.name) + "\"";
        maps += ",\"size\":" + std::to_string(it.size);
        maps += ",\"mtime\":" + std::string(mb);
        maps += ",\"points\":" + std::to_string(it.points);
        maps += ",\"frames\":" + std::to_string(static_cast<long long>(std::llround(it.frames)));
        maps += ",\"elapsed_s\":";
        maps += it.has_elapsed ? Num(it.elapsed) : "null";
        maps += ",\"voxel_size\":";
        maps += it.has_voxel ? Num(it.voxel) : "null";
        maps += "}";
        first = false;
    }

    std::string data = "{\"dir\":\"" + JsonEsc(kMapRoot) + "\"";
    data += ",\"maps\":[" + maps + "]}";
    return FsOk(data);
}

std::string MapReadJson(const std::string &name, int max_points)
{
    const int cap = std::max(1000, std::min(200000, max_points <= 0 ? 80000 : max_points));

    std::string abs, err;
    if (!ResolveMapPath(name, abs, err)) return FsErr(err);

    const int fd = ::open(abs.c_str(), O_RDONLY);
    if (fd < 0) return FsErr("打开地图失败");

    PcdHeader h;
    if (!ParsePcdHeader(fd, h, err))
    {
        ::close(fd);
        return FsErr(err);
    }
    if (!h.binary)
    {
        ::close(fd);
        return FsErr("仅支持 binary pcd");
    }

    const PcdField *fx = FindField(h, "x");
    const PcdField *fy = FindField(h, "y");
    const PcdField *fz = FindField(h, "z");
    if (fx == nullptr || fy == nullptr || fz == nullptr || h.point_step <= 0)
    {
        ::close(fd);
        return FsErr("PCD 缺少 x/y/z 字段");
    }

    // rgb:单字段 rgb/rgba(打包) 或 r/g/b 三个字段
    const PcdField *frgb = FindField(h, "rgb");
    if (frgb == nullptr) frgb = FindField(h, "rgba");
    const PcdField *fr = FindField(h, "r");
    const PcdField *fg = FindField(h, "g");
    const PcdField *fb = FindField(h, "b");
    const bool has_rgb = frgb != nullptr || (fr != nullptr && fg != nullptr && fb != nullptr);

    // 数据区一次性整块读入(只保留一份原始副本);超出 point_step 的尾部点忽略
    struct stat st {};
    if (::fstat(fd, &st) != 0)
    {
        ::close(fd);
        return FsErr("读取文件信息失败");
    }
    const long long data_size = static_cast<long long>(st.st_size) - h.data_offset;
    if (data_size <= 0)
    {
        ::close(fd);
        return FsErr("PCD 数据区为空");
    }
    if (data_size > 128LL * 1024 * 1024)
    {
        ::close(fd);
        return FsErr("PCD 过大(>128MB)");
    }

    std::vector<unsigned char> buf(static_cast<size_t>(data_size));
    long long off = 0;
    while (off < data_size)
    {
        const ssize_t n = ::pread(fd, buf.data() + off, static_cast<size_t>(data_size - off),
                                  h.data_offset + off);
        if (n > 0) { off += n; continue; }
        if (n < 0 && errno == EINTR) continue;
        ::close(fd);
        return FsErr("读取 PCD 数据失败");
    }
    ::close(fd);

    long long total = static_cast<long long>(data_size) / h.point_step;
    if (h.total > 0 && h.total < total) total = h.total;

    // 等步长抽样:step = ceil(total/cap);bounds 对全量点计算
    int       step = 1;
    if (total > cap) step = static_cast<int>((total + cap - 1) / cap);

    std::string xyz;
    std::string rgb;
    xyz.reserve(static_cast<size_t>(std::min<long long>(total, cap)) * 12);
    if (has_rgb) rgb.reserve(static_cast<size_t>(std::min<long long>(total, cap)) * 3);

    double    mn[3] = {0.0, 0.0, 0.0};
    double    mx[3] = {0.0, 0.0, 0.0};
    bool      any   = false;

    for (long long i = 0; i < total; ++i)
    {
        const unsigned char *p = buf.data() + static_cast<size_t>(i) * h.point_step;
        const double x = ReadNum(p + fx->offset, *fx);
        const double y = ReadNum(p + fy->offset, *fy);
        const double z = ReadNum(p + fz->offset, *fz);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

        if (!any)
        {
            mn[0] = mx[0] = x; mn[1] = mx[1] = y; mn[2] = mx[2] = z;
            any = true;
        }
        else
        {
            if (x < mn[0]) mn[0] = x; else if (x > mx[0]) mx[0] = x;
            if (y < mn[1]) mn[1] = y; else if (y > mx[1]) mx[1] = y;
            if (z < mn[2]) mn[2] = z; else if (z > mx[2]) mx[2] = z;
        }

        if (step > 1 && (i % step) != 0) continue;

        PutF32(xyz, x);
        PutF32(xyz, y);
        PutF32(xyz, z);
        if (has_rgb)
        {
            unsigned int v = 0;
            if (frgb != nullptr) v = ReadPacked(p + frgb->offset, *frgb);
            else
            {
                // r/g/b 分字段(uint8 常见,也兼容更大整型)
                const unsigned int r = static_cast<unsigned int>(ReadNum(p + fr->offset, *fr)) & 0xFF;
                const unsigned int g = static_cast<unsigned int>(ReadNum(p + fg->offset, *fg)) & 0xFF;
                const unsigned int b = static_cast<unsigned int>(ReadNum(p + fb->offset, *fb)) & 0xFF;
                v = (r << 16) | (g << 8) | b;
            }
            rgb.push_back(static_cast<char>((v >> 16) & 0xFF));
            rgb.push_back(static_cast<char>((v >> 8) & 0xFF));
            rgb.push_back(static_cast<char>(v & 0xFF));
        }
    }
    if (!any) { mn[0] = mn[1] = mn[2] = 0.0; mx[0] = mx[1] = mx[2] = 0.0; }

    const long long count = static_cast<long long>(xyz.size()) / 12;

    std::string data = "{\"name\":\"" + JsonEsc(name) + "\"";
    data += ",\"count\":" + std::to_string(count);
    data += ",\"total_points\":" + std::to_string(total);
    data += ",\"step\":" + std::to_string(step);
    data += ",\"bounds\":{\"min\":[" + Num(mn[0]) + "," + Num(mn[1]) + "," + Num(mn[2]) + "]";
    data += ",\"max\":[" + Num(mx[0]) + "," + Num(mx[1]) + "," + Num(mx[2]) + "]}";
    data += ",\"xyz\":\"" + Base64Encode(xyz) + "\"";
    data += ",\"rgb\":\"" + Base64Encode(rgb) + "\"";
    data += ",\"has_rgb\":";
    data += has_rgb ? "true" : "false";
    data += "}";
    return FsOk(data);
}

std::string MapDeleteJson(const std::string &name)
{
    std::string abs, err;
    if (!ResolveMapPath(name, abs, err)) return FsErr(err);

    if (::unlink(abs.c_str()) != 0) return FsErr("删除失败");

    // 同名边车 .json(存在才删,失败不影响结果)
    const std::string json_path = abs.substr(0, abs.size() - 4) + ".json";
    struct stat st {};
    if (::lstat(json_path.c_str(), &st) == 0) ::unlink(json_path.c_str());

    return FsOk("{\"name\":\"" + JsonEsc(name) + "\",\"deleted\":true}");
}

// ------------------------------------------------------------------ 只读系统信息
namespace
{
std::string TrimCopy(const std::string &s)
{
    size_t a = 0, b = s.size();
    while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}
}  // namespace

std::string PsJson()
{
    std::ostringstream os;
    os << "{\"procs\":[";
    bool first = true;
    DIR *d = ::opendir("/proc");
    if (d)
    {
        while (dirent *de = ::readdir(d))
        {
            if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
            const int pid = std::atoi(de->d_name);
            const std::string base = "/proc/" + std::string(de->d_name);
            std::ifstream cf(base + "/comm");
            std::string comm;
            std::getline(cf, comm);
            std::ifstream clf(base + "/cmdline");
            std::string cmdline, ch;
            while (std::getline(clf, ch, '\0')) { if (!cmdline.empty()) cmdline += ' '; cmdline += ch; }
            cmdline = TrimCopy(cmdline);
            if (cmdline.empty()) cmdline = comm;
            std::ifstream sf(base + "/stat");
            std::string stat_line;
            std::getline(sf, stat_line);
            std::string state = "?";
            int ppid = 0;
            long rss_pages = 0;
            unsigned long long utime = 0, stime = 0;
            if (!stat_line.empty())
            {
                auto rp = stat_line.rfind(')');
                if (rp != std::string::npos)
                {
                    std::istringstream iss(stat_line.substr(rp + 1));
                    iss >> state >> ppid;
                    for (int i = 0; i < 9; ++i) { std::string skip; iss >> skip; }
                    iss >> utime >> stime;
                    for (int i = 0; i < 8; ++i) { std::string skip; iss >> skip; }
                    iss >> rss_pages;
                }
            }
            const long hz = sysconf(_SC_CLK_TCK);
            const double cpu_s = hz > 0 ? double(utime + stime) / double(hz) : 0.0;
            const long rss_kb = rss_pages * (sysconf(_SC_PAGESIZE) / 1024);
            if (!first) os << ",";
            first = false;
            os << "{\"pid\":" << pid << ",\"ppid\":" << ppid
               << ",\"comm\":\"" << JsonEsc(comm) << "\",\"state\":\"" << state
               << "\",\"rss_kb\":" << rss_kb << ",\"cpu_s\":" << Num(cpu_s)
               << ",\"cmd\":\"" << JsonEsc(cmdline) << "\"}";
        }
        ::closedir(d);
    }
    os << "]}";
    return FsOk(os.str());
}

std::string NetJson()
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

    ifaddrs *ifa_list = nullptr;
    if (::getifaddrs(&ifa_list) == 0)
    {
        for (ifaddrs *ifa = ifa_list; ifa; ifa = ifa->ifa_next)
        {
            if (!ifa->ifa_name) continue;
            IfInfo &info = ifaces[ifa->ifa_name];
            info.up = info.up || (ifa->ifa_flags & IFF_UP);
            info.running = info.running || (ifa->ifa_flags & IFF_RUNNING);
            info.loopback = info.loopback || (ifa->ifa_flags & IFF_LOOPBACK);
            if (!ifa->ifa_addr) continue;
            char buf[INET6_ADDRSTRLEN] = {0};
            if (ifa->ifa_addr->sa_family == AF_INET)
            {
                if (::inet_ntop(AF_INET, &reinterpret_cast<sockaddr_in *>(ifa->ifa_addr)->sin_addr,
                                buf, sizeof buf))
                    info.v4.emplace_back(buf);
            }
            else if (ifa->ifa_addr->sa_family == AF_INET6)
            {
                if (::inet_ntop(AF_INET6, &reinterpret_cast<sockaddr_in6 *>(ifa->ifa_addr)->sin6_addr,
                                buf, sizeof buf))
                {
                    const auto scope = reinterpret_cast<sockaddr_in6 *>(ifa->ifa_addr)->sin6_scope_id;
                    info.v6.emplace_back(scope ? std::string(buf) + "%" + std::to_string(scope) : std::string(buf));
                }
            }
        }
        ::freeifaddrs(ifa_list);
    }
    if (DIR *d = ::opendir("/sys/class/net"))
    {
        while (dirent *de = ::readdir(d))
        {
            if (de->d_name[0] == '.') continue;
            const std::string name = de->d_name;
            const std::string base = "/sys/class/net/" + name;
            IfInfo &info = ifaces[name];
            { std::ifstream f(base + "/operstate"); std::getline(f, info.operstate); info.operstate = TrimCopy(info.operstate); }
            { std::ifstream f(base + "/address"); std::getline(f, info.mac); info.mac = TrimCopy(info.mac); }
            { std::ifstream f(base + "/mtu"); f >> info.mtu; }
            { std::ifstream f(base + "/type"); f >> info.type; }
        }
        ::closedir(d);
    }
    {
        std::ifstream f("/proc/net/dev");
        std::string line;
        std::getline(f, line);
        std::getline(f, line);
        while (std::getline(f, line))
        {
            auto cp = line.find(':');
            if (cp == std::string::npos) continue;
            const std::string name = TrimCopy(line.substr(0, cp));
            std::istringstream iss(line.substr(cp + 1));
            unsigned long long c[16] = {0};
            for (int i = 0; i < 16 && (iss >> c[i]); ++i) {}
            IfStat s;
            s.rx = c[0]; s.rx_err = c[2]; s.tx = c[8]; s.tx_err = c[10];
            ifaces[name].st = s;
        }
    }

    std::ostringstream os;
    os << "{\"ifaces\":[";
    bool first = true;
    for (const auto &kv : ifaces)
    {
        const IfInfo &n = kv.second;
        if (!first) os << ",";
        first = false;
        os << "{\"name\":\"" << JsonEsc(kv.first) << "\""
           << ",\"up\":" << (n.up ? "true" : "false")
           << ",\"running\":" << (n.running ? "true" : "false")
           << ",\"loopback\":" << (n.loopback ? "true" : "false")
           << ",\"operstate\":\"" << JsonEsc(n.operstate) << "\""
           << ",\"mac\":\"" << JsonEsc(n.mac) << "\""
           << ",\"mtu\":" << n.mtu << ",\"type\":" << n.type
           << ",\"v4\":[";
        for (size_t i = 0; i < n.v4.size(); ++i) { if (i) os << ","; os << "\"" << JsonEsc(n.v4[i]) << "\""; }
        os << "],\"v6\":[";
        for (size_t i = 0; i < n.v6.size(); ++i) { if (i) os << ","; os << "\"" << JsonEsc(n.v6[i]) << "\""; }
        os << "],\"rx\":" << n.st.rx << ",\"tx\":" << n.st.tx
           << ",\"rx_err\":" << n.st.rx_err << ",\"tx_err\":" << n.st.tx_err << "}";
    }
    os << "]}";
    return FsOk(os.str());
}

std::string DevJson()
{
    struct DevEntry {
        std::string name, type, link;
        unsigned major = 0, minor = 0;
        long long size = 0;
        long mtime = 0;
    };
    std::vector<DevEntry> entries;
    if (DIR *d = ::opendir("/dev"))
    {
        while (dirent *de = ::readdir(d))
        {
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
            if (S_ISCHR(lst.st_mode) || S_ISBLK(lst.st_mode))
            {
                e.major = ::major(lst.st_rdev);
                e.minor = ::minor(lst.st_rdev);
            }
            e.size = static_cast<long long>(lst.st_size);
            e.mtime = static_cast<long>(lst.st_mtime);
            if (e.type == "link")
            {
                char buf[1024];
                const ssize_t n = ::readlink(path.c_str(), buf, sizeof buf - 1);
                if (n > 0) { buf[n] = '\0'; e.link = buf; }
            }
            entries.push_back(std::move(e));
        }
        ::closedir(d);
    }
    std::sort(entries.begin(), entries.end(),
              [](const DevEntry &a, const DevEntry &b) { return a.name < b.name; });
    std::ostringstream os;
    os << "{\"devs\":[";
    bool first = true;
    for (const auto &e : entries)
    {
        if (!first) os << ",";
        first = false;
        os << "{\"name\":\"" << JsonEsc(e.name) << "\",\"type\":\"" << e.type
           << "\",\"major\":" << e.major << ",\"minor\":" << e.minor
           << ",\"size\":" << e.size << ",\"mtime\":" << e.mtime
           << ",\"link\":\"" << JsonEsc(e.link) << "\"}";
    }
    os << "]}";
    return FsOk(os.str());
}

std::string SyslogJson(int lines)
{
    if (lines <= 0) lines = 2000;
    if (lines > 10000) lines = 10000;
    std::string out;
    std::vector<std::string> argv = {"/usr/bin/journalctl", "-b", "--no-pager", "-n", std::to_string(lines)};
    if (::access(argv[0].c_str(), X_OK) != 0) argv[0] = "journalctl";
    RunCmd(argv, out, 8000);
    std::ostringstream os;
    os << "{\"lines\":[";
    bool first = true;
    for (auto &ln : SplitLines(out))
    {
        if (!first) os << ",";
        first = false;
        os << "\"" << JsonEsc(ln) << "\"";
    }
    os << "]}";
    return FsOk(os.str());
}

std::string AboutJson()
{
    char cwd[1024] = {0};
    if (!::getcwd(cwd, sizeof cwd - 1)) cwd[0] = '\0';
    std::ostringstream os;
    os << "{\"proc\":\"web_server\",\"version\":\"" APP_VERSION
       << "\",\"build\":\"" BUILD_NUMBER << "\",\"built\":\"" BUILD_TIMESTAMP
       << "\",\"cwd\":\"" << JsonEsc(cwd) << "\"}";
    return FsOk(os.str());
}

// ---------------------------------------------------------------- 主控模型
static bool ModelNameSafe(const std::string &s)
{
    if (s.empty() || s == "." || s == "..") return false;
    for (unsigned char ch : s)
        if (ch == '/' || ch == '\\' || ch < 0x20) return false;
    return true;
}

// 读取 config.yaml 顶层 model_name(兼容单/双引号/裸值/行尾注释)
static std::string ModelReadName(const std::string &cfg)
{
    std::ifstream ifs(cfg);
    if (!ifs) return "";
    std::string line;
    while (std::getline(ifs, line))
    {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t'))
            line.pop_back();
        size_t i = 0;
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
        if (i >= line.size() || line[i] == '#') continue;
        const char kKey[] = "model_name:";
        const size_t kLen = sizeof(kKey) - 1;
        if (line.compare(i, kLen, kKey) != 0) continue;
        std::string v = line.substr(i + kLen);
        size_t a = v.find_first_not_of(" \t");
        size_t b = v.find_last_not_of(" \t");
        if (a == std::string::npos) return "";
        v = v.substr(a, b - a + 1);
        if (v.size() >= 2 && ((v.front() == '"' && v.back() == '"') ||
                              (v.front() == '\'' && v.back() == '\'')))
            v = v.substr(1, v.size() - 2);
        size_t hash = v.find(" #");
        if (hash != std::string::npos) v = v.substr(0, hash);
        return v;
    }
    return "";
}

// 原子改写 config.yaml 的 model_name(tmp -> fsync -> rename -> fsync dir)
static bool ModelWriteName(const std::string &cfg, const std::string &name)
{
    std::ifstream ifs(cfg);
    if (!ifs) return false;
    std::ostringstream all;
    all << ifs.rdbuf();
    ifs.close();

    std::istringstream iss(all.str());
    std::ostringstream oss;
    std::string line;
    bool replaced = false;
    while (std::getline(iss, line))
    {
        std::string out_line = line;
        if (!replaced)
        {
            size_t i = 0;
            while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) ++i;
            const char kKey[] = "model_name:";
            const size_t kLen = sizeof(kKey) - 1;
            if (i < line.size() && line[i] != '#' && line.compare(i, kLen, kKey) == 0)
            {
                out_line = line.substr(0, i) + "model_name: \"" + name + "\"";
                replaced = true;
            }
        }
        oss << out_line << "\n";
    }
    if (!replaced) return false;

    const std::string tmp = cfg + ".tmp_model_switch";
    const std::string content = oss.str();
    int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return false;
    size_t off = 0;
    while (off < content.size())
    {
        ssize_t w = ::write(fd, content.data() + off, content.size() - off);
        if (w > 0) off += static_cast<size_t>(w);
        else if (errno == EINTR) continue;
        else { ::close(fd); ::unlink(tmp.c_str()); return false; }
    }
    if (::fsync(fd) != 0) { ::close(fd); ::unlink(tmp.c_str()); return false; }
    ::close(fd);
    if (::rename(tmp.c_str(), cfg.c_str()) != 0)
    {
        ::unlink(tmp.c_str());
        return false;
    }
    std::string dir = cfg.substr(0, cfg.find_last_of('/'));
    if (dir.empty()) dir = "/";
    int dfd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY);
    if (dfd >= 0) { ::fsync(dfd); ::close(dfd); }
    return true;
}

std::string ModelListJson()
{
    const std::string base = PolicyDir();
    std::vector<std::string> robots;
    if (DIR *d = ::opendir(base.c_str()))
    {
        struct dirent *de;
        while ((de = ::readdir(d)) != nullptr)
        {
            std::string nm = de->d_name;
            if (nm == "." || nm == "..") continue;
            std::string full = base + "/" + nm;
            struct stat st{};
            if (::stat(full.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) robots.push_back(nm);
        }
        ::closedir(d);
        std::sort(robots.begin(), robots.end());
    }

    std::ostringstream os;
    os << "{\"policy_dir\":\"" << JsonEsc(base) << "\",\"robots\":[";
    for (size_t ri = 0; ri < robots.size(); ++ri)
    {
        if (ri) os << ",";
        const std::string &rname = robots[ri];
        os << "{\"name\":\"" << JsonEsc(rname) << "\",\"models\":[";
        std::string rdir = base + "/" + rname;
        std::vector<std::string> subs;
        if (DIR *d2 = ::opendir(rdir.c_str()))
        {
            struct dirent *de2;
            while ((de2 = ::readdir(d2)) != nullptr)
            {
                std::string nm = de2->d_name;
                if (nm == "." || nm == "..") continue;
                std::string full = rdir + "/" + nm;
                struct stat st{};
                if (::stat(full.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) subs.push_back(nm);
            }
            ::closedir(d2);
            std::sort(subs.begin(), subs.end());
        }
        for (size_t si = 0; si < subs.size(); ++si)
        {
            if (si) os << ",";
            const std::string &sname = subs[si];
            std::string sdir = rdir + "/" + sname;
            std::string cfg = sdir + "/config.yaml";
            struct stat cst{};
            bool has_cfg = (::stat(cfg.c_str(), &cst) == 0 && S_ISREG(cst.st_mode));
            std::string active = has_cfg ? ModelReadName(cfg) : "";

            std::vector<std::pair<std::string, std::pair<long long, long long>>> files;
            if (DIR *d3 = ::opendir(sdir.c_str()))
            {
                struct dirent *de3;
                while ((de3 = ::readdir(d3)) != nullptr)
                {
                    std::string fn = de3->d_name;
                    if (fn == "." || fn == "..") continue;
                    std::string full = sdir + "/" + fn;
                    struct stat fst{};
                    if (::stat(full.c_str(), &fst) != 0 || !S_ISREG(fst.st_mode)) continue;
                    auto ends = [](const std::string &s, const char *suf) {
                        size_t n = std::strlen(suf);
                        return s.size() >= n && s.compare(s.size() - n, n, suf) == 0;
                    };
                    if (!(ends(fn, ".onnx") || ends(fn, ".pt") || ends(fn, ".pth") ||
                          ends(fn, ".jit") || ends(fn, ".ckpt") || fn == "config.yaml"))
                        continue;
                    files.push_back({fn, {static_cast<long long>(fst.st_size),
                                          static_cast<long long>(fst.st_mtime)}});
                }
                ::closedir(d3);
                std::sort(files.begin(), files.end(),
                          [](const auto &a, const auto &b) { return a.first < b.first; });
            }
            os << "{\"name\":\"" << JsonEsc(sname) << "\""
               << ",\"has_config\":" << (has_cfg ? "true" : "false")
               << ",\"active\":\"" << JsonEsc(active) << "\",\"files\":[";
            for (size_t fi = 0; fi < files.size(); ++fi)
            {
                if (fi) os << ",";
                os << "{\"name\":\"" << JsonEsc(files[fi].first) << "\""
                   << ",\"size\":" << files[fi].second.first
                   << ",\"mtime\":" << files[fi].second.second << "}";
            }
            os << "]}";
        }
        os << "]}";
    }
    os << "]}";
    return FsOk(os.str());
}

std::string ModelSwitchJson(const std::string &robot, const std::string &model,
                            const std::string &file)
{
    if (!ModelNameSafe(robot) || !ModelNameSafe(model) || !ModelNameSafe(file))
        return FsErr("非法的模型名称");
    const std::string dir = PolicyDir() + "/" + robot + "/" + model;
    const std::string cfg = dir + "/config.yaml";
    const std::string mdl = dir + "/" + file;
    struct stat st{};
    if (::stat(mdl.c_str(), &st) != 0 || !S_ISREG(st.st_mode))
        return FsErr("模型文件不存在");
    if (::stat(cfg.c_str(), &st) != 0 || !S_ISREG(st.st_mode))
        return FsErr("config.yaml 不存在");
    if (!ModelWriteName(cfg, file)) return FsErr("写入 config.yaml 失败(未找到 model_name 字段?)");
    std::ostringstream os;
    os << "{\"robot\":\"" << JsonEsc(robot) << "\",\"model\":\"" << JsonEsc(model)
       << "\",\"active\":\"" << JsonEsc(file) << "\"}";
    return FsOk(os.str());
}
}  // namespace board_ops
