// 本机 API 实现: 把原 web/webserver.py(8080) 的接口收进 web_server。
//
// 设计:
//   - 地图(/api/maps)、调试页 ros/dog 生命周期(/api/debug)、建图录制
//     (/api/slam-record) 全部由本进程直接处理, 不再访问 8080。
//   - 定时任务/避障配置/头盔检测这三块逻辑依赖既有 Python 模块, 由 web_server
//     启动一个 Unix socket 辅助进程(scripts/domain_helper.py), 本进程只做 HTTP
//     入口与转发; 不占用任何 TCP 端口。
#include "local_api.hpp"
#include "paths.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include <netinet/in.h>
#include <poll.h>

extern "C" char **environ;

namespace {

using local_api::Response;

// ───────────────────────── 基础工具 ─────────────────────────

std::string Home()
{
    return jxg_paths::Home();
}

double NowSec()
{
    return std::chrono::duration<double>(
               std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string Trim(const std::string &s)
{
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string JsonEscape(const std::string &s)
{
    std::string out;
    out.reserve(s.size() + 16);
    for (unsigned char ch : s) {
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (ch < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", ch);
                    out += buf;
                } else {
                    out += static_cast<char>(ch);
                }
        }
    }
    return out;
}

std::string ReadFile(const std::string &path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

bool WriteFileAtomic(const std::string &path, const std::string &data)
{
    const std::string tmp = path + ".tmp";
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f.write(data.data(), static_cast<std::streamsize>(data.size()));
        if (!f) return false;
    }
    return std::rename(tmp.c_str(), path.c_str()) == 0;
}

void Mkdirs(const std::string &path)
{
    std::string cur;
    for (size_t i = 0; i <= path.size(); ++i) {
        if (i == path.size() || path[i] == '/') {
            if (!cur.empty() && cur != "/") ::mkdir(cur.c_str(), 0755);
        }
        if (i < path.size()) cur += path[i];
    }
}

std::string UrlDecode(const std::string &in)
{
    std::string out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '%' && i + 2 < in.size() &&
            std::isxdigit(static_cast<unsigned char>(in[i + 1])) &&
            std::isxdigit(static_cast<unsigned char>(in[i + 2]))) {
            auto hex = [](char c) -> int {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                return c - 'A' + 10;
            };
            out += static_cast<char>(hex(in[i + 1]) * 16 + hex(in[i + 2]));
            i += 2;
        } else if (in[i] == '+') {
            out += ' ';
        } else {
            out += in[i];
        }
    }
    return out;
}

std::string UrlEncode(const std::string &in)
{
    static const char *hex = "0123456789ABCDEF";
    std::string out;
    for (unsigned char ch : in) {
        if (std::isalnum(ch) || ch == '-' || ch == '_' || ch == '.' || ch == '~') {
            out += static_cast<char>(ch);
        } else {
            out += '%';
            out += hex[ch >> 4];
            out += hex[ch & 0xF];
        }
    }
    return out;
}

std::string QueryGet(const std::string &query, const std::string &key)
{
    size_t p = 0;
    while (p <= query.size()) {
        size_t amp = query.find('&', p);
        if (amp == std::string::npos) amp = query.size();
        const std::string pair = query.substr(p, amp - p);
        const size_t eq = pair.find('=');
        if (eq != std::string::npos && UrlDecode(pair.substr(0, eq)) == key)
            return UrlDecode(pair.substr(eq + 1));
        if (amp == query.size()) break;
        p = amp + 1;
    }
    return {};
}

// 从扁平 JSON 里取 "key": <raw token>, 用于原样转述边车元信息。
std::string JsonRawValue(const std::string &json, const std::string &key)
{
    const std::string pat = "\"" + key + "\"";
    size_t p = json.find(pat);
    if (p == std::string::npos) return {};
    p = json.find(':', p + pat.size());
    if (p == std::string::npos) return {};
    ++p;
    while (p < json.size() && std::isspace(static_cast<unsigned char>(json[p]))) ++p;
    if (p >= json.size()) return {};
    const size_t start = p;
    if (json[p] == '"') {
        ++p;
        bool esc = false;
        for (; p < json.size(); ++p) {
            if (esc) { esc = false; continue; }
            if (json[p] == '\\') { esc = true; continue; }
            if (json[p] == '"') { ++p; break; }
        }
    } else if (json[p] == '{' || json[p] == '[') {
        const char open = json[p], close = open == '{' ? '}' : ']';
        int depth = 0;
        bool in_str = false, esc = false;
        for (; p < json.size(); ++p) {
            const char ch = json[p];
            if (in_str) {
                if (esc) esc = false;
                else if (ch == '\\') esc = true;
                else if (ch == '"') in_str = false;
                continue;
            }
            if (ch == '"') { in_str = true; continue; }
            if (ch == open) ++depth;
            else if (ch == close && --depth == 0) { ++p; break; }
        }
    } else {
        while (p < json.size() && json[p] != ',' && json[p] != '}' &&
               !std::isspace(static_cast<unsigned char>(json[p]))) ++p;
    }
    return json.substr(start, p - start);
}

bool JsString(const std::string &json, const std::string &key, std::string &out)
{
    const std::string raw = JsonRawValue(json, key);
    if (raw.size() < 2 || raw.front() != '"') return false;
    std::string s = raw.substr(1, raw.size() - 2);
    std::string val;
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) {
            const char n = s[++i];
            if (n == 'n') val += '\n';
            else if (n == 'r') val += '\r';
            else if (n == 't') val += '\t';
            else if (n == 'u' && i + 4 < s.size()) {
                // 只处理 ASCII 范围, 其余忽略
                auto hex = [](char c) { return std::isdigit(static_cast<unsigned char>(c))
                    ? c - '0' : std::tolower(static_cast<unsigned char>(c)) - 'a' + 10; };
                const int code = hex(s[i + 1]) * 4096 + hex(s[i + 2]) * 256 +
                                 hex(s[i + 3]) * 16 + hex(s[i + 4]);
                i += 4;
                if (code < 128) val += static_cast<char>(code);
            } else {
                val += n;
            }
        } else {
            val += s[i];
        }
    }
    out = val;
    return true;
}

bool JsNumber(const std::string &json, const std::string &key, double &out)
{
    const std::string raw = JsonRawValue(json, key);
    if (raw.empty() || raw == "null") return false;
    char *end = nullptr;
    const double v = std::strtod(raw.c_str(), &end);
    if (end == raw.c_str()) return false;
    out = v;
    return true;
}

bool JsBool(const std::string &json, const std::string &key, bool &out)
{
    const std::string raw = JsonRawValue(json, key);
    if (raw == "true") { out = true; return true; }
    if (raw == "false") { out = false; return true; }
    return false;
}

std::string BaseName(const std::string &p)
{
    const size_t s = p.find_last_of('/');
    return s == std::string::npos ? p : p.substr(s + 1);
}

std::string TimeText(time_t t, const char *fmt = "%Y-%m-%d %H:%M:%S")
{
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[64];
    std::strftime(buf, sizeof(buf), fmt, &tm);
    return buf;
}

// ───────────────────────── 进程身份 ─────────────────────────

const std::string &BootId()
{
    static const std::string id = Trim(ReadFile("/proc/sys/kernel/random/boot_id"));
    return id;
}

struct Ident
{
    bool ok = false;
    int pid = -1;
    std::string ticks, boot;
};

Ident Identify(int pid)
{
    Ident id;
    if (pid <= 0) return id;
    std::ifstream f("/proc/" + std::to_string(pid) + "/stat");
    std::string line;
    if (!std::getline(f, line)) return id;
    const size_t r = line.rfind(')');
    if (r == std::string::npos) return id;
    std::istringstream is(line.substr(r + 2));
    std::vector<std::string> fields;
    std::string v;
    while (is >> v) fields.push_back(v);
    if (fields.size() < 20 || fields[0] == "Z") return id;
    id.ok = true;
    id.pid = pid;
    id.ticks = fields[19];
    id.boot = BootId();
    return id;
}

struct ProcEntry
{
    int pid = 0;
    int pgid = 0;
    char state = '?';
    std::string exe;
    std::string exe2;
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
            const size_t r = line.rfind(')');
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

std::vector<std::string> CmdlineOf(int pid)
{
    std::ifstream f("/proc/" + std::to_string(pid) + "/cmdline", std::ios::binary);
    std::string cmd((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<std::string> argv;
    size_t p = 0;
    while (p < cmd.size()) {
        size_t z = cmd.find('\0', p);
        if (z == std::string::npos) z = cmd.size();
        if (z > p) argv.push_back(cmd.substr(p, z - p));
        p = z + 1;
    }
    return argv;
}

bool GroupAlive(int pgid)
{
    if (pgid <= 0) return false;
    for (const auto &e : SnapshotProcs()) {
        if (e.pgid == pgid && e.state != 'Z') return true;
    }
    return false;
}

bool ProcessRunning(const std::string &name)
{
    for (const auto &e : SnapshotProcs()) {
        if (e.exe == name || e.exe2 == name) return true;
    }
    return false;
}

bool PortOpen(int port)
{
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    timeval tv{0, 200 * 1000};
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const bool ok = ::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0;
    ::close(fd);
    return ok;
}

// 关闭 3.. 的全部 fd, 避免子进程继承 8088 监听端口。
void CloseExtraFds()
{
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 34))
    ::close_range(3, ~0U, 0);
#else
    long maxfd = ::sysconf(_SC_OPEN_MAX);
    if (maxfd < 0 || maxfd > 65536) maxfd = 65536;
    for (int i = 3; i < maxfd; ++i) ::close(i);
#endif
}

bool Spawn(const std::vector<std::string> &argv, const std::string &log_path,
           const std::vector<std::string> &extra_env, int *pid_out)
{
    const std::string home = Home();
    Mkdirs(log_path.substr(0, log_path.find_last_of('/')));
    int fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return false;

    std::vector<std::string> envs;
    for (char **e = environ; e && *e; ++e) {
        if (std::strncmp(*e, "ROBODOG_SAFETY_SNAPSHOT=", 24) == 0) continue;
        envs.emplace_back(*e);
    }
    for (const auto &kv : extra_env) envs.push_back(kv);
    std::vector<char *> envp;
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
        CloseExtraFds();
        ::chdir(home.c_str());
        std::vector<char *> cargv;
        for (auto &a : argv) cargv.push_back(const_cast<char *>(a.c_str()));
        cargv.push_back(nullptr);
        ::execv(cargv[0], cargv.data());
        ::_exit(127);
    }
    ::close(fd);
    if (pid < 0) return false;
    if (pid_out) *pid_out = pid;
    return true;
}

// 同步执行命令, 输出写入临时文件后读回。用于 curl 上传与避障快照。
int RunCapture(const std::vector<std::string> &argv, std::string *out,
               const std::vector<std::string> &extra_env, int timeout_ms)
{
    std::string tmp = "/tmp/jxg-run-" + std::to_string(::getpid()) + "-" +
                      std::to_string(NowSec() * 1000);
    int fd = ::open(tmp.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) return -1;
    std::vector<std::string> envs;
    for (char **e = environ; e && *e; ++e) envs.emplace_back(*e);
    for (const auto &kv : extra_env) envs.push_back(kv);
    std::vector<char *> envp;
    for (auto &s : envs) envp.push_back(const_cast<char *>(s.c_str()));
    envp.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid == 0) {
        ::dup2(fd, STDOUT_FILENO);
        ::dup2(fd, STDERR_FILENO);
        if (fd > 2) ::close(fd);
        int devnull = ::open("/dev/null", O_RDONLY);
        if (devnull >= 0) { ::dup2(devnull, STDIN_FILENO); if (devnull > 2) ::close(devnull); }
        std::vector<char *> cargv;
        for (auto &a : argv) cargv.push_back(const_cast<char *>(a.c_str()));
        cargv.push_back(nullptr);
        ::execv(cargv[0], cargv.data());
        ::_exit(127);
    }
    if (pid < 0) { ::close(fd); ::unlink(tmp.c_str()); return -1; }

    int status = 0;
    const double deadline = NowSec() + timeout_ms / 1000.0;
    while (true) {
        const pid_t r = ::waitpid(pid, &status, WNOHANG);
        if (r == pid) break;
        if (r < 0 && errno != EINTR) break;
        if (NowSec() > deadline) {
            ::kill(pid, SIGKILL);
            ::waitpid(pid, &status, 0);
            status = -1;
            break;
        }
        ::usleep(50 * 1000);
    }
    if (out) {
        ::lseek(fd, 0, SEEK_SET);
        char buf[8192];
        ssize_t n;
        while ((n = ::read(fd, buf, sizeof(buf))) > 0) out->append(buf, static_cast<size_t>(n));
    }
    ::close(fd);
    ::unlink(tmp.c_str());
    if (status == -1) return -1;
    if (WIFEXITED(status)) return WEXITSTATUS(status);
    return -1;
}

std::string JsonErr(int status, const std::string &msg, Response *out)
{
    out->status = status;
    out->content_type = "application/json; charset=utf-8";
    out->body = "{\"ok\":false,\"error\":\"" + JsonEscape(msg) + "\"}";
    return out->body;
}

std::string LogJson(const std::string &log_path, size_t offset)
{
    struct stat st{};
    const size_t size = (::stat(log_path.c_str(), &st) == 0) ? static_cast<size_t>(st.st_size) : 0;
    if (offset > size) offset = 0;
    const size_t want = std::min<size_t>(64 * 1024, size - offset);
    std::string text(want, '\0');
    if (want) {
        std::ifstream f(log_path, std::ios::binary);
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
       << "\",\"offset\":" << (offset + text.size()) << ",\"size\":" << size << "}";
    return os.str();
}

// ───────────────────────── 建图录制 ─────────────────────────

// 领域辅助进程转发(定义见文件后半段)
bool DomainRelay(const std::string &method, const std::string &path,
                 const std::string &query,
                 const std::map<std::string, std::string> &headers,
                 const std::string &body, Response *out, int timeout_ms);

class RecordSupervisor
{
public:
    RecordSupervisor()
    {
        home_ = Home();
        directory_ = home_ + "/.local/state/jxg-slam-record";
        Mkdirs(directory_);
        meta_path_ = directory_ + "/session.json";
        script_ = jxg_paths::Scripts() + "/geometry_save.py";
    }

    std::string StateJson()
    {
        std::lock_guard<std::mutex> g(mu_);
        return StateLocked();
    }

    bool Start(std::string *body, int *status)
    {
        std::lock_guard<std::mutex> g(mu_);
        const std::string st = StateLocked();
        std::string state;
        JsString(st, "state", state);
        if (state == "starting" || state == "recording" || state == "saving") {
            *status = 409;
            *body = ErrBody("已有录制或保存正在进行");
            return false;
        }
        for (const auto &e : SnapshotProcs()) {
            const auto argv = CmdlineOf(e.pid);
            for (const auto &a : argv) {
                if (a == script_) {
                    *status = 409;
                    *body = ErrBody("已有其他几何保存进程运行，请先结束该录制");
                    return false;
                }
            }
        }
        if (!ProcessRunning("pointlio_mapping") && !ProcessRunning("fastlivo_mapping")) {
            *status = 409;
            *body = ErrBody("请先在调试页启动 SLAM 导航");
            return false;
        }

        const time_t now = std::time(nullptr);
        const std::string session = "pointlio_5cm_" + TimeText(now, "%Y%m%d_%H%M%S_") + Hex8();
        const std::string root = home_ + "/lidar_maps/" + session;
        const std::string status_path = directory_ + "/" + session + ".json";
        const std::string log_path = directory_ + "/" + session + ".log";

        std::ostringstream meta;
        meta << "{\"session\":\"" << session << "\",\"root\":\"" << JsonEscape(root)
             << "\",\"status_path\":\"" << JsonEscape(status_path)
             << "\",\"log_path\":\"" << JsonEscape(log_path)
             << "\",\"started_at\":" << std::fixed << std::setprecision(3) << NowSec()
             << ",\"stopping\":false}";
        if (!WriteFileAtomic(meta_path_, meta.str())) {
            *status = 500;
            *body = ErrBody("无法写入录制元信息");
            return false;
        }

        const std::string command =
            "env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 "
            "LD_LIBRARY_PATH=\"$HOME/micromamba/envs/ros/lib:${LD_LIBRARY_PATH:-}\" "
            "nice -n 10 python " + script_ + " --session-root " + root +
            " --status-file " + status_path;
        int pid = -1;
        if (!Spawn({jxg_paths::Scripts() + "/rosrun.sh", command}, log_path, {}, &pid)) {
            *status = 500;
            *body = ErrBody("录制进程创建失败");
            return false;
        }
        const Ident id = Identify(pid);
        if (!id.ok) {
            ::killpg(pid, SIGINT);
            *status = 409;
            *body = ErrBody("录制进程启动后立即退出，请查看录制日志");
            return false;
        }
        std::ostringstream wrap;
        wrap << "\"wrapper\":{\"pid\":" << pid << ",\"ticks\":\"" << id.ticks
             << "\",\"boot\":\"" << id.boot << "\"}";
        std::string m = meta.str();
        m.insert(m.size() - 1, "," + wrap.str());
        WriteFileAtomic(meta_path_, m);
        *status = 200;
        *body = StateLocked();
        return true;
    }

    bool Stop(std::string *body, int *status)
    {
        std::lock_guard<std::mutex> g(mu_);
        const std::string st = StateLocked();
        std::string state;
        JsString(st, "state", state);
        if (state == "saving") { *status = 200; *body = st; return true; }
        if (state != "starting" && state != "recording") {
            *status = 409;
            *body = ErrBody("当前没有可结束的录制");
            return false;
        }
        const std::string meta = ReadFile(meta_path_);
        std::string status_path;
        JsString(meta, "status_path", status_path);
        const std::string status_json = ReadFile(status_path);
        if (!Owns(meta, status_json)) {
            *status = 409;
            *body = ErrBody("录制正在初始化，请稍后点击结束");
            return false;
        }
        double pidv = 0;
        JsNumber(status_json, "pid", pidv);
        const int pid = static_cast<int>(pidv);
        const Ident before = Identify(pid);
        if (!Owns(meta, status_json) || !before.ok) {
            *status = 409;
            *body = ErrBody("录制进程身份已改变，拒绝发送信号");
            return false;
        }
        ::kill(pid, SIGINT);
        std::string updated = meta;
        // 简单字段替换: "stopping":false -> true, 并补 stopped_at
        const size_t sp = updated.find("\"stopping\":false");
        if (sp != std::string::npos) updated.replace(sp, 16, "\"stopping\":true");
        if (updated.back() == '}') {
            std::ostringstream ts;
            ts << ",\"stopped_at\":" << std::fixed << std::setprecision(3) << NowSec();
            updated.insert(updated.size() - 1, ts.str());
        }
        WriteFileAtomic(meta_path_, updated);
        *status = 200;
        *body = StateLocked();
        return true;
    }

    // ros 关闭流程: 结束录制并等待地图落盘
    bool StopAndWait(std::string *err)
    {
        std::string st = StateJson();
        std::string state;
        JsString(st, "state", state);
        if (state != "starting" && state != "recording" && state != "saving") return true;
        if (state != "saving") {
            std::string body;
            int status = 0;
            if (!Stop(&body, &status)) {
                if (err) *err = "地图保存失败：无法结束录制";
                return false;
            }
        }
        const double deadline = NowSec() + 240;
        while (NowSec() < deadline) {
            st = StateJson();
            JsString(st, "state", state);
            if (state == "saved" || state == "empty") return true;
            if (state == "failed") {
                std::string e;
                JsString(st, "error", e);
                if (err) *err = "地图保存失败：" + (e.empty() ? "请检查录制日志" : e);
                return false;
            }
            ::usleep(250 * 1000);
        }
        if (err) *err = "等待地图保存超时；保留 SLAM 与 ROS，请检查录制状态";
        return false;
    }

private:
    std::mutex mu_;
    std::string home_, directory_, meta_path_, script_;

    static std::string ErrBody(const std::string &msg)
    {
        return "{\"ok\":false,\"error\":\"" + JsonEscape(msg) + "\"}";
    }

    static std::string Hex8()
    {
        static std::mutex m;
        static unsigned long long counter = 0;
        std::lock_guard<std::mutex> g(m);
        static const char *hex = "0123456789abcdef";
        unsigned long long v = static_cast<unsigned long long>(NowSec() * 1000000) + (++counter);
        std::string out(8, '0');
        for (int i = 7; i >= 0; --i) { out[i] = hex[v & 0xF]; v >>= 4; }
        return out;
    }

    bool Owns(const std::string &meta, const std::string &status) const
    {
        if (meta.empty() || status.empty()) return false;
        std::string ticks, boot;
        JsString(status, "ticks", ticks);
        JsString(status, "boot", boot);
        double pidv = 0;
        if (!JsNumber(status, "pid", pidv)) return false;
        const Ident id = Identify(static_cast<int>(pidv));
        if (!id.ok || id.ticks != ticks || id.boot != boot) return false;
        std::string root;
        JsString(meta, "root", root);
        bool found = false;
        for (const auto &a : CmdlineOf(id.pid)) {
            if (a == script_) found = true;
            if (!root.empty() && a == root) found = true;
        }
        return found;
    }

    std::string StateLocked() const
    {
        const std::string meta = ReadFile(meta_path_);
        if (meta.empty()) return "{\"ok\":true,\"state\":\"idle\"}";
        std::string status_path, session, started_at, log_path;
        JsString(meta, "status_path", status_path);
        JsString(meta, "session", session);
        JsString(meta, "started_at", started_at);
        JsString(meta, "log_path", log_path);
        const std::string status = ReadFile(status_path);

        std::ostringstream out;
        out << "{\"ok\":true,\"session\":\"" << JsonEscape(session)
            << "\",\"started_at\":" << (started_at.empty() ? "null" : "\"" + JsonEscape(started_at) + "\"")
            << ",\"log_path\":\"" << JsonEscape(log_path) << "\"";
        if (!status.empty()) {
            std::string inner = status;
            if (!inner.empty() && inner.front() == '{') inner.erase(0, 1);
            if (!inner.empty() && inner.back() == '}') inner.pop_back();
            if (!Trim(inner).empty()) out << "," << inner;
        }

        std::string state;
        JsString(status, "state", state);
        if (state == "saved" || state == "empty" || state == "failed") {
            out << "}";
            return out.str();
        }
        if (Owns(meta, status)) {
            bool stopping = false;
            JsBool(meta, "stopping", stopping);
            if (stopping) state = "saving";
            if (state.empty()) state = "starting";
            double started = 0, stopped = 0;
            JsNumber(meta, "started_at", started);
            if (!JsNumber(meta, "stopped_at", stopped)) stopped = NowSec();
            out << ",\"state\":\"" << state << "\",\"elapsed_s\":"
                << std::max(0.0, stopped - started) << "}";
            return out.str();
        }
        double started = 0;
        JsNumber(meta, "started_at", started);
        std::string wrap_ticks, wrap_boot;
        const std::string wrapper = JsonRawValue(meta, "wrapper");
        JsString(wrapper, "ticks", wrap_ticks);
        JsString(wrapper, "boot", wrap_boot);
        double wrap_pid = 0;
        JsNumber(wrapper, "pid", wrap_pid);
        const Ident wid = Identify(static_cast<int>(wrap_pid));
        if (status.empty() && wid.ok && wid.ticks == wrap_ticks && wid.boot == wrap_boot &&
            NowSec() - started < 40) {
            out << ",\"state\":\"starting\"}";
            return out.str();
        }
        out << ",\"state\":\"failed\",\"error\":\"录制进程已退出或身份不匹配；请查看录制日志\"}";
        return out.str();
    }
};

// ───────────────────────── ros / dog 生命周期 ─────────────────────────

class DebugSupervisor
{
public:
    struct Target
    {
        std::string key, label;
        std::vector<std::string> argv;
        std::vector<std::string> executables;
    };

    DebugSupervisor()
    {
        home_ = Home();
        targets_ = {
            {"ros", "ROS 通信 · rosbridge + rosapi",
             {jxg_paths::Scripts() + "/rosrun.sh", "ros2 launch core_2026 ros_web.launch.py"},
             {"rosbridge_websocket", "rosbridge_websocket.py", "rosapi_node"}},
            {"dog", "dog_node · 网页驱动",
             {jxg_paths::Scripts() + "/rosrun.sh",
              "bash \"" + jxg_paths::Scripts() + "/dog_node_run.sh\""},
             {"dog_node"}},
        };
        shutdown_path_ = home_ + "/logs/ros-shutdown.json";
        Mkdirs(home_ + "/logs");
        std::string saved = ReadFile(shutdown_path_);
        bool active = false;
        if (JsBool(saved, "active", active) && active) {
            shutdown_json_ = "{\"active\":false,\"phase\":\"interrupted\","
                             "\"error\":\"Web 服务重启，关闭流程已中断；请核对状态后重试\"}";
            WriteFileAtomic(shutdown_path_, shutdown_json_);
        } else {
            shutdown_json_ = "{\"active\":false,\"phase\":\"idle\",\"error\":\"\"}";
        }
    }

    const Target &Get(const std::string &key) const { return targets_[0].key == key ? targets_[0] : targets_[1]; }

    bool Start(const std::string &key, std::string *body, int *status)
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        {
            bool active = false;
            if (JsBool(shutdown_json_, "active", active) && active) {
                *status = 409;
                *body = ErrBody("正在关闭 ROS，请等待整个关闭流程结束");
                return false;
            }
        }
        if (key != "ros" && key != "dog") {
            *status = 400; *body = ErrBody("未知启动目标"); return false;
        }
        State s = StateOf(key);
        if (s.running) {
            if (key == "ros" && s.source == "page") {
                *status = 200;
                *body = "{\"ok\":true,\"already_running\":true," + StateFields(key, s) + "}";
                return true;
            }
            *status = 409;
            *body = ErrBody("目标已在运行；手工启动的进程请在原终端管理");
            return false;
        }
        if (key != "ros") {
            State ros = StateOf("ros");
            if (!ros.ready) {
                *status = 409;
                *body = ErrBody("请先在左侧启动 ROS，等待通信就绪");
                return false;
            }
        }
        std::vector<std::string> envs;
        if (key == "dog") {
            std::string snap, err;
            if (!PrepareSnapshot(&snap, &err)) {
                *status = 409;
                *body = ErrBody("避障启动配置: " + (err.empty() ? "无法生成启动快照" : err));
                return false;
            }
            envs.push_back("ROBODOG_SAFETY_SNAPSHOT=" + snap);
        }
        const std::string log_path = home_ + "/logs/" + key + ".log";
        const std::string pid_path = home_ + "/logs/" + key + ".pid";
        {
            std::ofstream f(log_path, std::ios::trunc);
            if (!f) { *status = 500; *body = ErrBody("无法创建日志文件"); return false; }
            f << "=== " << Get(key).label << " · 网页启动 · " << TimeText(std::time(nullptr)) << " ===\n";
        }
        int pid = -1;
        if (!Spawn(Get(key).argv, log_path, envs, &pid)) {
            *status = 500; *body = ErrBody("进程创建失败"); return false;
        }
        const Ident id = Identify(pid);
        if (!id.ok) {
            ::killpg(pid, SIGINT);
            *status = 409; *body = ErrBody("进程启动后立即退出，请查看日志"); return false;
        }
        std::ostringstream rec;
        rec << "{\"pid\":" << pid << ",\"identity\":{\"pid\":" << pid << ",\"ticks\":\""
            << id.ticks << "\",\"boot\":\"" << id.boot << "\"},\"members\":[],"
            << "\"started_at\":\"" << TimeText(std::time(nullptr)) << "\","
            << "\"started_epoch\":" << std::fixed << std::setprecision(3) << NowSec()
            << ",\"reconstruction\":false,\"slam_mapping\":false}";
        WriteFileAtomic(pid_path, rec.str());
        errors_.erase(key);
        *status = 200;
        *body = "{\"ok\":true,\"target\":\"" + key + "\"," + rec.str().substr(1);
        return true;
    }

    bool Stop(const std::string &key, std::string *body, int *status)
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        if (key != "ros" && key != "dog") {
            *status = 400; *body = ErrBody("未知停止目标"); return false;
        }
        State s = StateOf(key);
        if (!s.running) { *status = 200; *body = "{\"ok\":true,\"stopping\":false}"; return true; }
        if (s.source != "page") {
            *status = 409;
            *body = ErrBody(Get(key).label + " 由外部启动或身份不可确认，请在原终端停止；保留 ROS 通信");
            return false;
        }
        if (key == "ros") {
            bool active = false;
            if (JsBool(shutdown_json_, "active", active) && active) {
                *status = 200;
                *body = "{\"ok\":true,\"stopping\":true,\"shutdown\":" + shutdown_json_ + "}";
                return true;
            }
            SetShutdown("queued", true, "");
            std::thread([this] { ShutdownThread(); }).detach();
            *status = 200;
            *body = "{\"ok\":true,\"stopping\":true,\"shutdown\":" + shutdown_json_ + "}";
            return true;
        }
        stopping_.insert(key);
        std::thread([this, key] {
            std::string err;
            StopSync(key, &err);
            std::lock_guard<std::recursive_mutex> g(mu_);
            stopping_.erase(key);
            if (!err.empty()) errors_[key] = err;
        }).detach();
        *status = 200;
        *body = "{\"ok\":true,\"stopping\":true}";
        return true;
    }

    std::string MergedStateJson()
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        std::string slam = slam_state_ ? slam_state_() : std::string("{\"running\":false,\"ready\":false,"
            "\"source\":null,\"pid\":null,\"started_at\":\"\",\"stopping\":false,\"phase\":\"stopped\","
            "\"error\":\"\",\"log_size\":0,\"reconstruction\":false,\"slam_mapping\":false,"
            "\"label\":\"SLAM · Point-LIO 导航 / 可选彩色重建\"}");
        std::ostringstream os;
        os << "{\"ok\":true,\"targets\":{";
        for (size_t i = 0; i < targets_.size(); ++i) {
            if (i) os << ",";
            os << "\"" << targets_[i].key << "\":{" << StateFields(targets_[i].key, StateOf(targets_[i].key)) << "}";
        }
        os << ",\"slam\":" << slam << "},\"shutdown\":" << shutdown_json_
           << ",\"slam_restart\":{\"active\":false,\"phase\":\"idle\",\"error\":\"\"}}";
        return os.str();
    }

    std::string LogJson(const std::string &key, size_t offset)
    {
        return ::LogJson(home_ + "/logs/" + key + ".log", offset);
    }

    // 看门狗一步: 0=无需动作, 1=已拉起, -1=拉起失败
    int WatchdogStep(std::string *what)
    {
        std::lock_guard<std::recursive_mutex> g(mu_);
        bool closing = false;
        if (JsBool(shutdown_json_, "active", closing) && closing) return 0;
        const State dog = StateOf("dog");
        if (dog.running || dog.stopping) return 0;
        const State ros = StateOf("ros");
        std::string body;
        int status = 0;
        if (!ros.ready) {
            Start("ros", &body, &status);
            if (what) *what = "ros";
        } else {
            Start("dog", &body, &status);
            if (what) *what = "dog";
        }
        return (status >= 200 && status < 300) ? 1 : -1;
    }

    void SetSlamHooks(std::function<std::string()> state, std::function<bool(std::string *)> stop)
    {
        slam_state_ = std::move(state);
        slam_stop_ = std::move(stop);
    }

private:
    struct State
    {
        bool running = false, ready = false, stopping = false;
        std::string source, error, started_at;
        int pid = -1;
        size_t log_size = 0;
    };

    std::recursive_mutex mu_;
    std::string home_, shutdown_path_, shutdown_json_;
    std::vector<Target> targets_;
    std::set<std::string> stopping_;
    std::map<std::string, std::string> errors_;
    std::function<std::string()> slam_state_;
    std::function<bool(std::string *)> slam_stop_;

    static std::string ErrBody(const std::string &msg)
    {
        return "{\"ok\":false,\"error\":\"" + JsonEscape(msg) + "\"}";
    }

    bool PrepareSnapshot(std::string *snapshot, std::string *err);

    void SetShutdown(const std::string &phase, bool active, const std::string &error)
    {
        std::ostringstream os;
        os << "{\"active\":" << (active ? "true" : "false") << ",\"phase\":\"" << phase
           << "\",\"error\":\"" << JsonEscape(error) << "\"}";
        shutdown_json_ = os.str();
        WriteFileAtomic(shutdown_path_, shutdown_json_);
    }

    State StateOf(const std::string &key)
    {
        const std::string pid_path = home_ + "/logs/" + key + ".pid";
        const std::string log_path = home_ + "/logs/" + key + ".log";
        const std::string record = ReadFile(pid_path);
        const auto procs = SnapshotProcs();
        const std::string &exe = (key == "ros") ? std::string("rosbridge_websocket") : std::string("dog_node");
        std::vector<std::string> names = (key == "ros")
            ? std::vector<std::string>{"rosbridge_websocket", "rosbridge_websocket.py", "rosapi_node"}
            : std::vector<std::string>{"dog_node"};

        double rec_pid_v = 0;
        int rec_pid = JsNumber(record, "pid", rec_pid_v) ? static_cast<int>(rec_pid_v) : -1;
        std::string ticks, boot;
        JsString(record, "ticks", ticks);
        JsString(record, "boot", boot);
        const Ident id = Identify(rec_pid);
        bool owned = id.ok && id.ticks == ticks && id.boot == boot;
        if (!id.ok && rec_pid > 0) {
            int st = 0;
            ::waitpid(rec_pid, &st, WNOHANG);
        }

        bool unknown_group = false;
        if (owned) {
            bool member = false;
            for (const auto &p : procs) if (p.pgid == rec_pid && p.state != 'Z') member = true;
            if (!member) owned = false;
        }

        int external_pid = -1;
        for (const auto &p : procs) {
            if (p.state == 'Z') continue;
            bool match = false;
            for (const auto &n : names) if (p.exe == n || p.exe2 == n) match = true;
            if (!match) continue;
            if (owned && p.pgid == rec_pid) continue;
            external_pid = p.pid;
            break;
        }
        (void)exe;

        State s;
        s.running = owned || external_pid > 0;
        s.source = owned ? "page" : external_pid > 0 ? "external" : "";
        s.pid = owned ? rec_pid : external_pid;
        JsString(record, "started_at", s.started_at);
        s.stopping = stopping_.count(key) > 0;
        auto it = errors_.find(key);
        s.error = it == errors_.end() ? "" : it->second;
        if (key == "ros") {
            s.ready = owned && external_pid < 0 && PortOpen(9090);
            double started = 0;
            if (owned && !s.ready && JsNumber(record, "started_epoch", started) &&
                NowSec() - started > 30)
                s.error = "ROS 进程存在但通信端口未就绪，请查看 ROS 日志";
        } else {
            s.ready = s.running;
        }
        if (!s.running && !ticks.empty()) {
            bool stopped = false;
            JsBool(record, "stopped", stopped);
            if (!stopped && s.error.empty()) s.error = "进程已退出，请查看日志";
        }
        struct stat stt{};
        s.log_size = ::stat(log_path.c_str(), &stt) == 0 ? static_cast<size_t>(stt.st_size) : 0;
        return s;
    }

    std::string StateFields(const std::string &key, const State &s)
    {
        const std::string record = ReadFile(home_ + "/logs/" + key + ".pid");
        bool recon = false, mapping = false;
        JsBool(record, "reconstruction", recon);
        JsBool(record, "slam_mapping", mapping);
        const char *phase = s.stopping ? "stopping" : s.source == "external" ? "external"
            : s.ready ? "ready" : !s.error.empty() ? "failed" : s.running ? "starting" : "stopped";
        std::ostringstream os;
        os << "\"running\":" << (s.running ? "true" : "false")
           << ",\"ready\":" << (s.ready ? "true" : "false") << ",\"source\":";
        if (s.source.empty()) os << "null"; else os << "\"" << s.source << "\"";
        os << ",\"pid\":" << (s.pid > 0 ? std::to_string(s.pid) : std::string("null"))
           << ",\"started_at\":" << (s.started_at.empty() ? "null" : "\"" + JsonEscape(s.started_at) + "\"")
           << ",\"stopping\":" << (s.stopping ? "true" : "false")
           << ",\"phase\":\"" << phase << "\""
           << ",\"error\":\"" << JsonEscape(s.error) << "\""
           << ",\"log_size\":" << s.log_size
           << ",\"reconstruction\":" << (recon ? "true" : "false")
           << ",\"slam_mapping\":" << (mapping ? "true" : "false")
           << ",\"label\":\"" << JsonEscape(key == "ros" ? targets_[0].label : targets_[1].label) << "\"";
        return os.str();
    }

    bool StopSync(const std::string &key, std::string *err)
    {
        const std::string pid_path = home_ + "/logs/" + key + ".pid";
        std::string record = ReadFile(pid_path);
        double pidv = 0;
        if (!JsNumber(record, "pid", pidv)) return true;
        const int pgid = static_cast<int>(pidv);
        std::string ticks, boot;
        JsString(record, "ticks", ticks);
        JsString(record, "boot", boot);
        const Ident id = Identify(pgid);
        if (!id.ok) {
            bool stopped = true;
            std::string updated = record;
            const size_t p = updated.find("\"stopped\"");
            if (p == std::string::npos && updated.back() == '}')
                updated.insert(updated.size() - 1, ",\"stopped\":true");
            WriteFileAtomic(pid_path, updated);
            (void)stopped;
            return true;
        }
        if (id.ticks != ticks || id.boot != boot) {
            if (err) *err = "进程身份已变化，拒绝向旧进程组发送信号";
            return false;
        }
        ::killpg(pgid, SIGINT);
        const double deadline = NowSec() + 15;
        bool forced = false;
        while (GroupAlive(pgid)) {
            if (NowSec() >= deadline) {
                if (forced) {
                    if (err) *err = "强制停止后仍有残留进程；保留 ROS 通信";
                    return false;
                }
                ::killpg(pgid, SIGKILL);
                forced = true;
                break;
            }
            ::usleep(200 * 1000);
        }
        int stt = 0;
        ::waitpid(pgid, &stt, WNOHANG);
        std::string updated = record;
        if (updated.back() == '}') updated.insert(updated.size() - 1, ",\"stopped\":true");
        WriteFileAtomic(pid_path, updated);
        if (forced && err) *err = key + " 停止超时，已强制结束；不能确认正常收尾/地图保存，请检查日志";
        return true;
    }

    void ShutdownThread()
    {
        std::string err;
        SetShutdown("stopping_dog", true, "");
        if (!StopSync("dog", &err) && err.empty()) err = "dog_node 停止失败";
        if (err.empty()) {
            SetShutdown("saving_map", true, "");
            if (!record_->StopAndWait(&err)) { /* err 已填 */ }
        }
        if (err.empty()) {
            SetShutdown("stopping_slam", true, "");
            std::string body;
            bool ok = !slam_stop_ || slam_stop_(&body);
            if (!ok) {
                std::string e;
                JsString(body, "error", e);
                err = "SLAM 停止失败：" + (e.empty() ? body : e);
            } else {
                const double deadline = NowSec() + 180;
                while (NowSec() < deadline) {
                    const std::string st = slam_state_ ? slam_state_() : "";
                    bool running = false;
                    JsBool(st, "running", running);
                    if (!running) break;
                    ::usleep(300 * 1000);
                }
            }
        }
        if (err.empty()) {
            SetShutdown("stopping_ros", true, "");
            if (!StopSync("ros", &err)) { /* err 已填 */ }
        }
        SetShutdown(err.empty() ? "complete" : "failed", false, err);
    }

public:
    void SetRecord(RecordSupervisor *rec) { record_ = rec; }

private:
    RecordSupervisor *record_ = nullptr;
};

bool DebugSupervisor::PrepareSnapshot(std::string *snapshot, std::string *err)
{
    // 通过领域辅助进程调用 core_2026 的 safety_config.freeze()
    Response r;
    std::map<std::string, std::string> hdr;
    hdr["content-type"] = "application/json";
    if (!DomainRelay("POST", "/internal/prepare", "key=dog", hdr, "{}", &r, 15000)) {
        if (err) *err = "避障配置辅助进程不可用";
        return false;
    }
    std::string snap;
    if (r.status != 200 || !JsString(r.body, "snapshot", snap) || snap.empty()) {
        JsString(r.body, "error", *err);
        return false;
    }
    *snapshot = snap;
    return true;
}

// ───────────────────────── 领域辅助进程(Unix socket) ─────────────────────────

std::string DomainSocketPath()
{
    const char *p = std::getenv("JXG_DOMAIN_SOCK");
    if (p && *p) return p;
    return Home() + "/.local/state/jxg-web/domain.sock";
}

std::mutex g_helper_mu;
pid_t g_helper_pid = -1;

bool HelperAlive()
{
    if (g_helper_pid <= 0) return false;
    const Ident id = Identify(g_helper_pid);
    if (!id.ok) return false;
    struct stat st{};
    return ::stat(DomainSocketPath().c_str(), &st) == 0;
}

bool StartHelperProcess()
{
    Mkdirs(Home() + "/.local/state/jxg-web");
    const std::string script = jxg_paths::Scripts() + "/domain_helper.py";
    if (::access(script.c_str(), R_OK) != 0) return false;

    // web_server 重启后旧辅助进程会因 setsid 存活下来; 两个 Scheduler 同时
    // tick 会重复下发定时任务, 所以先清掉所有旧实例再启动。
    for (const auto &e : SnapshotProcs()) {
        if (e.state == 'Z') continue;
        const auto argv = CmdlineOf(e.pid);
        bool is_helper = false;
        for (const auto &a : argv) {
            if (a == script) { is_helper = true; break; }
        }
        if (is_helper) ::kill(e.pid, SIGTERM);
    }
    for (int i = 0; i < 20; ++i) {
        bool alive = false;
        for (const auto &e : SnapshotProcs()) {
            if (e.state == 'Z') continue;
            const auto argv = CmdlineOf(e.pid);
            for (const auto &a : argv) {
                if (a == script) { alive = true; break; }
            }
            if (alive) break;
        }
        if (!alive) break;
        ::usleep(100 * 1000);
    }

    const std::string log = Home() + "/logs/domain-helper.log";
    int pid = -1;
    if (!Spawn({"/usr/bin/python3", script}, log, {"PYTHONUNBUFFERED=1"}, &pid)) return false;
    g_helper_pid = pid;
    const double deadline = NowSec() + 5;
    while (NowSec() < deadline) {
        struct stat st{};
        if (::stat(DomainSocketPath().c_str(), &st) == 0) return true;
        if (!Identify(pid).ok) return false;
        ::usleep(100 * 1000);
    }
    return false;
}

bool EnsureHelper()
{
    std::lock_guard<std::mutex> g(g_helper_mu);
    if (HelperAlive()) return true;
    return StartHelperProcess();
}

// 返回 false 表示辅助进程不可用(调用方可降级为 503)
bool DomainRelay(const std::string &method, const std::string &path,
                 const std::string &query,
                 const std::map<std::string, std::string> &headers,
                 const std::string &body, Response *out, int timeout_ms)
{
    if (!EnsureHelper()) return false;
    const std::string sock = DomainSocketPath();
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return false;
    timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", sock.c_str());
    if (::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return false;
    }
    std::string req = method + " " + path + (query.empty() ? "" : "?" + query) +
                      " HTTP/1.0\r\nHost: 127.0.0.1\r\nConnection: close\r\n";
    auto it = headers.find("content-type");
    if (it != headers.end()) req += "Content-Type: " + it->second + "\r\n";
    if (method == "POST" || method == "PUT" || method == "DELETE")
        req += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    req += "\r\n" + body;

    size_t off = 0;
    while (off < req.size()) {
        const ssize_t n = ::send(fd, req.data() + off, req.size() - off, MSG_NOSIGNAL);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
        if (n < 0 && errno == EINTR) continue;
        ::close(fd);
        return false;
    }
    std::string raw;
    char buf[16384];
    while (raw.size() < 64u * 1024 * 1024) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n > 0) { raw.append(buf, static_cast<size_t>(n)); continue; }
        if (n < 0 && errno == EINTR) continue;
        break;
    }
    ::close(fd);

    const size_t he = raw.find("\r\n\r\n");
    if (he == std::string::npos) return false;
    std::istringstream head(raw.substr(0, he));
    std::string version;
    head >> version >> out->status;
    std::string line;
    std::getline(head, line);  // 消费状态行剩余
    while (std::getline(head, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        std::string k = line.substr(0, colon), v = Trim(line.substr(colon + 1));
        std::string lk = k;
        std::transform(lk.begin(), lk.end(), lk.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lk == "content-type") out->content_type = v;
        else if (lk != "content-length" && lk != "connection" && lk != "date" &&
                 lk != "server" && lk != "cache-control")
            out->headers.emplace_back(k, v);
    }
    out->body = raw.substr(he + 4);
    return true;
}

// ───────────────────────── 地图 API ─────────────────────────

std::string MapsDir() { return Home() + "/lidar_maps"; }

bool SafeMapName(const std::string &raw, std::string *name)
{
    const std::string n = UrlDecode(raw);
    if (n.empty() || n.size() > 128) return false;
    for (char c : n) {
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' || c == '.'))
            return false;
    }
    if (n.size() < 4 || n.compare(n.size() - 4, 4, ".pcd") != 0) return false;
    if (n.find("..") != std::string::npos) return false;
    *name = n;
    return true;
}

std::string ListMapsJson()
{
    const std::string dir = MapsDir();
    struct Item { std::string name; long long size; double mtime; std::string side; };
    std::vector<Item> items;
    DIR *d = ::opendir(dir.c_str());
    if (d) {
        while (struct dirent *de = ::readdir(d)) {
            const std::string name = de->d_name;
            if (name.size() < 4 || name.compare(name.size() - 4, 4, ".pcd") != 0) continue;
            const std::string full = dir + "/" + name;
            struct stat st{};
            if (::stat(full.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
            items.push_back({name, static_cast<long long>(st.st_size),
                             static_cast<double>(st.st_mtime),
                             full.substr(0, full.size() - 4) + ".json"});
        }
        ::closedir(d);
    }
    std::sort(items.begin(), items.end(), [](const Item &a, const Item &b) {
        return a.mtime > b.mtime;
    });
    std::ostringstream os;
    os << "{\"ok\":true,\"dir\":\"" << JsonEscape(dir) << "\",\"maps\":[";
    for (size_t i = 0; i < items.size(); ++i) {
        if (i) os << ",";
        const std::string side = ReadFile(items[i].side);
        auto field = [&](const char *k) -> std::string {
            const std::string v = side.empty() ? "" : JsonRawValue(side, k);
            return v.empty() ? "null" : v;
        };
        os << "{\"name\":\"" << JsonEscape(items[i].name) << "\",\"size\":" << items[i].size
           << ",\"mtime\":" << std::fixed << std::setprecision(3) << items[i].mtime
           << ",\"points\":" << field("points")
           << ",\"frames\":" << field("frames")
           << ",\"elapsed_s\":" << field("elapsed_s")
           << ",\"voxel_size\":" << field("voxel_size")
           << ",\"started_at\":" << field("started_at")
           << ",\"source\":" << field("source")
           << ",\"note\":" << field("note") << "}";
    }
    os << "]}";
    return os.str();
}

bool HandleMaps(const std::string &method, const std::string &path,
                const std::string &query,
                const std::map<std::string, std::string> &headers,
                const std::string &body, Response *out)
{
    std::string sub = path.size() > 10 ? path.substr(10) : "";  // "/api/maps" 之后
    if (!sub.empty() && sub[0] == '/') sub.erase(0, 1);

    if (sub.empty() || sub == "push" || sub == "save") {
        if (sub.empty() && method == "GET") {
            out->status = 200;
            out->body = ListMapsJson();
            return true;
        }
        if (sub == "push" && method == "POST") {
            std::string name;
            if (!SafeMapName(QueryGet(query, "name"), &name)) {
                JsonErr(404, "没有这个地图：" + QueryGet(query, "name"), out);
                return true;
            }
            const std::string file = MapsDir() + "/" + name;
            struct stat st{};
            if (::stat(file.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
                JsonErr(404, "没有这个地图：" + name, out);
                return true;
            }
            std::string url = QueryGet(query, "url");
            if (url.empty()) {
                const char *e = std::getenv("JXG_PLATFORM_URL");
                url = e ? e : "http://127.0.0.1:8080";
            }
            while (!url.empty() && url.back() == '/') url.pop_back();
            std::string token = QueryGet(query, "token");
            if (token.empty()) {
                const char *e = std::getenv("JXG_PLATFORM_TOKEN");
                token = e ? e : "";
            }
            const std::string device = QueryGet(query, "device").substr(0, 128);
            if (url.size() > 512 || token.size() > 256 ||
                token.find('\r') != std::string::npos || token.find('\n') != std::string::npos) {
                JsonErr(400, "平台地址或令牌无效", out);
                return true;
            }
            if (url.rfind("http://", 0) != 0 && url.rfind("https://", 0) != 0) {
                JsonErr(400, "平台地址无效", out);
                return true;
            }
            std::string base = url;
            std::string query_text;
            const size_t q = base.find('?');
            if (q != std::string::npos) { query_text = base.substr(q + 1); base = base.substr(0, q); }
            const std::string target = base + "/api/robot/maps/upload?name=" + UrlEncode(name) +
                                       "&device=" + UrlEncode(device) +
                                       (query_text.empty() ? "" : "&" + query_text);
            std::string text;
            const int rc = RunCapture({"/usr/bin/curl", "-sS", "--max-time", "180",
                                       "-X", "POST",
                                       "-H", "X-Robot-Token: " + token,
                                       "-H", "Content-Type: application/octet-stream",
                                       "--data-binary", "@" + file,
                                       "-w", "\n%{http_code}", target},
                                      &text, {}, 185000);
            if (rc != 0) {
                JsonErr(502, "无法连接平台，检查地址/网络（curl " + std::to_string(rc) + "）", out);
                return true;
            }
            int http = 0;
            const size_t nl = text.find_last_of('\n');
            if (nl != std::string::npos) {
                http = std::atoi(text.c_str() + nl + 1);
                text.resize(nl);
            }
            text = Trim(text);
            if (http < 200 || http >= 300) {
                std::string msg;
                if (!JsString(text, "error", msg)) msg = "平台 HTTP " + std::to_string(http);
                JsonErr(http >= 400 && http < 600 ? http : 502, msg, out);
                return true;
            }
            std::string inner = Trim(text);
            if (!inner.empty() && inner.front() == '{') inner.erase(0, 1);
            if (!inner.empty() && inner.back() == '}') inner.pop_back();
            out->status = 200;
            out->body = "{\"ok\":true,\"name\":\"" + JsonEscape(name) + "\",\"size\":" +
                        std::to_string(static_cast<long long>(st.st_size)) +
                        (Trim(inner).empty() ? "" : "," + inner) + "}";
            return true;
        }
        if (sub == "save" && method == "POST") {
            int points = std::atoi(QueryGet(query, "points").c_str());
            if (points <= 0 || points > 2000000) {
                JsonErr(400, "点数不合理：" + std::to_string(points) + "（上限 2000000）", out);
                return true;
            }
            const size_t want = static_cast<size_t>(points) * 20;
            size_t got = 0;
            auto it = headers.find("content-length");
            if (it != headers.end()) got = static_cast<size_t>(std::strtoull(it->second.c_str(), nullptr, 10));
            if (got != want) {
                JsonErr(400, "长度对不上：收到 " + std::to_string(got) + " 字节，" +
                             std::to_string(points) + " 点应为 " + std::to_string(want), out);
                return true;
            }
            if (body.size() != want) {
                JsonErr(400, "只收到 " + std::to_string(body.size()) + "/" +
                             std::to_string(want) + " 字节", out);
                return true;
            }
            const int colored = std::atoi(QueryGet(query, "colored").c_str());
            const double voxel = std::atof(QueryGet(query, "voxel").c_str());
            Mkdirs(MapsDir());
            const std::string name = "map_" + TimeText(std::time(nullptr), "%Y%m%d_%H%M%S") + ".pcd";
            const std::string file = MapsDir() + "/" + name;
            std::ostringstream head;
            head << "# .PCD v0.7 - Point Cloud Data file format\n"
                 << "VERSION 0.7\nFIELDS x y z intensity rgb\nSIZE 4 4 4 4 4\n"
                 << "TYPE F F F F F\nCOUNT 1 1 1 1 1\nWIDTH " << points
                 << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << points
                 << "\nDATA binary\n";
            const std::string tmp = file + ".part";
            {
                std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
                if (!f) { JsonErr(500, "写盘失败", out); return true; }
                f << head.str();
                f.write(body.data(), static_cast<std::streamsize>(body.size()));
                if (!f) {
                    f.close();
                    ::unlink(tmp.c_str());
                    JsonErr(500, "写盘失败", out);
                    return true;
                }
            }
            if (std::rename(tmp.c_str(), file.c_str()) != 0) {
                ::unlink(tmp.c_str());
                JsonErr(500, "写盘失败", out);
                return true;
            }
            std::ostringstream side;
            side << "{\n  \"source\": \"web-fusion\",\n  \"pcd\": \"" << name << "\",\n"
                 << "  \"points\": " << points << ",\n  \"colored_points\": " << colored << ",\n"
                 << "  \"voxel_size\": " << std::fixed << std::setprecision(6) << voxel << ",\n"
                 << "  \"frames\": null,\n  \"elapsed_s\": null,\n"
                 << "  \"started_at\": \"" << TimeText(std::time(nullptr), "%Y-%m-%dT%H:%M:%S") << "\",\n"
                 << "  \"note\": \"由网页前端累积并融合的彩色点云。\"\n}";
            WriteFileAtomic(file.substr(0, file.size() - 4) + ".json", side.str());
            out->status = 200;
            out->body = "{\"ok\":true,\"name\":\"" + name + "\",\"points\":" +
                        std::to_string(points) + "}";
            return true;
        }
        return false;
    }

    std::string name;
    if (!SafeMapName(sub, &name)) {
        JsonErr(404, "没有这个地图：" + UrlDecode(sub), out);
        return true;
    }
    const std::string file = MapsDir() + "/" + name;
    struct stat st{};
    if (method == "GET") {
        if (::stat(file.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
            JsonErr(404, "没有这个地图：" + name, out);
            return true;
        }
        out->status = 200;
        out->content_type = "application/octet-stream";
        out->body = ReadFile(file);
        return true;
    }
    if (method == "DELETE") {
        if (::stat(file.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
            JsonErr(404, "没有这个地图：" + name, out);
            return true;
        }
        std::string removed = "[\"" + JsonEscape(name) + "\"";
        if (::unlink(file.c_str()) != 0) {
            JsonErr(500, "删除失败", out);
            return true;
        }
        const std::string side = file.substr(0, file.size() - 4) + ".json";
        if (::access(side.c_str(), F_OK) == 0 && ::unlink(side.c_str()) == 0)
            removed += ",\"" + JsonEscape(BaseName(side)) + "\"";
        removed += "]";
        out->status = 200;
        out->body = "{\"ok\":true,\"removed\":" + removed + "}";
        return true;
    }
    return false;
}

RecordSupervisor g_records;
DebugSupervisor g_debug;

}  // namespace

// ───────────────────────── LocalApi ─────────────────────────

LocalApi &LocalApi::Instance()
{
    static LocalApi api;
    return api;
}

LocalApi::~LocalApi()
{
    StopWatchdog();
}

void LocalApi::SetSlamState(std::function<std::string()> fn) { slam_state_ = std::move(fn); }
void LocalApi::SetSlamStop(std::function<bool(std::string *)> fn) { slam_stop_ = std::move(fn); }

void LocalApi::StartHelper()
{
    g_debug.SetRecord(&g_records);
    g_debug.SetSlamHooks(slam_state_, slam_stop_);
    EnsureHelper();
}

void LocalApi::StopHelper()
{
    std::lock_guard<std::mutex> g(g_helper_mu);
    if (g_helper_pid > 0) {
        ::kill(g_helper_pid, SIGTERM);
        g_helper_pid = -1;
    }
}

void LocalApi::StartWatchdog()
{
    if (watchdog_.joinable()) return;
    watchdog_stop_ = false;
    watchdog_ = std::thread([this] {
        int fails = 0;
        const std::string flag = Home() + "/.config/jxg/dog_watchdog.disabled";
        while (!watchdog_stop_.load()) {
            int wait = 15;
            if (::access(flag.c_str(), F_OK) != 0) {
                std::string what;
                const int rc = g_debug.WatchdogStep(&what);
                if (rc > 0) {
                    fails = 0;
                    std::cout << "[watchdog] " << what << " 已自动拉起" << std::endl;
                } else if (rc < 0) {
                    ++fails;
                    std::cout << "[watchdog] 拉起 " << what << " 失败(" << fails << ")"
                              << std::endl;
                    if (fails >= 5) {
                        std::cout << "[watchdog] 连续 5 次失败，暂停 5 分钟再试" << std::endl;
                        fails = 0;
                        wait = 300;
                    }
                }
            }
            for (int i = 0; i < wait && !watchdog_stop_.load(); ++i) ::sleep(1);
        }
    });
    std::cout << "[watchdog] in-process dog watchdog started (15s)" << std::endl;
}

void LocalApi::StopWatchdog()
{
    watchdog_stop_ = true;
    if (watchdog_.joinable()) watchdog_.join();
}

std::string LocalApi::MergedStateJson()
{
    g_debug.SetSlamHooks(slam_state_, slam_stop_);
    return g_debug.MergedStateJson();
}

std::string LocalApi::RecordStateJson() { return g_records.StateJson(); }

bool LocalApi::Handle(const std::string &method, const std::string &path,
                      const std::string &query,
                      const std::map<std::string, std::string> &headers,
                      const std::string &body, local_api::Response *out)
{
    auto relay = [&](int timeout_ms) -> bool {
        if (DomainRelay(method, path, query, headers, body, out, timeout_ms)) return true;
        JsonErr(503, "领域辅助进程不可用，请查看 ~/logs/domain-helper.log", out);
        return true;
    };

    if (path == "/api/maps" || path.rfind("/api/maps/", 0) == 0)
        return HandleMaps(method, path, query, headers, body, out);

    if (path == "/api/mission/schedules" || path.rfind("/api/avoidance/", 0) == 0)
        return relay(15000);
    if (path.rfind("/api/helmet/", 0) == 0)
        return relay(path == "/api/helmet/frame" ? 20000 : 15000);

    if (path.rfind("/api/slam-record/", 0) == 0) {
        if (method == "GET" && path == "/api/slam-record/state") {
            out->status = 200;
            out->body = g_records.StateJson();
            return true;
        }
        if (method == "POST" && path == "/api/slam-record/start") {
            std::string b;
            int st = 0;
            g_records.Start(&b, &st);
            out->status = st;
            out->body = b;
            return true;
        }
        if (method == "POST" && path == "/api/slam-record/stop") {
            std::string b;
            int st = 0;
            g_records.Stop(&b, &st);
            out->status = st;
            out->body = b;
            return true;
        }
        return false;
    }

    if (path.rfind("/api/debug/", 0) == 0) {
        if (method == "GET" && path == "/api/debug/log") {
            std::string target = QueryGet(query, "target");
            if (target != "ros" && target != "dog") return false;
            size_t off = static_cast<size_t>(std::strtoull(QueryGet(query, "offset").c_str(), nullptr, 10));
            out->status = 200;
            out->body = g_debug.LogJson(target, off);
            return true;
        }
        if (method == "POST" && (path == "/api/debug/start" || path == "/api/debug/stop")) {
            std::string target;
            if (!JsString(body, "target", target)) {
                JsonErr(400, "缺少 target", out);
                return true;
            }
            if (target == "slam") return false;  // 由 slam_bridge 处理
            std::string b;
            int st = 0;
            if (path == "/api/debug/start") g_debug.Start(target, &b, &st);
            else g_debug.Stop(target, &b, &st);
            out->status = st;
            out->body = b;
            return true;
        }
        return false;
    }
    return false;
}
