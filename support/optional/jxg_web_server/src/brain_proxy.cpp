#include "brain_proxy.hpp"
#include "paths.hpp"

#include "board_ops.hpp"
#include "webrtc_stream.hpp"
#include "whip_stream.hpp"
#include "platform_bridge.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace brain_proxy
{
namespace
{
using Clock = std::chrono::steady_clock;

// 单次响应体上限(平台单行上限 64 MiB;base64 约 1.34 倍,这里留 24 MiB 余量)
const size_t kMaxBody = 24u * 1024u * 1024u;
// HTTP 文件流上限(地图直传不经过桥内 base64,只受内存约束;最大实测地图 ~112MB)
const size_t kMaxFileBody = 160u * 1024u * 1024u;

struct Url
{
    std::string host;
    std::string port = "80";
    std::string path = "/";
};

struct Response
{
    int         status = 0;
    std::string body;
    std::string ctype;
};

std::string Env(const char *key, const std::string &fallback)
{
    const char *v = std::getenv(key);
    return (v != nullptr && *v != '\0') ? std::string(v) : fallback;
}

float EnvSeconds(const char *key, float fallback)
{
    const std::string v = Env(key, std::string());
    if (v.empty()) return fallback;
    const float parsed = static_cast<float>(std::atof(v.c_str()));
    return parsed > 0.0f ? parsed : fallback;
}

std::string WebBase()   { return Env("JXG_BRAIN_WEB", "http://192.168.8.137:8088"); }
std::string RelayBase() { return Env("JXG_BRAIN_RELAY", "http://192.168.8.137:9101"); }
std::string Token()     { return Env("JXG_BRAIN_TOKEN", Env("WEB_ADMIN_TOKEN", std::string())); }

// ------------------------------------------------------- 实时喊话音频管道
FILE *g_say_pipe = nullptr;
std::mutex g_say_mu;

std::string DecodeBase64(const std::string &in) {
    static const signed char *rev = nullptr;
    static signed char table[256];
    static bool init = false;
    if (!init) {
        for (int i = 0; i < 256; ++i) table[i] = -1;
        const char *alpha = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        for (int i = 0; i < 64; ++i) table[(unsigned char)alpha[i]] = (signed char)i;
        init = true;
        rev = table;
        (void)rev;
    }
    std::string out;
    int val = 0, bits = -8;
    for (unsigned char c : in) {
        if (c == '=' || table[c] < 0) continue;
        val = (val << 6) | table[c];
        bits += 6;
        if (bits >= 0) {
            out.push_back(static_cast<char>((val >> bits) & 0xFF));
            bits -= 8;
        }
    }
    return out;
}

// ------------------------------------------------------------------ 小工具
bool ParseUrl(const std::string &raw, Url *out, std::string *error)
{
    const std::string prefix = "http://";
    if (raw.size() <= prefix.size() || raw.compare(0, prefix.size(), prefix) != 0)
    {
        *error = "大脑地址必须是 http:// 地址";
        return false;
    }
    const std::string rest = raw.substr(prefix.size());
    const size_t slash = rest.find('/');
    const std::string authority = (slash == std::string::npos) ? rest : rest.substr(0, slash);
    out->path = (slash == std::string::npos) ? "/" : rest.substr(slash);
    const size_t colon = authority.find(':');
    out->host = (colon == std::string::npos) ? authority : authority.substr(0, colon);
    out->port = (colon == std::string::npos) ? "80" : authority.substr(colon + 1);
    if (out->host.empty() || out->port.empty())
    {
        *error = "大脑地址不完整";
        return false;
    }
    return true;
}

// 仅当目标为本板或大小脑自身接口时才携带管理令牌,避免令牌外泄到平台
bool IsBrainHost(const std::string &host)
{
    if (host == "127.0.0.1" || host == "localhost") return true;
    for (const std::string base : {WebBase(), RelayBase()})
    {
        Url u;
        std::string err;
        if (ParseUrl(base, &u, &err) && u.host == host) return true;
    }
    return false;
}

bool EncodeNumber(const std::string &text, int *value)
{
    if (text.empty()) return false;
    char *end = nullptr;
    const long v = std::strtol(text.c_str(), &end, 10);
    if (end == nullptr || *end != '\0' || v < 0 || v > 1000) return false;
    *value = static_cast<int>(v);
    return true;
}

std::string UrlEncode(const std::string &raw)
{
    std::string out;
    out.reserve(raw.size() * 3);
    for (const char ch : raw)
    {
        const unsigned char c = static_cast<unsigned char>(ch);
        if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~')
        {
            out += static_cast<char>(c);
            continue;
        }
        char buf[4];
        std::snprintf(buf, sizeof buf, "%%%02X", c);
        out += buf;
    }
    return out;
}

std::string JsonEscape(const std::string &s)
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

std::string TrimSpace(const std::string &s)
{
    const size_t first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return std::string();
    const size_t last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

// 从 JSON 文本里取一个字符串字段(仅用于本模块已知的扁平 args)
bool JsonStr(const std::string &json, const std::string &key, std::string *out)
{
    const std::string quoted = "\"" + key + "\"";
    size_t pos = 0;
    while ((pos = json.find(quoted, pos)) != std::string::npos)
    {
        size_t i = pos + quoted.size();
        while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
        if (i >= json.size() || json[i] != ':') { pos += quoted.size(); continue; }
        ++i;
        while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
        if (i >= json.size() || json[i] != '"') { pos += quoted.size(); continue; }
        ++i;
        std::string value;
        bool escaped = false;
        for (; i < json.size(); ++i)
        {
            const char c = json[i];
            if (escaped)
            {
                switch (c)
                {
                    case 'n': value += '\n'; break;
                    case 'r': value += '\r'; break;
                    case 't': value += '\t'; break;
                    case 'u': value += '?'; i += 4; break;  // 参数里不需要非 ASCII 转义
                    default:  value += c;    break;
                }
                escaped = false;
                continue;
            }
            if (c == '\\') { escaped = true; continue; }
            if (c == '"') break;
            value += c;
        }
        *out = value;
        return true;
    }
    return false;
}

// 取一个布尔字段(与字符串路径共用的宽松解析)
bool JsonBool(const std::string &json, const std::string &key)
{
    const std::string quoted = "\"" + key + "\"";
    size_t pos = json.find(quoted);
    if (pos == std::string::npos) return false;
    size_t i = pos + quoted.size();
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
    if (i >= json.size() || json[i] != ':') return false;
    ++i;
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
    return json.compare(i, 4, "true") == 0;
}

// 取一个嵌套对象的原始 JSON 文本(用于把 plan 原样转发给上游)
bool JsonRaw(const std::string &json, const std::string &key, std::string *out)
{
    const std::string quoted = "\"" + key + "\"";
    size_t pos = 0;
    while ((pos = json.find(quoted, pos)) != std::string::npos)
    {
        size_t i = pos + quoted.size();
        while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
        if (i >= json.size() || json[i] != ':') { pos += quoted.size(); continue; }
        ++i;
        while (i < json.size() && (json[i] == ' ' || json[i] == '\t')) ++i;
        if (i >= json.size()) return false;
        const char open = json[i];
        if (open != '{' && open != '[' && open != '"') return false;
        if (open == '"')
        {
            size_t j = i + 1;
            for (; j < json.size(); ++j)
            {
                if (json[j] == '\\') { ++j; continue; }
                if (json[j] == '"') break;
            }
            *out = json.substr(i, j - i + 1);
            return true;
        }
        int depth = 0;
        bool in_str = false, escaped = false;
        size_t j = i;
        for (; j < json.size(); ++j)
        {
            const char c = json[j];
            if (in_str)
            {
                if (escaped) { escaped = false; continue; }
                if (c == '\\') { escaped = true; continue; }
                if (c == '"') in_str = false;
                continue;
            }
            if (c == '"') { in_str = true; continue; }
            if (c == open) ++depth;
            else if (c == (open == '{' ? '}' : ']'))
            {
                if (--depth == 0) break;
            }
        }
        if (j >= json.size()) return false;
        *out = json.substr(i, j - i + 1);
        return true;
    }
    return false;
}

// 上游返回纯文本时补成平台约定的 {"ok":true,"raw":...}
std::string JsonOrWrap(const std::string &body)
{
    const std::string head = TrimSpace(body);
    if (!head.empty() && (head[0] == '{' || head[0] == '[')) return head;
    return "{\"ok\":true,\"raw\":\"" + JsonEscape(body.substr(0, 200)) + "\"}";
}

// ------------------------------------------------------------------ HTTP
int ConnectHost(const std::string &host, const std::string &port)
{
    addrinfo hints{};
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *res = nullptr;
    if (::getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0) return -1;
    int fd = -1;
    for (addrinfo *it = res; it != nullptr; it = it->ai_next)
    {
        fd = ::socket(it->ai_family, it->ai_socktype, it->ai_protocol);
        if (fd < 0) continue;
        const int fl = ::fcntl(fd, F_GETFL, 0);
        ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        if (::connect(fd, it->ai_addr, it->ai_addrlen) == 0) break;
        if (errno == EINPROGRESS)
        {
            pollfd p{fd, POLLOUT, 0};
            if (::poll(&p, 1, 2000) == 1 && !(p.revents & (POLLERR | POLLHUP)))
            {
                int err = 0;
                socklen_t len = sizeof err;
                if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0) break;
            }
        }
        ::close(fd);
        fd = -1;
    }
    ::freeaddrinfo(res);
    return fd;
}

bool SendAll(int fd, const std::string &data, Clock::time_point deadline)
{
    size_t off = 0;
    while (off < data.size())
    {
        const ssize_t n = ::send(fd, data.data() + off, data.size() - off, MSG_NOSIGNAL);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
            if (left <= 0) return false;
            pollfd p{fd, POLLOUT, 0};
            const int pr = ::poll(&p, 1, static_cast<int>(std::min<long long>(left, 500)));
            if (pr < 0) return false;
            if (pr == 0) continue;  // 500ms 内不可写仅是暂时现象,继续等到 deadline
            if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return false;
            continue;
        }
        return false;
    }
    return true;
}

bool ReadSome(int fd, std::string *buf, Clock::time_point deadline)
{
    char tmp[8192];
    while (true)
    {
        const ssize_t n = ::recv(fd, tmp, sizeof tmp, 0);
        if (n > 0) { buf->append(tmp, static_cast<size_t>(n)); return true; }
        if (n == 0) return false;  // 对端关闭
        if (errno == EAGAIN || errno == EWOULDBLOCK)
        {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
            if (left <= 0) return false;
            pollfd p{fd, POLLIN, 0};
            const int pr = ::poll(&p, 1, static_cast<int>(std::min<long long>(left, 500)));
            if (pr < 0) return false;
            if (pr == 0) continue;  // 500ms 无数据不等于失败,大文件流常有暂停
            if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return false;
            continue;
        }
        return false;
    }
}

bool HttpCall(const std::string &url, const std::string &method, const std::string &body,
              const std::string &ctype, int timeout_ms, Response *out, std::string *error,
              const std::string &extra_headers = std::string(),
              size_t max_body = kMaxBody)
{
    Url u;
    if (!ParseUrl(url, &u, error)) return false;
    const int fd = ConnectHost(u.host, u.port);
    if (fd < 0) { *error = "大脑接口不可达"; return false; }
    const Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);

    std::string req = method + " " + u.path + " HTTP/1.1\r\n";
    req += "Host: " + u.host + ":" + u.port + "\r\n";
    req += "Connection: close\r\n";
    req += "Accept: */*\r\n";
    const std::string token = Token();
    if (!token.empty() && IsBrainHost(u.host)) req += "X-Admin-Token: " + token + "\r\n";
    if (!extra_headers.empty()) req += extra_headers;
    if (!ctype.empty()) req += "Content-Type: " + ctype + "\r\n";
    if (!body.empty() || method == "POST")
    {
        req += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    }
    req += "\r\n";
    req += body;

    bool ok = SendAll(fd, req, deadline);
    std::string buf;
    size_t header_end = std::string::npos;
    while (ok && header_end == std::string::npos)
    {
        if (buf.size() > max_body + 65536) { ok = false; break; }
        if (!ReadSome(fd, &buf, deadline)) { ok = false; break; }
        header_end = buf.find("\r\n\r\n");
    }
    if (!ok || header_end == std::string::npos)
    {
        ::close(fd);
        *error = "大脑接口无响应";
        return false;
    }

    const std::string head = buf.substr(0, header_end);
    const size_t line_end = head.find("\r\n");
    const std::string status_line = (line_end == std::string::npos) ? head : head.substr(0, line_end);
    const size_t sp1 = status_line.find(' ');
    if (sp1 == std::string::npos) { ::close(fd); *error = "大脑返回格式异常"; return false; }
    out->status = std::atoi(status_line.c_str() + sp1 + 1);

    bool chunked = false;
    bool have_len = false;
    size_t content_len = 0;
    size_t pos = (line_end == std::string::npos) ? head.size() : line_end + 2;
    while (pos < head.size())
    {
        const size_t end = head.find("\r\n", pos);
        const std::string line = head.substr(pos, (end == std::string::npos ? head.size() : end) - pos);
        pos = (end == std::string::npos) ? head.size() : end + 2;
        const size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        std::string key = line.substr(0, colon);
        std::transform(key.begin(), key.end(), key.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        std::string value = TrimSpace(line.substr(colon + 1));
        if (key == "transfer-encoding")
        {
            std::transform(value.begin(), value.end(), value.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (value.find("chunked") != std::string::npos) chunked = true;
        }
        else if (key == "content-length")
        {
            const long long n = std::atoll(value.c_str());
            if (n > 0) { have_len = true; content_len = static_cast<size_t>(n); }
        }
        else if (key == "content-type")
        {
            out->ctype = value;
        }
    }

    std::string raw = buf.substr(header_end + 4);
    bool done = false;
    std::string payload;
    size_t chunk_pos = 0;
    while (ok && !done)
    {
        if (chunked)
        {
            while (true)
            {
                const size_t nl = raw.find("\r\n", chunk_pos);
                if (nl == std::string::npos) break;
                const std::string size_text = raw.substr(chunk_pos, nl - chunk_pos);
                const size_t semi = size_text.find(';');
                const std::string hex = TrimSpace(semi == std::string::npos ? size_text : size_text.substr(0, semi));
                char *end = nullptr;
                const unsigned long long n = std::strtoull(hex.c_str(), &end, 16);
                if (hex.empty() || end == nullptr || *end != '\0')
                {
                    ok = false;
                    *error = "大脑分块编码异常";
                    break;
                }
                if (n == 0) { done = true; break; }
                if (raw.size() < nl + 2 + static_cast<size_t>(n) + 2) break;
                payload.append(raw, nl + 2, static_cast<size_t>(n));
                chunk_pos = nl + 2 + static_cast<size_t>(n) + 2;
                if (payload.size() > max_body)
                {
                    ok = false;
                    *error = "大脑响应过大";
                    break;
                }
            }
            if (done || !ok) break;
        }
        else if (have_len)
        {
            if (raw.size() >= content_len)
            {
                payload = raw.substr(0, content_len);
                done = true;
                break;
            }
        }
        else if (buf.size() > 0)
        {
            // 无长度、非分块:读到连接关闭为止
        }
        if (!ReadSome(fd, &raw, deadline))
        {
            if (chunked)
            {
                ok = false;
                *error = "大脑分块响应中断";
            }
            else if (have_len && raw.size() < content_len)
            {
                // 声明了长度却提前断流:视为失败,不得把截断数据当完整响应
                ok = false;
                *error = "大脑响应不完整";
            }
            else
            {
                if (raw.size() > max_body) { ok = false; *error = "大脑响应过大"; }
                else { payload = raw; done = true; }
            }
            break;
        }
        if (raw.size() > max_body + 65536) { ok = false; *error = "大脑响应过大"; break; }
    }
    ::close(fd);
    if (!ok) return false;
    if (have_len && !chunked) payload = raw.substr(0, std::min(raw.size(), content_len));
    out->body = payload;
    return true;
}

// ------------------------------------------------------------------ 分发
bool StatusOk(int status) { return status >= 200 && status < 300; }

std::string StatusError(int status)
{
    return "大脑接口返回 HTTP " + std::to_string(status);
}

// ---------------------------------------------------------------- ROS2 CLI 桥
// 平台「ROS 话题」页需要 ros_topics / ros_pub 两个资源。
// 直接调用本机 ros2 CLI，避免依赖额外的 relay 进程。
// 只加载发行版环境:约 2~3 秒完成发布。
std::string RosBaseSetup()
{
    return "for f in /opt/ros/lyrical/setup.bash /opt/ros/humble/setup.bash "
           "/opt/ros/jazzy/setup.bash /opt/ros/foxy/setup.bash; do "
           "if [ -f \"$f\" ]; then . \"$f\"; break; fi; done; ";
}

// 追加用户工作区:自定义消息类型才需要,单次加载要 10 秒以上,只在必要时回退使用。
std::string RosWorkspaceSetup()
{
    const std::string install = jxg_paths::Install();
    return "if [ -f \"" + install + "/setup.bash\" ]; then "
           ". \"" + install + "/setup.bash\"; fi; "
           "for w in \"$HOME\"/*/install/setup.bash; do "
           "[ -f \"$w\" ] && . \"$w\"; done; ";
}

std::string RosSetupPrefix() { return RosBaseSetup() + RosWorkspaceSetup(); }

std::string ShellQuote(const std::string &text)
{
    std::string out = "'";
    for (char c : text)
    {
        if (c == '\'') out += "'\\''";
        else out += c;
    }
    out += "'";
    return out;
}

bool RunShellCapture(const std::string &command, std::string *out, int *code)
{
    FILE *fp = popen(command.c_str(), "r");
    if (!fp) return false;
    char buf[4096];
    out->clear();
    while (fgets(buf, sizeof(buf), fp)) out->append(buf);
    int rc = pclose(fp);
    if (code) *code = rc;
    return true;
}

// 去掉 ros2/rmw 的 WARN/INFO 噪声行,失败时只回传真正的错误原因
std::string RosOutputMessage(const std::string &raw)
{
    std::string out;
    size_t pos = 0;
    while (pos <= raw.size())
    {
        const size_t nl = raw.find('\n', pos);
        const std::string line = raw.substr(
            pos, nl == std::string::npos ? std::string::npos : nl - pos);
        pos = (nl == std::string::npos) ? raw.size() + 1 : nl + 1;
        if (line.empty()) continue;
        if (line.compare(0, 6, "[WARN]") == 0 || line.compare(0, 6, "[INFO]") == 0) continue;
        if (!out.empty()) out += "\n";
        out += line;
    }
    return out;
}

bool IsRosName(const std::string &name)
{
    if (name.empty() || name.size() > 160 || name[0] != '/') return false;
    for (char c : name)
    {
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '/' || c == '_')) return false;
    }
    return true;
}

// 允许 geometry_msgs/Twist 这类简写，自动补全为 geometry_msgs/msg/Twist
std::string NormalizeRosType(const std::string &type)
{
    if (type.empty()) return type;
    for (char c : type)
    {
        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '/' || c == '_')) return std::string();
    }
    int slashes = 0;
    for (char c : type) if (c == '/') slashes++;
    if (slashes == 1)
    {
        size_t pos = type.find('/');
        return type.substr(0, pos) + "/msg/" + type.substr(pos + 1);
    }
    return type;
}

Result JsonResult(const std::string &url, const std::string &method = "GET",
                  const std::string &body = std::string(),
                  const std::string &ctype = std::string(), int timeout_ms = 8000)
{
    Result r;
    Response resp;
    if (!HttpCall(url, method, body, ctype, timeout_ms, &resp, &r.error)) return r;
    if (!StatusOk(resp.status))
    {
        r.error = StatusError(resp.status);
        return r;
    }
    r.json = JsonOrWrap(resp.body);
    r.ok = true;
    return r;
}

Result BinResult(const std::string &url, const std::string &mime, int timeout_ms)
{
    Result r;
    Response resp;
    if (!HttpCall(url, "GET", std::string(), std::string(), timeout_ms, &resp, &r.error)) return r;
    if (!StatusOk(resp.status))
    {
        r.error = StatusError(resp.status);
        return r;
    }
    if (resp.body.empty())
    {
        r.error = "大脑未返回数据";
        return r;
    }
    r.bin = resp.body;
    r.mime = resp.ctype.empty() ? mime : resp.ctype;
    r.ok = true;
    return r;
}

}  // namespace

// ---- 供 platform_bridge 复用(ROS 订阅流需要构造命令与校验话题)
std::string RosSetupPrefixForShell() { return RosSetupPrefix(); }
std::string ShellQuoteForShell(const std::string &text) { return ShellQuote(text); }
bool ValidateRosName(const std::string &name) { return IsRosName(name); }
std::string NormalizeRosTypeForPlatform(const std::string &type)
{
    return NormalizeRosType(type);
}

Result Fetch(const std::string &res, const std::string &args_json)
{
    const std::string web = WebBase();
    std::string name, cmd, plan;
    int cam = 1;
    JsonStr(args_json, "name", &name);
    JsonStr(args_json, "cmd", &cmd);
    std::string cam_text;
    if (JsonStr(args_json, "cam", &cam_text)) EncodeNumber(cam_text, &cam);
    std::string slot;
    JsonStr(args_json, "slot", &slot);

    if (res == "maps")          return JsonResult(web + "/api/maps");
    if (res == "map_pcd")       return BinResult(web + "/api/maps/" + UrlEncode(name),
                                                 "application/octet-stream",
                                                 static_cast<int>(EnvSeconds("JXG_DATA_PCD_TIMEOUT", 90.0f) * 1000));
    if (res == "camera_state")  return JsonResult(web + "/api/camera/state");
    if (res == "camera_frame")  return BinResult(web + "/api/camera/frame", "image/jpeg", 8000);
    if (res == "camera_ir_state")
        return JsonResult(web + "/api/camera/ir/state?cam=" + std::to_string(cam));
    if (res == "camera_ir_frame")
        return BinResult(web + "/api/camera/ir/frame?cam=" + std::to_string(cam), "image/jpeg", 8000);
    // YOLO 裁剪画面（模型实际输入的标注帧），供平台对外展示
    if (res == "yolo_frame")
        return BinResult(web + "/api/yolo/frame?slot=" + UrlEncode(slot.empty() ? "s1" : slot),
                         "image/jpeg", 8000);
    // ---- 智能分析告警：设备端判断并落盘，平台只做同步 ----
    if (res == "yolo_alarms")
    {
        std::string page, size, hours, state, keyword;
        JsonStr(args_json, "page", &page);
        JsonStr(args_json, "size", &size);
        JsonStr(args_json, "hours", &hours);
        JsonStr(args_json, "state", &state);
        JsonStr(args_json, "keyword", &keyword);
        std::string q;
        const auto add = [&q](const char *key, const std::string &value) {
            if (value.empty()) return;
            q += q.empty() ? "?" : "&";
            q += key;
            q += "=";
            q += UrlEncode(value);
        };
        add("page", page.empty() ? "0" : page);
        add("size", size.empty() ? "50" : size);
        add("hours", hours);
        add("state", state);
        add("keyword", keyword);
        return JsonResult(web + "/api/yolo/alarms" + q, "GET", std::string(), std::string(), 6000);
    }
    if (res == "yolo_alarm_image")
    {
        std::string id;
        JsonStr(args_json, "id", &id);
        if (id.empty()) { Result r; r.error = "缺少告警 id"; return r; }
        return BinResult(web + "/api/yolo/alarms/" + UrlEncode(id) + "/image",
                         "image/jpeg", 8000);
    }
    if (res == "yolo_alarm_ack")
    {
        std::string ids;
        JsonRaw(args_json, "ids", &ids);
        if (ids.empty() || ids == "null") { Result r; r.error = "缺少告警 ids"; return r; }
        return JsonResult(web + "/api/yolo/alarms/ack", "POST",
                          "{\"ids\":" + ids + "}", "application/json", 6000);
    }
    if (res == "yolo_alarm_state")
    {
        std::string id, state;
        JsonStr(args_json, "id", &id);
        JsonStr(args_json, "state", &state);
        if (id.empty() || state.empty()) { Result r; r.error = "缺少告警 id/state"; return r; }
        return JsonResult(web + "/api/yolo/alarms/" + UrlEncode(id) +
                              "/state?state=" + UrlEncode(state),
                          "POST", "{}", "application/json", 6000);
    }
    if (res == "yolo_rules")
        return JsonResult(web + "/api/yolo/rules", "GET", std::string(), std::string(), 6000);
    if (res == "yolo_rule_save")
    {
        std::string rule;
        JsonRaw(args_json, "rule", &rule);
        if (rule.empty() || rule == "null") { Result r; r.error = "缺少规则体"; return r; }
        return JsonResult(web + "/api/yolo/rules", "POST", rule, "application/json", 6000);
    }
    if (res == "yolo_rule_delete")
    {
        std::string id;
        JsonStr(args_json, "id", &id);
        if (id.empty()) { Result r; r.error = "缺少规则 id"; return r; }
        return JsonResult(web + "/api/yolo/rules/" + UrlEncode(id), "DELETE",
                          std::string(), std::string(), 6000);
    }
    if (res == "cloud_meta")    return JsonResult(web + "/api/cloud/meta", "GET", std::string(), std::string(), 6000);
    if (res == "cloud")
    {
        Result r = JsonResult(web + "/api/cloud/meta", "GET", std::string(), std::string(), 6000);
        if (!r.ok) return r;
        Result bin = BinResult(web + "/api/cloud/bin", "application/octet-stream", 12000);
        if (!bin.ok) return bin;
        bin.json = r.json;
        return bin;
    }
    if (res == "cloud_reset")
        return JsonResult(web + "/api/cloud/reset", "POST", std::string(), "text/plain", 6000);
    // 原始雷达帧: 直接转发 /livox/lidar_pc2 最新帧, 不依赖 SLAM 位姿
    if (res == "lidar_pc2_meta")
        return JsonResult(web + "/api/lidar/pc2/meta", "GET", std::string(), std::string(), 6000);
    if (res == "lidar_pc2")
    {
        Result r = JsonResult(web + "/api/lidar/pc2/meta", "GET", std::string(), std::string(), 6000);
        if (!r.ok) return r;
        Result bin = BinResult(web + "/api/lidar/pc2/bin", "application/octet-stream", 12000);
        if (!bin.ok) return bin;
        bin.json = r.json;
        return bin;
    }
    if (res == "cloud_accum")
        return JsonResult(web + "/api/cloud/accum", "POST",
                          JsonBool(args_json, "on") ? "on" : "off", "text/plain", 6000);
    // 任务执行 + 点云 都统一走 webserver 8088: web_bridge 内部直接 pub/sub ROS2,
    // 不再依赖 relay 9101 独立进程, 便于后续扩展鉴权/审计。
    if (res == "mission_state")
        return JsonResult(web + "/api/mission/state", "GET", std::string(), std::string(), 6000);
    if (res == "mission")
    {
        if (!JsonRaw(args_json, "plan", &plan))
        {
            Result r; r.error = "缺少任务计划"; return r;
        }
        return JsonResult(web + "/api/mission/run", "POST", plan, "application/json", 8000);
    }
    if (res == "mission_cmd")
    {
        if (cmd.empty()) { Result r; r.error = "缺少任务指令"; return r; }
        return JsonResult(web + "/api/mission/cmd", "POST", cmd, "text/plain", 8000);
    }
    if (res == "slam_state")    return JsonResult(web + "/api/debug/state");
    if (res == "slam_restart")
        return JsonResult(web + "/api/debug/slam/restart", "POST", "{\"confirm\":true}",
                          "application/json", 10000);
    if (res == "schedules")     return JsonResult(web + "/api/mission/schedules");
    if (res == "schedule_save")
    {
        if (!JsonRaw(args_json, "plan", &plan))
        {
            Result r; r.error = "缺少定时任务配置"; return r;
        }
        return JsonResult(web + "/api/mission/schedules", "POST", plan, "application/json", 10000);
    }
    if (res == "schedule_disable")
    {
        if (name.empty()) { Result r; r.error = "缺少定时任务名称"; return r; }
        std::string url = web + "/api/mission/schedules?name=" + UrlEncode(name);
        if (JsonBool(args_json, "remove")) url += "&remove=1";
        return JsonResult(url, "DELETE", std::string(), std::string(), 8000);
    }

    // ------------------------------------------------------------ HTTP 文件流
    // 三类大文件流不走桥内 base64:平台经桥下发 {url, token} 触发,
    // 机器人自行 HTTP 拨出完成上传/下载(平台永不入站连接机器人)。
    if (res == "map_push")
    {
        // 地图上传:先取大脑 PCD,再 HTTP 推送到平台地图库
        std::string url, rtoken;
        JsonStr(args_json, "url", &url);
        JsonStr(args_json, "token", &rtoken);
        Result r;
        if (name.empty() || url.empty() || rtoken.empty())
        { r.error = "缺少地图名/平台地址/令牌"; return r; }
        Response got;
        if (!HttpCall(web + "/api/maps/" + UrlEncode(name), "GET", std::string(), std::string(),
                      static_cast<int>(EnvSeconds("JXG_DATA_PCD_TIMEOUT", 90.0f) * 1000),
                      &got, &r.error, std::string(), kMaxFileBody))
        {
            if (r.error == "大脑响应过大") r.error = "地图超过 160MB，暂不支持推送";
            return r;
        }
        if (!StatusOk(got.status)) { r.error = StatusError(got.status); return r; }
        if (got.body.empty()) { r.error = "大脑未返回地图数据"; return r; }
        Response sent;
        // Wi-Fi 上行约 440KB/s:160MB 地图需 ~370s,留足余量
        if (!HttpCall(url, "POST", got.body, "application/octet-stream", 600000, &sent, &r.error,
                      "X-Robot-Token: " + rtoken + "\r\n")) return r;
        if (!StatusOk(sent.status)) { r.error = "平台返回 HTTP " + std::to_string(sent.status); return r; }
        r.json = "{\"ok\":true,\"size\":" + std::to_string(got.body.size()) + "}";
        r.ok = true;
        return r;
    }
    if (res == "model_pull")
    {
        // 模型下发:从平台 HTTP 拉模型文件,PUT 到本板 webserver 策略目录
        std::string url, rtoken, robot, submodel;
        JsonStr(args_json, "url", &url);
        JsonStr(args_json, "token", &rtoken);
        JsonStr(args_json, "robot", &robot);
        JsonStr(args_json, "model", &submodel);
        Result r;
        if (name.empty() || url.empty() || rtoken.empty() || robot.empty() || submodel.empty())
        { r.error = "缺少模型名/平台地址/令牌/目标参数"; return r; }
        Response got;
        if (!HttpCall(url, "GET", std::string(), std::string(), 120000, &got, &r.error,
                      "X-Robot-Token: " + rtoken + "\r\n")) return r;
        if (!StatusOk(got.status)) { r.error = "平台返回 HTTP " + std::to_string(got.status); return r; }
        if (got.body.empty()) { r.error = "平台未返回模型数据"; return r; }
        const std::string up = "http://127.0.0.1:8088/api/model/upload?op=upload&robot="
                               + UrlEncode(robot) + "&model=" + UrlEncode(submodel);
        Response sent;
        if (!HttpCall(up, "PUT", got.body, "application/octet-stream", 60000, &sent, &r.error,
                      "X-Filename: " + name + "\r\n")) return r;
        if (!StatusOk(sent.status)) { r.error = "本板模型接口返回 HTTP " + std::to_string(sent.status); return r; }
        r.json = JsonOrWrap(sent.body);
        r.ok = true;
        return r;
    }
    if (res == "mission_pull")
    {
        // 任务下发:从平台 HTTP 拉一次性任务计划,装入本板继电器
        std::string url, rtoken;
        JsonStr(args_json, "url", &url);
        JsonStr(args_json, "token", &rtoken);
        Result r;
        if (url.empty() || rtoken.empty())
        { r.error = "缺少平台地址/令牌"; return r; }
        Response got;
        if (!HttpCall(url, "GET", std::string(), std::string(), 15000, &got, &r.error,
                      "X-Robot-Token: " + rtoken + "\r\n")) return r;
        if (!StatusOk(got.status)) { r.error = "平台返回 HTTP " + std::to_string(got.status); return r; }
        if (got.body.empty()) { r.error = "平台未返回任务计划"; return r; }
        return JsonResult(web + "/api/mission/run", "POST", got.body, "application/json", 15000);
    }

    if (res == "ros_topics")
    {
        std::string out;
        int code = 0;
        std::string cmd = "timeout 15s bash -c "
            + ShellQuote(RosBaseSetup() + "ros2 topic list -t 2>/dev/null");
        if (!RunShellCapture(cmd, &out, &code))
        {
            Result r; r.error = "无法执行 ros2 topic list"; return r;
        }
        if (out.find('/') == std::string::npos)
        {
            // 兜底:加载用户工作区后再列一次
            cmd = "timeout 40s bash -c "
                + ShellQuote(RosSetupPrefix() + "ros2 topic list -t 2>/dev/null");
            if (!RunShellCapture(cmd, &out, &code))
            {
                Result r; r.error = "无法执行 ros2 topic list"; return r;
            }
        }
        std::string json = "{\"topics\":[";
        bool first = true;
        int count = 0;
        size_t pos = 0;
        while (pos <= out.size())
        {
            size_t nl = out.find('\n', pos);
            std::string line = out.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos);
            pos = (nl == std::string::npos) ? out.size() + 1 : nl + 1;
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
            if (line.empty()) continue;
            std::string name = line;
            std::string type;
            size_t lb = line.find(" [");
            if (lb != std::string::npos && line.back() == ']')
            {
                name = line.substr(0, lb);
                type = line.substr(lb + 2, line.size() - lb - 3);
            }
            if (!IsRosName(name)) continue;
            if (!first) json += ",";
            first = false;
            json += "{\"name\":\"" + JsonEscape(name) + "\",\"type\":\"" + JsonEscape(type) + "\"}";
            count++;
        }
        json += "],\"count\":" + std::to_string(count) + "}";
        Result r;
        r.json = json;
        r.ok = true;
        return r;
    }
    if (res == "ros_pub")
    {
        std::string topic, type, payload;
        JsonStr(args_json, "topic", &topic);
        JsonStr(args_json, "type", &type);
        if (!JsonRaw(args_json, "payload", &payload) || payload.empty()) payload = "{}";
        Result r;
        if (!IsRosName(topic))
        {
            r.error = "话题名不合法";
            return r;
        }
        const std::string rosType = NormalizeRosType(type);
        if (!type.empty() && rosType.empty())
        {
            r.error = "话题类型不合法";
            return r;
        }
        // -w 1: 等至少 1 个匹配订阅者再发布。-w 0 会在 DDS 发现完成前就发,
        // 消息实际被丢弃(实测 /rl_real/command 收不到)。
        // 只等 3s: 有订阅者通常 1-2s 内匹配;无人订阅时走下面的 -w 0 兜底。
        // 两次 ros2 CLI 启动各要 4-5s,等太久会顶到平台超时。
        // 用 set -m + kill 进程组: ros2 是 setup.bash 里的函数,exec 不能用;
        // 直接 timeout 只会杀掉 bash,ros2 进程会残留并在后续订阅者出现时补发旧消息。
        std::string pub = "ros2 topic pub --once -w 1 " + topic;
        if (!rosType.empty()) pub += " " + rosType;
        pub += " " + ShellQuote(payload);
        std::string out;
        int code = 0;
        std::string cmd = "timeout -k 1s 10s bash -c " + ShellQuote(
            "set -m; " + RosBaseSetup() + pub + " 2>&1 & pid=$!; "
            "( sleep 3; kill -TERM -$pid 2>/dev/null ) & w=$!; "
            "wait $pid; rc=$?; kill $w 2>/dev/null; exit $rc");
        if (!RunShellCapture(cmd, &out, &code))
        {
            r.error = "无法执行 ros2 topic pub";
            return r;
        }
        // 没有匹配订阅者时 -w 1 会一直等,或被下面的 kill 打断(rc=1/143,输出里
        // 可能还没打出 "matching subscription"),统一用「没出现 publishing #」判定未发出,
        // 再 -w 0 补发一次: 此时 DDS 发现已跑完,有订阅者消息能送达;无人订阅也能立即成功。
        if (code != 0 && out.find("publishing #") == std::string::npos)
        {
            std::string pub0 = "ros2 topic pub --once -w 0 " + topic;
            if (!rosType.empty()) pub0 += " " + rosType;
            pub0 += " " + ShellQuote(payload);
            out.clear();
            code = 0;
            cmd = "timeout -k 1s 10s bash -c " + ShellQuote(RosBaseSetup() + pub0 + " 2>&1");
            if (!RunShellCapture(cmd, &out, &code))
            {
                r.error = "无法执行 ros2 topic pub";
                return r;
            }
        }
        // 只有「类型解析失败」才回退加载用户工作区(自定义消息类型),
        // 超时/退出码异常时不能重试,否则同一条消息会重复发布
        if (code != 0 && out.find("publishing #") == std::string::npos
            && out.find("type") != std::string::npos)
        {
            out.clear();
            code = 0;
            cmd = "timeout 40s bash -c "
                + ShellQuote(RosSetupPrefix() + pub + " 2>&1");
            if (!RunShellCapture(cmd, &out, &code))
            {
                r.error = "无法执行 ros2 topic pub";
                return r;
            }
        }
        // 已打印 publishing #N 说明消息已发出,ros2 CLI 收尾偶发超时不算失败
        if (code != 0 && out.find("publishing #") == std::string::npos)
        {
            std::string msg = RosOutputMessage(out);
            while (!msg.empty() && (msg.back() == '\n' || msg.back() == '\r')) msg.pop_back();
            if (msg.size() > 300) msg = msg.substr(0, 300);
            r.error = msg.empty() ? "ros2 topic pub 执行失败" : msg;
            return r;
        }
        r.json = "{\"ok\":true,\"topic\":\"" + JsonEscape(topic) + "\"}";
        r.ok = true;
        return r;
    }

    // ---- YOLO 多引擎：转发到本机 bot 进程内的 127.0.0.1:9123 控制面 ----
    // yolo_node 直接以 JSON 提供状态/模型/命令，省掉 ros2 CLI 的秒级启动。
    if (res == "yolo_state" || res == "yolo_models" || res == "yolo_cmd")
    {
        const std::string api = Env("JXG_YOLO_API", "http://127.0.0.1:9123");
        if (res == "yolo_state")
            return JsonResult(api + "/state", "GET", std::string(), std::string(), 4000);
        if (res == "yolo_models")
            return JsonResult(api + "/models", "GET", std::string(), std::string(), 4000);

        // 参数统一按文本取：字符串去掉外层引号，数字/数组保留原文。
        const auto arg_text = [&args_json](const char *key) -> std::string
        {
            std::string raw;
            if (!JsonRaw(args_json, key, &raw)) return std::string();
            if (raw.empty() || raw.front() != '"') return raw;
            std::string out;
            for (size_t i = 1; i + 1 < raw.size(); ++i)
            {
                char c = raw[i];
                if (c == '\\' && i + 2 < raw.size())
                {
                    const char next = raw[++i];
                    out.push_back(next == 'n' ? '\n' : (next == 't' ? '\t' : next));
                }
                else
                {
                    out.push_back(c);
                }
            }
            return out;
        };

        Result r;
        std::string action = arg_text("action");
        std::string session = arg_text("session");
        std::string model = arg_text("model");
        std::string confidence = arg_text("confidence");
        std::string fps = arg_text("fps");
        std::string roi = arg_text("roi");

        static const char *kActions[] = {"start", "stop", "restart", "select", "settings", "remove"};
        bool allowed = false;
        for (const char *name : kActions)
        {
            if (action == name) { allowed = true; break; }
        }
        if (!allowed)
        {
            r.error = "不支持的 YOLO 动作";
            return r;
        }
        if (!session.empty()
            && (session.size() != 2 || session[0] != 's' || session[1] < '1' || session[1] > '4'))
        {
            r.error = "会话名必须是 s1~s4";
            return r;
        }
        if (!model.empty()
            && (model.size() > 64
                || model.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")
                       != std::string::npos))
        {
            r.error = "模型名不合法";
            return r;
        }
        // roi 兼容 [x,y,w,h] 数组写法，统一成逗号分隔
        roi.erase(std::remove(roi.begin(), roi.end(), '['), roi.end());
        roi.erase(std::remove(roi.begin(), roi.end(), ']'), roi.end());
        roi.erase(std::remove(roi.begin(), roi.end(), ' '), roi.end());

        std::string query;
        const auto add = [&query](const char *key, const std::string &value)
        {
            if (value.empty()) return;
            if (!query.empty()) query += "&";
            query += std::string(key) + "=" + UrlEncode(value);
        };
        add("action", action);
        add("session", session);
        add("model", model);
        add("confidence", confidence);
        add("fps", fps);
        add("roi", roi);
        return JsonResult(api + "/command?" + query, "POST", std::string(), std::string(), 6000);
    }

    // ---- YOLO 模型下发：从平台拉模型文件 + 描述文件，写到本机模型目录并热加载 ----
    if (res == "yolo_model_push")
    {
        std::string url, sidecar_url, rtoken, file_name, sidecar_name;
        JsonStr(args_json, "url", &url);
        JsonStr(args_json, "sidecar_url", &sidecar_url);
        JsonStr(args_json, "token", &rtoken);
        JsonStr(args_json, "name", &file_name);
        JsonStr(args_json, "sidecar", &sidecar_name);
        Result r;
        if (url.empty() || sidecar_url.empty() || file_name.empty() || sidecar_name.empty())
        {
            r.error = "缺少模型地址/描述地址/文件名";
            return r;
        }
        const auto safe_name = [](const std::string &text) -> bool
        {
            if (text.empty() || text.size() > 128 || text[0] == '.') return false;
            return text.find_first_not_of(
                       "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-")
                   == std::string::npos;
        };
        if (!safe_name(file_name) || !safe_name(sidecar_name))
        {
            r.error = "模型文件名不合法";
            return r;
        }
        // 平台下发时附带一次性 ticket（在 URL 里）；旧固件仍可带 X-Robot-Token
        const std::string auth = rtoken.empty()
            ? std::string()
            : ("X-Robot-Token: " + rtoken + "\r\n");
        Response model;
        if (!HttpCall(url, "GET", std::string(), std::string(), 180000, &model, &r.error, auth))
            return r;
        if (!StatusOk(model.status))
        {
            r.error = "平台返回模型 HTTP " + std::to_string(model.status);
            return r;
        }
        if (model.body.empty())
        {
            r.error = "平台未返回模型数据";
            return r;
        }
        Response sidecar;
        if (!HttpCall(sidecar_url, "GET", std::string(), std::string(), 15000, &sidecar, &r.error, auth))
            return r;
        if (!StatusOk(sidecar.status) || sidecar.body.empty())
        {
            r.error = "平台未返回模型描述";
            return r;
        }
        const std::string home = jxg_paths::Home();
        // 运行时目录 + 源码目录都写一份：前者立即生效，后者保证下次编译不丢
        const std::vector<std::string> dirs = {
            Env("JXG_YOLO_MODELS_DIR", jxg_paths::Install() + "/share/jxg_yolo/models"),
            Env("JXG_YOLO_MODELS_SRC", jxg_paths::RosWs() + "/src/jxg_yolo/models"),
        };
        const auto write_file = [](const std::string &path, const std::string &data) -> bool
        {
            std::ofstream file(path, std::ios::binary | std::ios::trunc);
            if (!file) return false;
            file.write(data.data(), static_cast<std::streamsize>(data.size()));
            return static_cast<bool>(file);
        };
        for (const auto &dir : dirs)
        {
            if (!write_file(dir + "/" + file_name, model.body))
            {
                r.error = "写入模型失败 " + dir;
                return r;
            }
            if (!write_file(dir + "/" + sidecar_name, sidecar.body))
            {
                r.error = "写入模型描述失败 " + dir;
                return r;
            }
        }
        const std::string api = Env("JXG_YOLO_API", "http://127.0.0.1:9123");
        Result refreshed = JsonResult(api + "/models?refresh=1", "GET",
                                      std::string(), std::string(), 8000);
        if (!refreshed.ok)
        {
            r.error = "模型已写入但热加载失败：" + refreshed.error;
            return r;
        }
        r.json = "{\"ok\":true,\"file\":\"" + JsonEscape(file_name)
               + "\",\"sidecar\":\"" + JsonEscape(sidecar_name) + "\"}";
        r.ok = true;
        return r;
    }

    // WebRTC 信令：平台经数据面下发 SDP offer，本进程直接与 webrtcbin 协商。
    // 不走 HTTP，媒体流由浏览器与大脑直连，桥上只有几 KB 的 SDP。
    if (res == "webrtc_offer")
    {
        std::string sdp, stype, stream, token;
        JsonStr(args_json, "sdp", &sdp);
        JsonStr(args_json, "type", &stype);
        JsonStr(args_json, "stream", &stream);
        JsonStr(args_json, "token", &token);
        Result r;
        if (sdp.empty())
        {
            r.error = "SDP offer 为空";
            return r;
        }
        if (stream.empty()) stream = "color";
        webrtc_stream::Answer ans;
        std::string err;
        if (!webrtc_stream::Negotiate(stream, sdp, stype.empty() ? "offer" : stype,
                                      token, &ans, &err, 12000))
        {
            r.error = err.empty() ? "WebRTC 协商失败" : err;
            return r;
        }
        std::string json = "{\"sdp\":\"" + JsonEscape(ans.sdp) + "\",\"type\":\""
                         + JsonEscape(ans.type) + "\",\"candidates\":[";
        for (size_t i = 0; i < ans.candidates.size(); ++i)
        {
            if (i) json += ",";
            json += "\"" + JsonEscape(ans.candidates[i]) + "\"";
        }
        json += "]}";
        r.json = json;
        r.ok = true;
        return r;
    }

    if (res == "webrtc_close")
    {
        std::string stream, token;
        JsonStr(args_json, "stream", &stream);
        JsonStr(args_json, "token", &token);
        webrtc_stream::CloseSession(stream, token);
        Result r;
        r.json = "{\"ok\":true}";
        r.ok = true;
        return r;
    }

    // WHIP 推流：平台侧 MediaMTX(SFU)。平台下发 {url, token, stream}，
    // 大脑自行外拨把 H.264 推上去，媒体不经 TCP 桥。
    if (res == "whip_start")
    {
        std::string url, rtoken, stream;
        JsonStr(args_json, "url", &url);
        JsonStr(args_json, "token", &rtoken);
        JsonStr(args_json, "stream", &stream);
        if (stream.empty()) stream = "color";
        Result r;
        if (url.empty() || rtoken.empty())
        {
            r.error = "缺少推流地址/令牌";
            return r;
        }
        // enforce 模式下平台只认每设备令牌；平台下发的可能是全局令牌，
        // 优先用本机 registered 时保存的设备令牌，回落才用下发的
        const std::string auth = platform_bridge::PlatformTokenOr(rtoken);
        std::string err;
        if (!whip_stream::Open(stream, url, auth, &err))
        {
            r.error = err.empty() ? "WHIP 推流启动失败" : err;
            return r;
        }
        r.json = "{\"ok\":true,\"stream\":\"" + JsonEscape(stream) + "\"}";
        r.ok = true;
        return r;
    }

    if (res == "whip_stop")
    {
        std::string stream;
        JsonStr(args_json, "stream", &stream);
        if (stream.empty()) whip_stream::CloseAll();
        else whip_stream::Close(stream);
        Result r;
        r.json = "{\"ok\":true}";
        r.ok = true;
        return r;
    }

    if (res == "whip_keyframe")
    {
        std::string stream;
        JsonStr(args_json, "stream", &stream);
        if (stream.empty()) stream = "color";
        whip_stream::RequestKeyframe(stream);
        Result r;
        r.json = "{\"ok\":true}";
        r.ok = true;
        return r;
    }

    // ── 平台喊话 ──────────────────────────────────────────────
    if (res == "voice_say")
    {
        std::string text;
        JsonStr(args_json, "text", &text);
        while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) text.erase(0, 1);
        while (!text.empty() && (text.back() == ' ' || text.back() == '\t')) text.pop_back();
        Result r;
        if (text.empty()) { r.error = "喊话内容不能为空"; return r; }
        const std::string body = "{\"text\":\"" + JsonEscape(text) + "\"}";
        // 首次需要 TTS，Speak 内部最多等 48s
        Result said = JsonResult(WebBase() + "/api/voice/say", "POST", body,
                                 "application/json", 60000);
        if (!said.ok) { r.error = said.error; return r; }
        r.json = said.json;
        r.ok = true;
        return r;
    }

    if (res == "voice_stop")
    {
        Result r = JsonResult(WebBase() + "/api/voice/stop", "POST", "{}",
                              "application/json", 8000);
        if (!r.ok) return r;
        r.ok = true;
        return r;
    }

    if (res == "voice_clip")
    {
        // 平台录音：拉 wav -> 落 briefing_audio -> /api/briefing/play 播放
        std::string url, rtoken, name;
        JsonStr(args_json, "url", &url);
        JsonStr(args_json, "token", &rtoken);
        JsonStr(args_json, "name", &name);
        Result r;
        if (url.empty() || name.empty()) { r.error = "缺少录音地址/名称"; return r; }
        Response got;
        const std::string hdr = rtoken.empty() ? std::string()
                                               : ("X-Robot-Token: " + rtoken + "\r\n");
        if (!HttpCall(url, "GET", std::string(), std::string(), 20000, &got, &r.error, hdr))
            return r;
        if (!StatusOk(got.status) || got.body.empty())
        { r.error = "平台未返回录音文件"; return r; }
        const std::string home = jxg_paths::Home();
        const std::string dir = home + "/briefing_audio";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        const std::string base = "voice_" + name;
        const std::string path = dir + "/" + base + ".wav";
        {
            std::ofstream f(path, std::ios::binary | std::ios::trunc);
            if (!f) { r.error = "写入录音失败"; return r; }
            f.write(got.body.data(), static_cast<std::streamsize>(got.body.size()));
            if (!f) { r.error = "写入录音失败"; return r; }
        }
        Result played = JsonResult(WebBase() + "/api/briefing/play", "POST", base,
                                   "text/plain", 10000);
        if (!played.ok) { r.error = played.error; return r; }
        r.json = "{\"ok\":true,\"file\":\"" + JsonEscape(base) + ".wav\"}";
        r.ok = true;
        return r;
    }

    // ── 实时喊话：浏览器分片推 PCM，这里写进 aplay 管道连续播放 ──
    if (res == "voice_stream_start")
    {
        Result r;
        std::string srate, sch;
        JsonStr(args_json, "rate", &srate);
        JsonStr(args_json, "channels", &sch);
        int hz = srate.empty() ? 16000 : std::atoi(srate.c_str());
        int ch = sch.empty() ? 1 : std::atoi(sch.c_str());
        if (hz < 8000 || hz > 48000) hz = 16000;
        if (ch < 1 || ch > 2) ch = 1;
        const std::string dev = Env("JXG_SAY_DEV", "plughw:2,0");
        char cmd[256];
        std::snprintf(cmd, sizeof(cmd),
                      "aplay -q --buffer-time=400000 --period-time=50000 -t raw -f S16_LE -r %d -c %d -D %s 2>/dev/null",
                      hz, ch, dev.c_str());
        std::lock_guard<std::mutex> g(g_say_mu);
        if (g_say_pipe) { pclose(g_say_pipe); g_say_pipe = nullptr; }
        g_say_pipe = popen(cmd, "w");
        if (!g_say_pipe) { r.error = "无法启动音频播放"; return r; }
        r.json = "{\"ok\":true,\"rate\":" + std::to_string(hz) +
                 ",\"device\":\"" + JsonEscape(dev) + "\"}";
        r.ok = true;
        return r;
    }

    if (res == "voice_stream_chunk")
    {
        std::string b64;
        JsonStr(args_json, "data", &b64);
        const std::string pcm = DecodeBase64(b64);
        Result r;
        std::lock_guard<std::mutex> g(g_say_mu);
        if (!g_say_pipe) { r.error = "音频流未启动"; return r; }
        if (!pcm.empty()) {
            fwrite(pcm.data(), 1, pcm.size(), g_say_pipe);
            fflush(g_say_pipe);
        }
        r.json = "{\"ok\":true,\"bytes\":" + std::to_string(pcm.size()) + "}";
        r.ok = true;
        return r;
    }

    if (res == "voice_stream_stop")
    {
        std::lock_guard<std::mutex> g(g_say_mu);
        if (g_say_pipe) { pclose(g_say_pipe); g_say_pipe = nullptr; }
        Result r;
        r.json = "{\"ok\":true}";
        r.ok = true;
        return r;
    }

    Result r;
    // ── 平台参数 / 双板中继（平台管理页用）──
    if (res == "platform_cfg")
    {
        Result r;
        r.json = platform_bridge::PlatformCfgJson();
        r.ok = true;
        return r;
    }
    if (res == "platform_cfg_set")
    {
        std::string host, port_text;
        JsonStr(args_json, "host", &host);
        JsonStr(args_json, "port", &port_text);
        const int port = std::atoi(port_text.c_str());
        std::string err;
        Result r;
        if (!platform_bridge::SetPlatformTarget(host, port, &err))
        {
            r.error = err.empty() ? "设置平台参数失败" : err;
            return r;
        }
        r.json = platform_bridge::PlatformCfgJson();
        r.ok = true;
        return r;
    }
    if (res == "relay_cfg")
    {
        Result r;
        r.json = platform_bridge::RelayStateJson();
        r.ok = true;
        return r;
    }
    if (res == "relay_cfg_set")
    {
        std::string mode;
        JsonStr(args_json, "mode", &mode);
        std::string err;
        Result r;
        if (!platform_bridge::SetRelayMode(mode, &err))
        {
            r.error = err.empty() ? "切换中继模式失败" : err;
            return r;
        }
        r.json = platform_bridge::RelayStateJson();
        r.ok = true;
        return r;
    }

    r.error = "不支持的数据资源 " + res;
    return r;
}
}  // namespace brain_proxy
