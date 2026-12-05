#include "yolo_api.hpp"
#include "../paths.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "camera_bridge.hpp"
#include "yolo_frame_bridge.hpp"

namespace yolo_api {
namespace {

namespace fs = std::filesystem;

constexpr int kYoloPort = 9123;
constexpr size_t kMaxAlarms = 2000;

// ------------------------------------------------------------------ JSON
struct JVal {
    enum Type { NUL, BOOL, NUM, STR, ARR, OBJ } type = NUL;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JVal> arr;
    std::map<std::string, JVal> obj;

    const JVal *find(const std::string &key) const {
        if (type != OBJ) return nullptr;
        auto it = obj.find(key);
        return it == obj.end() ? nullptr : &it->second;
    }
    std::string s(const std::string &key, const std::string &def = "") const {
        const JVal *v = find(key);
        return v && v->type == STR ? v->str : def;
    }
    double n(const std::string &key, double def = 0.0) const {
        const JVal *v = find(key);
        return v && v->type == NUM ? v->num : def;
    }
    bool t(const std::string &key, bool def = false) const {
        const JVal *v = find(key);
        return v && v->type == BOOL ? v->b : def;
    }
};

class JParser {
public:
    explicit JParser(const std::string &text) : s_(text) {}

    bool Parse(JVal *out) {
        SkipWs();
        if (!ParseValue(out)) return false;
        SkipWs();
        return true;
    }

private:
    const std::string &s_;
    size_t i_ = 0;

    void SkipWs() {
        while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t' ||
                                  s_[i_] == '\r' || s_[i_] == '\n')) ++i_;
    }
    bool ParseValue(JVal *v) {
        SkipWs();
        if (i_ >= s_.size()) return false;
        const char ch = s_[i_];
        if (ch == '{') return ParseObject(v);
        if (ch == '[') return ParseArray(v);
        if (ch == '"') { v->type = JVal::STR; return ParseString(&v->str); }
        if (ch == 't') { if (s_.compare(i_, 4, "true") == 0) { i_ += 4; v->type = JVal::BOOL; v->b = true; return true; } return false; }
        if (ch == 'f') { if (s_.compare(i_, 5, "false") == 0) { i_ += 5; v->type = JVal::BOOL; v->b = false; return true; } return false; }
        if (ch == 'n') { if (s_.compare(i_, 4, "null") == 0) { i_ += 4; v->type = JVal::NUL; return true; } return false; }
        return ParseNumber(v);
    }
    bool ParseNumber(JVal *v) {
        const size_t start = i_;
        if (i_ < s_.size() && (s_[i_] == '-' || s_[i_] == '+')) ++i_;
        while (i_ < s_.size() && (std::isdigit(static_cast<unsigned char>(s_[i_])) ||
                                  s_[i_] == '.' || s_[i_] == 'e' || s_[i_] == 'E' ||
                                  s_[i_] == '-' || s_[i_] == '+')) ++i_;
        if (i_ == start) return false;
        char *end = nullptr;
        const double value = std::strtod(s_.substr(start, i_ - start).c_str(), &end);
        v->type = JVal::NUM;
        v->num = value;
        return true;
    }
    bool ParseString(std::string *out) {
        if (i_ >= s_.size() || s_[i_] != '"') return false;
        ++i_;
        out->clear();
        while (i_ < s_.size()) {
            char ch = s_[i_++];
            if (ch == '"') return true;
            if (ch != '\\') { out->push_back(ch); continue; }
            if (i_ >= s_.size()) return false;
            const char esc = s_[i_++];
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
                    if (i_ + 4 > s_.size()) return false;
                    unsigned cp = 0;
                    for (int k = 0; k < 4; ++k) {
                        const char h = s_[i_ + size_t(k)];
                        cp <<= 4;
                        if (h >= '0' && h <= '9') cp |= unsigned(h - '0');
                        else if (h >= 'a' && h <= 'f') cp |= unsigned(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') cp |= unsigned(h - 'A' + 10);
                        else return false;
                    }
                    i_ += 4;
                    if (cp >= 0xD800 && cp <= 0xDBFF && i_ + 6 <= s_.size() &&
                        s_[i_] == '\\' && s_[i_ + 1] == 'u') {
                        unsigned lo = 0;
                        for (int k = 0; k < 4; ++k) {
                            const char h = s_[i_ + 2 + size_t(k)];
                            lo <<= 4;
                            if (h >= '0' && h <= '9') lo |= unsigned(h - '0');
                            else if (h >= 'a' && h <= 'f') lo |= unsigned(h - 'a' + 10);
                            else if (h >= 'A' && h <= 'F') lo |= unsigned(h - 'A' + 10);
                            else { lo = 0; break; }
                        }
                        if (lo >= 0xDC00 && lo <= 0xDFFF) {
                            cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                            i_ += 6;
                        }
                    }
                    if (cp < 0x80) out->push_back(char(cp));
                    else if (cp < 0x800) {
                        out->push_back(char(0xC0 | (cp >> 6)));
                        out->push_back(char(0x80 | (cp & 0x3F)));
                    } else if (cp < 0x10000) {
                        out->push_back(char(0xE0 | (cp >> 12)));
                        out->push_back(char(0x80 | ((cp >> 6) & 0x3F)));
                        out->push_back(char(0x80 | (cp & 0x3F)));
                    } else {
                        out->push_back(char(0xF0 | (cp >> 18)));
                        out->push_back(char(0x80 | ((cp >> 12) & 0x3F)));
                        out->push_back(char(0x80 | ((cp >> 6) & 0x3F)));
                        out->push_back(char(0x80 | (cp & 0x3F)));
                    }
                    break;
                }
                default: out->push_back(esc); break;
            }
        }
        return false;
    }
    bool ParseArray(JVal *v) {
        if (s_[i_] != '[') return false;
        ++i_;
        v->type = JVal::ARR;
        SkipWs();
        if (i_ < s_.size() && s_[i_] == ']') { ++i_; return true; }
        while (i_ < s_.size()) {
            JVal item;
            if (!ParseValue(&item)) return false;
            v->arr.push_back(std::move(item));
            SkipWs();
            if (i_ < s_.size() && s_[i_] == ',') { ++i_; continue; }
            if (i_ < s_.size() && s_[i_] == ']') { ++i_; return true; }
            return false;
        }
        return false;
    }
    bool ParseObject(JVal *v) {
        if (s_[i_] != '{') return false;
        ++i_;
        v->type = JVal::OBJ;
        SkipWs();
        if (i_ < s_.size() && s_[i_] == '}') { ++i_; return true; }
        while (i_ < s_.size()) {
            SkipWs();
            std::string key;
            if (!ParseString(&key)) return false;
            SkipWs();
            if (i_ >= s_.size() || s_[i_] != ':') return false;
            ++i_;
            JVal item;
            if (!ParseValue(&item)) return false;
            v->obj[key] = std::move(item);
            SkipWs();
            if (i_ < s_.size() && s_[i_] == ',') { ++i_; continue; }
            if (i_ < s_.size() && s_[i_] == '}') { ++i_; return true; }
            return false;
        }
        return false;
    }
};

bool ParseJson(const std::string &text, JVal *out) {
    JParser parser(text);
    return parser.Parse(out);
}

// ------------------------------------------------------------------ 工具
std::string Esc(const std::string &in) {
    std::ostringstream o;
    for (unsigned char ch : in) {
        switch (ch) {
            case '"': o << "\\\""; break;
            case '\\': o << "\\\\"; break;
            case '\n': o << "\\n"; break;
            case '\r': o << "\\r"; break;
            case '\t': o << "\\t"; break;
            default:
                if (ch < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof buf, "\\u%04x", ch);
                    o << buf;
                } else {
                    o << char(ch);
                }
        }
    }
    return o.str();
}

std::string Num(double v, int digits = 3) {
    if (!std::isfinite(v)) v = 0.0;
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(digits);
    o << v;
    std::string s = o.str();
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
    }
    return s.empty() ? "0" : s;
}

double NowSec() {
    return std::chrono::duration<double>(
               std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string TimeText(double ts) {
    std::time_t t = std::time_t(ts);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y-%m-%d %H:%M:%S", &tm);
    return buf;
}

std::string Lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return char(std::tolower(c)); });
    return s;
}

std::string CsvCell(const std::string &value) {
    std::string out = "\"";
    for (char ch : value) {
        if (ch == '"') out += "\"\"";
        else out.push_back(ch);
    }
    out += '"';
    return out;
}

std::string UrlEnc(const std::string &s) {
    static const char *hex = "0123456789ABCDEF";
    std::string out;
    for (unsigned char ch : s) {
        if (std::isalnum(ch) || ch == '-' || ch == '_' || ch == '.' || ch == '~') {
            out.push_back(char(ch));
        } else {
            out.push_back('%');
            out.push_back(hex[ch >> 4]);
            out.push_back(hex[ch & 0x0F]);
        }
    }
    return out;
}

std::string EnvStr(const char *key, const std::string &def = "") {
    const char *v = std::getenv(key);
    return v && *v ? std::string(v) : def;
}

std::string HomeDir() {
    return jxg_paths::Home();
}

std::string DataDir() {
    return jxg_paths::Root() + "/data/yolo";
}
std::string EvidenceDir() { return DataDir() + "/evidence"; }
std::string SessionsPath() { return DataDir() + "/sessions.json"; }
std::string RulesPath() { return DataDir() + "/rules.json"; }
std::string AlarmsPath() { return DataDir() + "/alarms.jsonl"; }

std::string ModelsDir() {
    std::string dir = EnvStr("JXG_YOLO_MODELS_DIR");
    if (!dir.empty()) return dir;
    // yolo_node 实际加载 install/share 下的 models；优先用它，保证上传后能热加载
    dir = jxg_paths::Install() + "/share/jxg_yolo/models";
    if (fs::exists(dir)) return dir;
    dir = jxg_paths::RosWs() + "/src/jxg_yolo/models";
    if (fs::exists(dir)) return dir;
    return dir;
}

std::string RegistryPath() {
    std::string path = EnvStr("JXG_YOLO_REGISTRY");
    if (!path.empty()) return path;
    path = jxg_paths::Install() + "/share/jxg_yolo/config/models.json";
    if (fs::exists(path)) return path;
    path = jxg_paths::RosWs() + "/src/jxg_yolo/config/models.json";
    return path;
}

std::string ReadAll(const std::string &path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return "";
    std::ostringstream o;
    o << in.rdbuf();
    return o.str();
}

bool WriteAll(const std::string &path, const std::string &data) {
    std::error_code ec;
    fs::create_directories(fs::path(path).parent_path(), ec);
    const std::string tmp = path + ".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) return false;
        out.write(data.data(), std::streamsize(data.size()));
        if (!out.good()) return false;
    }
    std::error_code ec2;
    fs::rename(tmp, path, ec2);
    if (ec2) { fs::remove(path, ec2); fs::rename(tmp, path, ec2); }
    return !ec2;
}

bool ValidFileName(const std::string &name) {
    if (name.empty() || name.size() > 128) return false;
    for (size_t i = 0; i < name.size(); ++i) {
        const unsigned char ch = static_cast<unsigned char>(name[i]);
        const bool ok = std::isalnum(ch) || ch == '_' || ch == '.' || ch == '-';
        if (!ok) return false;
        if (i == 0 && !std::isalnum(ch) && ch != '_') return false;
    }
    return true;
}

bool ValidModelId(const std::string &id) {
    if (id.empty() || id.size() > 64) return false;
    for (unsigned char ch : id) {
        if (!(std::isalnum(ch) || ch == '_' || ch == '.' || ch == '-')) return false;
    }
    return true;
}

std::string LevelOk(const std::string &level) {
    if (level == "info" || level == "warn" || level == "alarm" || level == "critical") return level;
    return "warn";
}

// ------------------------------------------------------------ 本地 HTTP
bool LocalHttp(const std::string &method, const std::string &target,
               const std::string &body, int timeout_ms, std::string *resp) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    struct timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(kYoloPort);
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof addr) != 0) {
        ::close(fd);
        return false;
    }
    std::string req = method + " " + target + " HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n";
    if (!body.empty()) {
        req += "Content-Type: application/json\r\n";
        req += "Content-Length: " + std::to_string(body.size()) + "\r\n";
    }
    req += "\r\n";
    req += body;
    size_t off = 0;
    while (off < req.size()) {
        const ssize_t n = ::send(fd, req.data() + off, req.size() - off, MSG_NOSIGNAL);
        if (n > 0) off += size_t(n);
        else if (n < 0 && errno == EINTR) continue;
        else { ::close(fd); return false; }
    }
    std::string raw;
    char buf[8192];
    while (true) {
        const ssize_t n = ::recv(fd, buf, sizeof buf, 0);
        if (n > 0) raw.append(buf, size_t(n));
        else if (n == 0) break;
        else if (errno == EINTR) continue;
        else break;
    }
    ::close(fd);
    const size_t pos = raw.find("\r\n\r\n");
    if (pos == std::string::npos) return false;
    *resp = raw.substr(pos + 4);
    return true;
}

// --------------------------------------------------------------- 数据模型
struct Det {
    std::string label;
    int class_id = 0;
    double score = 0.0;
    double x1 = 0.0, y1 = 0.0, x2 = 0.0, y2 = 0.0;
};

struct LiveSession {
    std::string slot, name, model, state, error;
    bool running = false;
    double confidence = 0.0, fps = 0.0, fps_cfg = 0.0, inference_ms = 0.0;
    int width = 0, height = 0, source_width = 0, source_height = 0;
    double roi[4] = {0.0, 0.0, 0.0, 0.0};
    double det_ts = 0.0;   // 最近一次检测对应的帧时刻（epoch 秒）
    std::vector<Det> dets;
};

struct ModelEntry {
    std::string id, label, file, task, backend;
    int size = 640;
    double fps = 5.0;
    std::vector<std::string> classes;
    std::vector<int> display;
};

struct SessionCfg {
    std::string slot = "s1";
    std::string name;
    std::string model;
    double confidence = 0.4;
    double fps = 5.0;
    double roi[4] = {0.0, 0.0, 0.0, 0.0};
    bool enabled = false;
};

struct Rule {
    int id = 0;
    std::string label;
    std::vector<std::string> labels;
    double min_conf = 0.55;
    int min_count = 1;
    int cooldown_s = 300;
    int dwell_s = 0;
    std::string level = "warn";
    bool enabled = true;
};

struct Alarm {
    std::string id;
    double ts = 0.0;
    std::string label, level, state, model, slot, rule, image;
    int rule_id = 0;
    double score = 0.0;
};

std::mutex g_mu;
std::vector<LiveSession> g_live;
std::vector<SessionCfg> g_sessions;
std::vector<Rule> g_rules;
std::vector<Alarm> g_alarms;   // 最新在前
std::map<std::string, double> g_last_fire;
std::map<std::string, double> g_first_seen;
std::map<std::string, double> g_last_seen;
std::map<std::string, double> g_last_cmd;
std::atomic<bool> g_run{false};
std::atomic<unsigned long long> g_seq{0};
std::thread g_thread;

// --------------------------------------------------------------- 解析
bool ParseState(const std::string &json, std::vector<LiveSession> *out) {
    JVal root;
    if (!ParseJson(json, &root)) return false;
    const JVal *sessions = root.find("sessions");
    if (!sessions || sessions->type != JVal::ARR) return false;
    out->clear();
    for (const auto &item : sessions->arr) {
        if (item.type != JVal::OBJ) continue;
        LiveSession s;
        s.name = item.s("name");
        if (s.name.size() != 2 || s.name[0] != 's' || s.name[1] < '1' || s.name[1] > '4') continue;
        s.slot = s.name;
        s.model = item.s("model");
        s.state = item.s("state", "stopped");
        s.running = (s.state == "running" || s.state == "waiting_camera" || s.state == "loading");
        s.confidence = item.n("confidence", 0.4);
        s.fps = item.n("fps", 0.0);
        s.fps_cfg = item.n("fps_cfg", 0.0);
        s.inference_ms = item.n("inference_ms", 0.0);
        s.width = int(item.n("width", 0));
        s.height = int(item.n("height", 0));
        s.source_width = int(item.n("source_width", 0));
        s.source_height = int(item.n("source_height", 0));
        s.error = item.s("error");
        if (const JVal *roi = item.find("roi"); roi && roi->type == JVal::ARR && roi->arr.size() >= 4) {
            for (int i = 0; i < 4; ++i) {
                const JVal &v = roi->arr[size_t(i)];
                s.roi[i] = v.type == JVal::NUM ? v.num : 0.0;
            }
        }
        if (const JVal *dets = item.find("detections"); dets && dets->type == JVal::ARR) {
            for (const auto &d : dets->arr) {
                if (d.type != JVal::OBJ) continue;
                Det det;
                det.label = d.s("label");
                det.class_id = int(d.n("class_id", 0));
                det.score = d.n("score", 0.0);
                det.x1 = d.n("x1", 0.0);
                det.y1 = d.n("y1", 0.0);
                det.x2 = d.n("x2", 0.0);
                det.y2 = d.n("y2", 0.0);
                s.dets.push_back(std::move(det));
            }
        }
        // 用检测帧龄反推该结果的帧时刻，告警证据图按这个时刻取同一帧
        const double age = item.n("frame_age_s", -1.0);
        if (age >= 0.0) s.det_ts = NowSec() - age;
        out->push_back(std::move(s));
    }
    return true;
}

bool ParseModels(const std::string &json, std::vector<ModelEntry> *out) {
    JVal root;
    if (!ParseJson(json, &root)) return false;
    const JVal *models = root.find("models");
    if (!models || models->type != JVal::ARR) return false;
    out->clear();
    for (const auto &item : models->arr) {
        if (item.type != JVal::OBJ) continue;
        ModelEntry m;
        m.id = item.s("id");
        if (m.id.empty()) continue;
        m.label = item.s("label", m.id);
        m.file = item.s("file");
        m.task = item.s("task", "detect");
        m.backend = item.s("backend", "rknn");
        m.size = int(item.n("size", 640));
        m.fps = item.n("fps", 5.0);
        if (const JVal *cls = item.find("classes"); cls && cls->type == JVal::ARR) {
            for (const auto &c : cls->arr) if (c.type == JVal::STR) m.classes.push_back(c.str);
        }
        if (const JVal *disp = item.find("display_classes"); disp && disp->type == JVal::ARR) {
            for (const auto &c : disp->arr) if (c.type == JVal::NUM) m.display.push_back(int(c.num));
        }
        out->push_back(std::move(m));
    }
    return true;
}

std::set<std::string> BuiltinIds() {
    std::set<std::string> ids;
    const std::string text = ReadAll(RegistryPath());
    if (text.empty()) return ids;
    JVal root;
    if (!ParseJson(text, &root)) return ids;
    const JVal *models = root.find("models");
    if (!models || models->type != JVal::ARR) return ids;
    for (const auto &item : models->arr) {
        if (item.type != JVal::OBJ) continue;
        const std::string id = item.s("id");
        if (!id.empty()) ids.insert(id);
    }
    return ids;
}

bool FetchRegistry(std::vector<ModelEntry> *out, std::string *err, bool refresh = false) {
    std::string body;
    const std::string target = refresh ? "/models?refresh=1" : "/models";
    if (!LocalHttp("GET", target, "", 4000, &body)) {
        if (err) *err = "yolo_node 未响应（127.0.0.1:9123）";
        return false;
    }
    if (!ParseModels(body, out)) {
        if (err) *err = "模型 registry 解析失败";
        return false;
    }
    return true;
}

bool FetchState(std::vector<LiveSession> *out, std::string *err) {
    std::string body;
    if (!LocalHttp("GET", "/state", "", 2000, &body)) {
        if (err) *err = "yolo_node 未响应（127.0.0.1:9123）";
        return false;
    }
    if (!ParseState(body, out)) {
        if (err) *err = "状态解析失败";
        return false;
    }
    return true;
}

// ------------------------------------------------------------ 会话配置
std::string SessionCfgJson(const SessionCfg &c) {
    std::ostringstream o;
    o << "{\"slot\":\"" << Esc(c.slot) << "\",\"name\":\"" << Esc(c.name.empty() ? c.slot : c.name)
      << "\",\"model\":\"" << Esc(c.model) << "\",\"confidence\":" << Num(c.confidence)
      << ",\"fps\":" << Num(c.fps)
      << ",\"roi\":[" << Num(c.roi[0]) << ',' << Num(c.roi[1]) << ',' << Num(c.roi[2]) << ',' << Num(c.roi[3]) << ']'
      << ",\"enabled\":" << (c.enabled ? "true" : "false") << '}';
    return o.str();
}

void LoadSessions() {
    std::vector<SessionCfg> list;
    const std::string text = ReadAll(SessionsPath());
    if (!text.empty()) {
        JVal root;
        if (ParseJson(text, &root) && root.type == JVal::ARR) {
            for (const auto &item : root.arr) {
                if (item.type != JVal::OBJ) continue;
                SessionCfg c;
                c.slot = item.s("slot", item.s("name", "s1"));
                if (c.slot.size() != 2 || c.slot[0] != 's' || c.slot[1] < '1' || c.slot[1] > '4') continue;
                c.name = item.s("name", c.slot);
                c.model = item.s("model");
                c.confidence = item.n("confidence", 0.4);
                c.fps = item.n("fps", 5.0);
                c.enabled = item.t("enabled", false);
                if (const JVal *roi = item.find("roi"); roi && roi->type == JVal::ARR && roi->arr.size() >= 4) {
                    for (int i = 0; i < 4; ++i) {
                        const JVal &v = roi->arr[size_t(i)];
                        c.roi[i] = v.type == JVal::NUM ? v.num : 0.0;
                    }
                }
                list.push_back(std::move(c));
            }
        }
    }
    std::lock_guard<std::mutex> lk(g_mu);
    g_sessions = std::move(list);
}

void SaveSessionsLocked() {
    std::ostringstream o;
    o << '[';
    for (size_t i = 0; i < g_sessions.size(); ++i) {
        if (i) o << ',';
        o << SessionCfgJson(g_sessions[i]);
    }
    o << ']';
    WriteAll(SessionsPath(), o.str());
}

// ------------------------------------------------------------ 规则
std::string RuleJson(const Rule &r) {
    std::ostringstream o;
    o << "{\"id\":" << r.id << ",\"label\":\"" << Esc(r.label) << "\",\"labels\":[";
    for (size_t i = 0; i < r.labels.size(); ++i) {
        if (i) o << ',';
        o << '"' << Esc(r.labels[i]) << '"';
    }
    o << "],\"min_conf\":" << Num(r.min_conf, 3) << ",\"min_count\":" << r.min_count
      << ",\"cooldown_s\":" << r.cooldown_s << ",\"dwell_s\":" << r.dwell_s
      << ",\"level\":\"" << Esc(r.level) << "\",\"enabled\":"
      << (r.enabled ? "true" : "false") << '}';
    return o.str();
}

void SaveRulesLocked() {
    std::ostringstream o;
    o << '[';
    for (size_t i = 0; i < g_rules.size(); ++i) {
        if (i) o << ',';
        o << RuleJson(g_rules[i]);
    }
    o << ']';
    WriteAll(RulesPath(), o.str());
}

void LoadRules() {
    std::vector<Rule> list;
    const std::string text = ReadAll(RulesPath());
    if (!text.empty()) {
        JVal root;
        if (ParseJson(text, &root) && root.type == JVal::ARR) {
            for (const auto &item : root.arr) {
                if (item.type != JVal::OBJ) continue;
                Rule r;
                r.id = int(item.n("id", 0));
                if (r.id <= 0) continue;
                r.label = item.s("label", "规则 " + std::to_string(r.id));
                if (const JVal *labels = item.find("labels"); labels && labels->type == JVal::ARR) {
                    for (const auto &l : labels->arr) if (l.type == JVal::STR) r.labels.push_back(l.str);
                }
                r.min_conf = item.n("min_conf", 0.55);
                r.min_count = std::max(1, int(item.n("min_count", 1)));
                r.cooldown_s = std::max(0, int(item.n("cooldown_s", 300)));
                r.dwell_s = std::max(0, int(item.n("dwell_s", 0)));
                r.level = LevelOk(item.s("level", "warn"));
                r.enabled = item.t("enabled", true);
                list.push_back(std::move(r));
            }
        }
    }
    if (list.empty()) {
        Rule r;
        r.id = 1;
        r.label = "默认告警";
        r.min_conf = 0.55;
        r.min_count = 1;
        r.cooldown_s = 300;
        r.dwell_s = 0;
        r.level = "warn";
        r.enabled = true;
        list.push_back(r);
    }
    {
        std::lock_guard<std::mutex> lk(g_mu);
        g_rules = std::move(list);
        SaveRulesLocked();
    }
}

// ------------------------------------------------------------ 告警
std::string AlarmJson(const Alarm &a) {
    std::ostringstream o;
    o << "{\"id\":\"" << Esc(a.id) << "\",\"ts\":" << Num(a.ts, 3)
      << ",\"time\":\"" << TimeText(a.ts) << "\",\"label\":\"" << Esc(a.label)
      << "\",\"score\":" << Num(a.score, 4) << ",\"level\":\"" << Esc(a.level)
      << "\",\"state\":\"" << Esc(a.state) << "\",\"model\":\"" << Esc(a.model)
      << "\",\"slot\":\"" << Esc(a.slot) << "\",\"rule\":\"" << Esc(a.rule)
      << "\",\"rule_id\":" << a.rule_id << ",\"image\":\"" << Esc(a.image) << "\"}";
    return o.str();
}

void AppendAlarm(const Alarm &a) {
    std::error_code ec;
    fs::create_directories(DataDir(), ec);
    std::ofstream out(AlarmsPath(), std::ios::binary | std::ios::app);
    if (!out) return;
    out << AlarmJson(a) << '\n';
}

void LoadAlarms() {
    std::ifstream in(AlarmsPath(), std::ios::binary);
    std::vector<Alarm> list;
    if (in) {
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            JVal v;
            if (!ParseJson(line, &v) || v.type != JVal::OBJ) continue;
            Alarm a;
            a.id = v.s("id");
            if (a.id.empty()) continue;
            a.ts = v.n("ts", 0.0);
            a.label = v.s("label");
            a.score = v.n("score", 0.0);
            a.level = LevelOk(v.s("level", "warn"));
            a.state = v.s("state", "new");
            a.model = v.s("model");
            a.slot = v.s("slot");
            a.rule = v.s("rule");
            a.rule_id = int(v.n("rule_id", 0));
            a.image = v.s("image");
            list.push_back(std::move(a));
        }
    }
    std::reverse(list.begin(), list.end());
    if (list.size() > kMaxAlarms) list.resize(kMaxAlarms);
    std::lock_guard<std::mutex> lock(g_mu);
    g_alarms = std::move(list);
}

std::string MakeAlarmId() {
    const long long ms = static_cast<long long>(NowSec() * 1000.0);
    return std::to_string(ms) + "-" + std::to_string(++g_seq);
}

void FireAlarm(const Rule &rule, const LiveSession &session, const Det &det) {
    Alarm a;
    a.id = MakeAlarmId();
    a.ts = NowSec();
    a.label = det.label.empty() ? "detect" : det.label;
    a.level = rule.level;
    a.state = "new";
    a.model = session.model;
    a.slot = session.slot;
    a.rule = rule.label;
    a.rule_id = rule.id;
    a.score = det.score;

    // 证据图优先存该会话的「识别画面」：检测框已烧录在图里，和检测帧是同一帧，
    // 不会出现框与画面错位；取不到时才回落到相机整帧。
    bool saved = false;
    int slot_index = -1;
    if (session.slot.size() == 2 && session.slot[0] == 's' &&
        session.slot[1] >= '1' && session.slot[1] <= '4') {
        slot_index = session.slot[1] - '1';
    }
    if (slot_index >= 0) {
        const yolo_frame_bridge::Frame yf = session.det_ts > 0.0
            ? yolo_frame_bridge::GetAt(slot_index, session.det_ts)
            : yolo_frame_bridge::Get(slot_index);
        if (yf.ok && !yf.jpeg.empty()) {
            std::error_code ec;
            fs::create_directories(EvidenceDir(), ec);
            const std::string name = a.id + ".jpg";
            std::ofstream out(EvidenceDir() + "/" + name,
                              std::ios::binary | std::ios::trunc);
            if (out) {
                out.write(yf.jpeg.data(), std::streamsize(yf.jpeg.size()));
                a.image = name;
                saved = true;
            }
        }
    }
    if (!saved && camera_bridge::get_frame) {
        camera_bridge::FrameResult frame = camera_bridge::get_frame(0);
        if (frame.ok && !frame.jpeg.empty()) {
            std::error_code ec;
            fs::create_directories(EvidenceDir(), ec);
            const std::string name = a.id + ".jpg";
            std::ofstream out(EvidenceDir() + "/" + name, std::ios::binary | std::ios::trunc);
            if (out) {
                out.write(frame.jpeg.data(), std::streamsize(frame.jpeg.size()));
                a.image = name;
            }
        }
    }
    {
        std::lock_guard<std::mutex> lk(g_mu);
        g_alarms.insert(g_alarms.begin(), a);
        if (g_alarms.size() > kMaxAlarms) g_alarms.resize(kMaxAlarms);
    }
    AppendAlarm(a);
}

void Evaluate(const std::vector<LiveSession> &live) {
    std::vector<Rule> rules;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        rules = g_rules;
    }
    const double now = NowSec();
    std::set<std::string> seen;
    for (const auto &rule : rules) {
        if (!rule.enabled) continue;
        for (const auto &session : live) {
            if (!session.running) continue;
            for (const auto &det : session.dets) {
                if (det.score < rule.min_conf) continue;
                if (!rule.labels.empty() &&
                    std::find(rule.labels.begin(), rule.labels.end(), det.label) == rule.labels.end())
                    continue;
                const std::string key = std::to_string(rule.id) + "|" + det.label;
                seen.insert(key);
                const auto first = g_first_seen.find(key);
                if (first == g_first_seen.end()) g_first_seen[key] = now;
                g_last_seen[key] = now;

                if (rule.min_count > 1) {
                    int same = 0;
                    for (const auto &d : session.dets) {
                        if (d.label == det.label && d.score >= rule.min_conf) ++same;
                    }
                    if (same < rule.min_count) continue;
                }
                const double held = now - g_first_seen[key];
                if (rule.dwell_s > 0 && held < double(rule.dwell_s)) continue;
                const auto fired = g_last_fire.find(key);
                if (fired != g_last_fire.end() && now - fired->second < double(rule.cooldown_s)) continue;

                FireAlarm(rule, session, det);
                g_last_fire[key] = now;
                g_first_seen.erase(key);
                break;   // 同规则同会话，一次评估只报一条
            }
        }
    }
    // 清理已消失的 dwell 计时
    for (auto it = g_last_seen.begin(); it != g_last_seen.end();) {
        if (now - it->second > 3.0) {
            g_first_seen.erase(it->first);
            it = g_last_seen.erase(it);
        } else {
            ++it;
        }
    }
}

// ------------------------------------------------------------ 会话下发
bool SendCommand(const std::string &action, const SessionCfg &cfg) {
    std::string target = "/command?action=" + UrlEnc(action) + "&session=" + UrlEnc(cfg.slot);
    if ((action == "start" || action == "restart" || action == "select")) {
        if (cfg.model.empty()) return false;
        target += "&model=" + UrlEnc(cfg.model);
    }
    target += "&confidence=" + Num(cfg.confidence, 3);
    target += "&fps=" + Num(cfg.fps, 1);
    if (cfg.roi[2] > 0.001 && cfg.roi[3] > 0.001) {
        target += "&roi=" + Num(cfg.roi[0], 4) + "," + Num(cfg.roi[1], 4) + "," +
                  Num(cfg.roi[2], 4) + "," + Num(cfg.roi[3], 4);
    }
    std::string resp;
    return LocalHttp("POST", target, "", 3000, &resp);
}

void Reconcile(const std::vector<LiveSession> &live) {
    std::vector<SessionCfg> cfgs;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        cfgs = g_sessions;
    }
    const double now = NowSec();
    for (const auto &cfg : cfgs) {
        const auto it = g_last_cmd.find(cfg.slot);
        if (it != g_last_cmd.end() && now - it->second < 8.0) continue;
        bool running = false;
        for (const auto &s : live) {
            if (s.slot == cfg.slot) { running = s.running; break; }
        }
        bool sent = false;
        if (cfg.enabled && !running) sent = SendCommand("start", cfg);
        else if (!cfg.enabled && running) sent = SendCommand("stop", cfg);
        if (sent) g_last_cmd[cfg.slot] = now;
    }
}

// ------------------------------------------------------------ 引擎线程
void EngineLoop() {
    double last_reconcile = 0.0;
    while (g_run.load()) {
        std::vector<LiveSession> live;
        std::string err;
        const bool ok = FetchState(&live, &err);
        if (ok) {
            {
                std::lock_guard<std::mutex> lk(g_mu);
                g_live = live;
            }
            Evaluate(live);
            const double now = NowSec();
            if (now - last_reconcile >= 3.0) {
                last_reconcile = now;
                Reconcile(live);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(900));
    }
}

// ------------------------------------------------------------ API 构造
std::string SessionLiveJson(const SessionCfg &cfg, const LiveSession *live) {
    std::ostringstream o;
    o << "{\"slot\":\"" << Esc(cfg.slot) << "\",\"name\":\""
      << Esc(cfg.name.empty() ? cfg.slot : cfg.name) << "\",\"model\":\""
      << Esc(cfg.model) << "\",\"confidence\":" << Num(cfg.confidence)
      << ",\"fps_cfg\":" << Num(cfg.fps) << ",\"roi\":[" << Num(cfg.roi[0]) << ','
      << Num(cfg.roi[1]) << ',' << Num(cfg.roi[2]) << ',' << Num(cfg.roi[3]) << ']'
      << ",\"enabled\":" << (cfg.enabled ? "true" : "false");
    if (live) {
        o << ",\"state\":\"" << Esc(live->state) << "\",\"running\":"
          << (live->running ? "true" : "false") << ",\"fps\":" << Num(live->fps)
          << ",\"inference_ms\":" << Num(live->inference_ms, 1)
          << ",\"source_width\":" << live->source_width
          << ",\"source_height\":" << live->source_height
          << ",\"detections\":" << live->dets.size()
          << ",\"error\":\"" << Esc(live->error) << "\"}";
    } else {
        o << ",\"state\":\"unknown\",\"running\":false,\"fps\":0,\"inference_ms\":0,"
             "\"source_width\":0,\"source_height\":0,\"detections\":0,\"error\":\"\"}";
    }
    return o.str();
}

std::string ModelJson(const ModelEntry &m, bool builtin, bool sidecar,
                      bool running, unsigned long long file_size, bool present) {
    std::ostringstream o;
    o << "{\"id\":\"" << Esc(m.id) << "\",\"model_id\":\"" << Esc(m.id)
      << "\",\"label\":\"" << Esc(m.label) << "\",\"name\":\"" << Esc(m.file)
      << "\",\"file\":\"" << Esc(m.file) << "\",\"task\":\"" << Esc(m.task)
      << "\",\"backend\":\"" << Esc(m.backend) << "\",\"size\":" << m.size
      << ",\"fps\":" << Num(m.fps) << ",\"classes\":[";
    for (size_t i = 0; i < m.classes.size(); ++i) {
        if (i) o << ',';
        o << '"' << Esc(m.classes[i]) << '"';
    }
    o << "],\"display_classes\":[";
    for (size_t i = 0; i < m.display.size(); ++i) {
        if (i) o << ',';
        o << m.display[i];
    }
    o << "],\"file_size\":" << file_size << ",\"builtin\":"
      << (builtin ? "true" : "false") << ",\"sidecar\":"
      << (sidecar ? "true" : "false") << ",\"running\":"
      << (running ? "true" : "false") << ",\"present\":"
      << (present ? "true" : "false") << '}';
    return o.str();
}

std::string ModelsPayload(bool *online = nullptr, std::string *err_out = nullptr) {
    std::vector<ModelEntry> models;
    std::string err;
    const bool ok = FetchRegistry(&models, &err);
    if (online) *online = ok;
    if (err_out) *err_out = err;
    std::set<std::string> builtin = BuiltinIds();
    std::set<std::string> running;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        for (const auto &s : g_live) if (s.running) running.insert(s.model);
    }
    std::ostringstream o;
    o << "{\"ok\":true,\"online\":" << (ok ? "true" : "false")
      << ",\"error\":\"" << Esc(err) << "\",\"models_dir\":\"" << Esc(ModelsDir())
      << "\",\"models\":[";
    for (size_t i = 0; i < models.size(); ++i) {
        if (i) o << ',';
        const auto &m = models[i];
        const std::string path = ModelsDir() + "/" + m.file;
        std::error_code ec;
        const bool present = !m.file.empty() && fs::exists(path, ec);
        unsigned long long size = 0;
        if (present) {
            const auto bytes = fs::file_size(path, ec);
            if (!ec) size = bytes;
        }
        const bool sidecar = fs::exists(ModelsDir() + "/" + m.id + ".model.json", ec);
        o << ModelJson(m, builtin.count(m.id) > 0, sidecar,
                       running.count(m.id) > 0, size, present);
    }
    o << "]}";
    return o.str();
}

std::string RulesPayload() {
    std::vector<Rule> rules;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        rules = g_rules;
    }
    std::ostringstream o;
    o << "{\"ok\":true,\"rules\":[";
    for (size_t i = 0; i < rules.size(); ++i) {
        if (i) o << ',';
        o << RuleJson(rules[i]);
    }
    o << "]}";
    return o.str();
}

bool MatchAlarm(const Alarm &a, double hours, const std::string &state,
                const std::string &keyword) {
    if (hours > 0 && a.ts < NowSec() - hours * 3600.0) return false;
    if (!state.empty() && a.state != state) return false;
    if (!keyword.empty()) {
        const std::string hay = Lower(a.label + " " + a.model + " " + a.slot + " " + a.rule);
        if (hay.find(keyword) == std::string::npos) return false;
    }
    return true;
}

struct AlarmQuery {
    double hours = 24.0;
    std::string state;
    std::string keyword;
    int page = 0;
    int size = 50;
};

AlarmQuery ReadAlarmQuery(const std::map<std::string, std::string> &q) {
    AlarmQuery aq;
    auto get = [&q](const char *k) {
        auto it = q.find(k);
        return it == q.end() ? std::string() : it->second;
    };
    const std::string hours = get("hours");
    if (!hours.empty()) {
        const double v = std::atof(hours.c_str());
        aq.hours = v > 0 ? v : 0.0;
    }
    aq.state = get("state");
    aq.keyword = Lower(get("q"));
    const std::string page = get("page");
    if (!page.empty()) aq.page = std::max(0, std::atoi(page.c_str()));
    const std::string size = get("size");
    if (!size.empty()) aq.size = std::max(1, std::min(200, std::atoi(size.c_str())));
    return aq;
}

// ------------------------------------------------------------ 模型操作
std::string JsonList(const std::vector<std::string> &values) {
    std::ostringstream o;
    o << '[';
    for (size_t i = 0; i < values.size(); ++i) {
        if (i) o << ',';
        o << '"' << Esc(values[i]) << '"';
    }
    o << ']';
    return o.str();
}

std::string JsonIntList(const std::vector<int> &values) {
    std::ostringstream o;
    o << '[';
    for (size_t i = 0; i < values.size(); ++i) {
        if (i) o << ',';
        o << values[i];
    }
    o << ']';
    return o.str();
}

bool WriteSidecar(const ModelEntry &m, std::string *err) {
    std::ostringstream o;
    o << "{\"id\":\"" << Esc(m.id) << "\",\"label\":\"" << Esc(m.label)
      << "\",\"file\":\"" << Esc(m.file) << "\",\"task\":\"" << Esc(m.task)
      << "\",\"backend\":\"" << Esc(m.backend) << "\",\"size\":" << m.size
      << ",\"fps\":" << Num(m.fps) << ",\"class_names\":" << JsonList(m.classes)
      << ",\"display_classes\":" << JsonIntList(m.display) << '}';
    const std::string path = ModelsDir() + "/" + m.id + ".model.json";
    if (!WriteAll(path, o.str())) {
        if (err) *err = "写模型描述文件失败: " + path;
        return false;
    }
    return true;
}

Result ErrResult(int status, const std::string &message) {
    Result r;
    r.status = status;
    r.body = "{\"ok\":false,\"error\":\"" + Esc(message) + "\"}";
    return r;
}

}  // namespace

// ============================================================================
// 生命周期
// ============================================================================
void Start() {
    if (g_run.exchange(true)) return;
    std::error_code ec;
    fs::create_directories(DataDir(), ec);
    fs::create_directories(EvidenceDir(), ec);
    LoadSessions();
    LoadRules();
    LoadAlarms();
    g_thread = std::thread(EngineLoop);
}

void Stop() {
    if (!g_run.exchange(false)) return;
    if (g_thread.joinable()) g_thread.join();
}

// ============================================================================
// 路由
// ============================================================================
Result Dispatch(const std::string &method, const std::string &path,
                const std::map<std::string, std::string> &query,
                const std::string &body) {
    const std::string root = "/api/yolo";
    if (path == root || path == root + "/") {
        return ErrResult(404, "unknown yolo api");
    }

    // ---- 总览 / 状态 ----
    if (path == root + "/overview" && method == "GET") {
        std::vector<LiveSession> live;
        std::string err;
        const bool ok = FetchState(&live, &err);
        std::string models = ModelsPayload();
        // 去掉 models payload 的包裹，直接内联到 overview
        std::vector<SessionCfg> cfgs;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            cfgs = g_sessions;
        }
        std::ostringstream o;
        o << "{\"ok\":true,\"online\":" << (ok ? "true" : "false")
          << ",\"error\":\"" << Esc(err) << "\",\"sn\":\"" << Esc(EnvStr("JXG_SN", "local"))
          << "\",\"models\":[";

        // 模型数组：从 ModelsPayload 里截取 "models":[...] 片段
        const size_t mpos = models.find("\"models\":[");
        if (mpos != std::string::npos) {
            size_t end = models.rfind("]}");
            if (end != std::string::npos && end > mpos) {
                const std::string inner = models.substr(mpos + 10, end - (mpos + 10));
                o << inner;
            }
        }
        o << "],\"sessions\":[";
        for (size_t i = 0; i < cfgs.size(); ++i) {
            if (i) o << ',';
            const LiveSession *found = nullptr;
            for (const auto &s : live) if (s.slot == cfgs[i].slot) { found = &s; break; }
            o << SessionLiveJson(cfgs[i], found);
        }
        o << "],\"rules\":" << ([] {
            std::vector<Rule> rules;
            {
                std::lock_guard<std::mutex> lk(g_mu);
                rules = g_rules;
            }
            std::ostringstream r;
            r << '[';
            for (size_t i = 0; i < rules.size(); ++i) {
                if (i) r << ',';
                r << RuleJson(rules[i]);
            }
            r << ']';
            return r.str();
        })();

        int rp = 0;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            for (const auto &a : g_alarms) if (a.state == "new") ++rp;
        }
        o << ",\"alarms\":{\"pending\":" << rp << ",\"total\":";
        {
            std::lock_guard<std::mutex> lk(g_mu);
            o << g_alarms.size();
        }
        o << "},\"budget\":{\"running\":" << [&live] {
            int n = 0;
            for (const auto &s : live) if (s.running) ++n;
            return n;
        }() << "},\"ts\":" << Num(NowSec(), 3) << '}';
        Result r;
        r.body = o.str();
        return r;
    }

    if (path == root + "/state" && method == "GET") {
        std::string raw;
        if (!LocalHttp("GET", "/state", "", 2000, &raw)) {
            Result r = ErrResult(503, "yolo_node 未响应（127.0.0.1:9123）");
            return r;
        }
        Result r;
        r.body = raw;
        return r;
    }

    // ---- 模型管理 ----
    if (path == root + "/models" && method == "GET") {
        Result r;
        r.body = ModelsPayload();
        return r;
    }
    if (path == root + "/models/reload" && method == "POST") {
        std::vector<ModelEntry> models;
        std::string err;
        if (!FetchRegistry(&models, &err, true)) return ErrResult(503, err);
        Result r;
        r.body = ModelsPayload();
        return r;
    }
    if (path == root + "/models/register" && method == "POST") {
        JVal v;
        if (!ParseJson(body, &v) || v.type != JVal::OBJ) return ErrResult(400, "请求体不是 JSON 对象");
        const std::string name = v.s("name");
        const std::string id = v.s("model_id");
        if (!ValidFileName(name)) return ErrResult(400, "模型文件名只能包含字母、数字、点、下划线、短横线");
        if (!ValidModelId(id)) return ErrResult(400, "模型 id 不合法");
        std::vector<ModelEntry> models;
        std::string err;
        if (!FetchRegistry(&models, &err)) return ErrResult(503, err);
        for (const auto &m : models) {
            if (m.id == id) return ErrResult(409, "模型 id 已存在：" + id);
            if (m.file == name) return ErrResult(409, "模型文件名已存在：" + name);
        }
        std::error_code ec;
        if (!fs::exists(ModelsDir() + "/" + name, ec)) {
            return ErrResult(400, "模型文件尚未上传：" + name);
        }
        ModelEntry entry;
        entry.id = id;
        entry.file = name;
        entry.label = v.s("label", id);
        entry.task = v.s("task", "detect");
        entry.backend = v.s("backend", "rknn");
        entry.size = int(v.n("size", 640));
        entry.fps = v.n("fps", 5.0);
        if (const JVal *classes = v.find("classes"); classes && classes->type == JVal::ARR) {
            for (const auto &c : classes->arr) if (c.type == JVal::STR) entry.classes.push_back(c.str);
        }
        if (const JVal *disp = v.find("display_classes"); disp && disp->type == JVal::ARR) {
            for (const auto &c : disp->arr) if (c.type == JVal::NUM) entry.display.push_back(int(c.num));
        }
        if (entry.backend != "rknn" && entry.backend != "opencv_face") {
            return ErrResult(400, "backend 只支持 rknn / opencv_face");
        }
        if (!WriteSidecar(entry, &err)) return ErrResult(500, err);
        std::vector<ModelEntry> after;
        if (!FetchRegistry(&after, &err, true)) {
            std::error_code ec2;
            fs::remove(ModelsDir() + "/" + id + ".model.json", ec2);
            return ErrResult(503, "热加载失败：" + err);
        }
        Result r;
        r.status = 201;
        r.body = "{\"ok\":true,\"model\":" + ModelJson(entry, false, true, false, 0, true) + "}";
        return r;
    }
    if (path.rfind(root + "/models/", 0) == 0) {
        const std::string id = path.substr((root + "/models/").size());
        if (id.empty() || id.find('/') != std::string::npos) return ErrResult(404, "模型不存在");
        std::vector<ModelEntry> models;
        std::string err;
        if (!FetchRegistry(&models, &err)) return ErrResult(503, err);
        const ModelEntry *found = nullptr;
        for (const auto &m : models) if (m.id == id) { found = &m; break; }
        if (!found) return ErrResult(404, "模型不存在：" + id);
        const bool builtin = BuiltinIds().count(id) > 0;

        if (method == "DELETE") {
            if (builtin) return ErrResult(409, "内置模型不可删除（来自 config/models.json）");
            std::error_code ec;
            fs::remove(ModelsDir() + "/" + id + ".model.json", ec);
            bool shared = false;
            for (const auto &m : models) {
                if (m.id != id && m.file == found->file) { shared = true; break; }
            }
            if (!shared && !found->file.empty()) fs::remove(ModelsDir() + "/" + found->file, ec);
            std::vector<ModelEntry> after;
            if (!FetchRegistry(&after, &err, true)) return ErrResult(503, "热加载失败：" + err);
            Result r;
            r.body = "{\"ok\":true,\"deleted\":\"" + Esc(id) + "\"}";
            return r;
        }
        if (method == "POST") {
            JVal v;
            if (!ParseJson(body, &v) || v.type != JVal::OBJ) return ErrResult(400, "请求体不是 JSON 对象");
            ModelEntry entry = *found;
            const std::string new_id = v.s("model_id", entry.id);
            if (!ValidModelId(new_id)) return ErrResult(400, "模型 id 不合法");
            if (new_id != entry.id) {
                for (const auto &m : models) if (m.id == new_id) return ErrResult(409, "模型 id 已存在：" + new_id);
            }
            entry.id = new_id;
            entry.label = v.s("label", entry.label);
            entry.task = v.s("task", entry.task);
            const std::string backend = v.s("backend", entry.backend);
            if (backend != "rknn" && backend != "opencv_face") return ErrResult(400, "backend 只支持 rknn / opencv_face");
            entry.backend = backend;
            entry.size = int(v.n("size", entry.size));
            entry.fps = v.n("fps", entry.fps);
            if (const JVal *classes = v.find("classes"); classes && classes->type == JVal::ARR) {
                entry.classes.clear();
                for (const auto &c : classes->arr) if (c.type == JVal::STR) entry.classes.push_back(c.str);
            }
            if (const JVal *disp = v.find("display_classes"); disp && disp->type == JVal::ARR) {
                entry.display.clear();
                for (const auto &c : disp->arr) if (c.type == JVal::NUM) entry.display.push_back(int(c.num));
            }
            if (!WriteSidecar(entry, &err)) return ErrResult(500, err);
            if (new_id != id) {
                std::error_code ec;
                fs::remove(ModelsDir() + "/" + id + ".model.json", ec);
            }
            std::vector<ModelEntry> after;
            if (!FetchRegistry(&after, &err, true)) return ErrResult(503, "热加载失败：" + err);
            Result r;
            r.body = "{\"ok\":true,\"model\":" + ModelJson(entry, builtin, true, false, 0, true) + "}";
            return r;
        }
        return ErrResult(405, "method not allowed");
    }

    // ---- 算法布控（会话） ----
    if (path == root + "/sessions") {
        if (method == "GET") {
            std::vector<LiveSession> live;
            FetchState(&live, nullptr);
            std::vector<SessionCfg> cfgs;
            {
                std::lock_guard<std::mutex> lk(g_mu);
                cfgs = g_sessions;
            }
            std::ostringstream o;
            o << "{\"ok\":true,\"sessions\":[";
            for (size_t i = 0; i < cfgs.size(); ++i) {
                if (i) o << ',';
                const LiveSession *found = nullptr;
                for (const auto &s : live) if (s.slot == cfgs[i].slot) { found = &s; break; }
                o << SessionLiveJson(cfgs[i], found);
            }
            o << "]}";
            Result r;
            r.body = o.str();
            return r;
        }
        if (method == "POST") {
            JVal v;
            if (!ParseJson(body, &v) || v.type != JVal::OBJ) return ErrResult(400, "请求体不是 JSON 对象");
            SessionCfg cfg;
            cfg.slot = v.s("slot", v.s("name", "s1"));
            if (cfg.slot.size() != 2 || cfg.slot[0] != 's' || cfg.slot[1] < '1' || cfg.slot[1] > '4')
                return ErrResult(400, "会话槽位只能是 s1~s4");
            cfg.name = v.s("name", cfg.slot);
            cfg.model = v.s("model");
            cfg.confidence = std::max(0.01, std::min(0.99, v.n("confidence", 0.4)));
            cfg.fps = std::max(0.1, std::min(30.0, v.n("fps", 5.0)));
            cfg.enabled = v.t("enabled", true);
            if (const JVal *roi = v.find("roi"); roi && roi->type == JVal::ARR && roi->arr.size() >= 4) {
                for (int i = 0; i < 4; ++i) {
                    const JVal &item = roi->arr[size_t(i)];
                    cfg.roi[i] = item.type == JVal::NUM ? item.num : 0.0;
                }
            }
            if (cfg.model.empty()) return ErrResult(400, "必须选择模型");
            std::vector<ModelEntry> models;
            std::string err;
            if (!FetchRegistry(&models, &err)) return ErrResult(503, err);
            bool ok_model = false;
            for (const auto &m : models) if (m.id == cfg.model) { ok_model = true; break; }
            if (!ok_model) return ErrResult(400, "未知模型：" + cfg.model);
            {
                std::lock_guard<std::mutex> lk(g_mu);
                bool replaced = false;
                for (auto &item : g_sessions) {
                    if (item.slot == cfg.slot) { item = cfg; replaced = true; break; }
                }
                if (!replaced) g_sessions.push_back(cfg);
                SaveSessionsLocked();
            }
            g_last_cmd.erase(cfg.slot);
            SendCommand(cfg.enabled ? "start" : "stop", cfg);
            Result r;
            r.body = "{\"ok\":true,\"session\":" + SessionCfgJson(cfg) + "}";
            return r;
        }
        return ErrResult(405, "method not allowed");
    }
    if (path.rfind(root + "/sessions/", 0) == 0 && method == "POST") {
        const std::string rest = path.substr((root + "/sessions/").size());
        const size_t slash = rest.find('/');
        if (slash == std::string::npos || rest.substr(slash) != "/action")
            return ErrResult(404, "unknown session api");
        const std::string slot = rest.substr(0, slash);
        const std::string action = query.count("action") ? query.at("action") : "";
        if (slot.size() != 2 || slot[0] != 's' || slot[1] < '1' || slot[1] > '4')
            return ErrResult(400, "会话槽位只能是 s1~s4");
        if (action != "start" && action != "stop" && action != "remove")
            return ErrResult(400, "action 只支持 start / stop / remove");

        SessionCfg cfg;
        bool found = false;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            for (const auto &item : g_sessions) if (item.slot == slot) { cfg = item; found = true; break; }
            if (!found) {
                cfg.slot = slot;
                cfg.name = slot;
            }
            cfg.enabled = (action == "start");
            if (action == "remove") {
                g_sessions.erase(std::remove_if(g_sessions.begin(), g_sessions.end(),
                                                [&slot](const SessionCfg &c) { return c.slot == slot; }),
                                 g_sessions.end());
            } else if (!found) {
                g_sessions.push_back(cfg);
            } else {
                for (auto &item : g_sessions) if (item.slot == slot) item.enabled = cfg.enabled;
            }
            SaveSessionsLocked();
        }
        g_last_cmd.erase(slot);
        if (cfg.model.empty() && action == "start") return ErrResult(400, "该槽位尚未配置模型");
        const bool sent = SendCommand(action == "remove" ? "remove" : action, cfg);
        Result r;
        if (!sent && action != "remove") return ErrResult(503, "yolo_node 未响应");
        r.body = "{\"ok\":true,\"slot\":\"" + Esc(slot) + "\",\"action\":\"" + Esc(action) + "\"}";
        return r;
    }

    // ---- 告警规则 ----
    if (path == root + "/rules") {
        if (method == "GET") {
            Result r;
            r.body = RulesPayload();
            return r;
        }
        if (method == "POST") {
            JVal v;
            if (!ParseJson(body, &v) || v.type != JVal::OBJ) return ErrResult(400, "请求体不是 JSON 对象");
            Rule rule;
            rule.id = int(v.n("id", 0));
            rule.label = v.s("label", rule.id > 0 ? "规则 " + std::to_string(rule.id) : "新规则");
            if (const JVal *labels = v.find("labels"); labels && labels->type == JVal::ARR) {
                for (const auto &l : labels->arr) if (l.type == JVal::STR) rule.labels.push_back(l.str);
            }
            rule.min_conf = std::max(0.01, std::min(0.99, v.n("min_conf", 0.55)));
            rule.min_count = std::max(1, int(v.n("min_count", 1)));
            rule.cooldown_s = std::max(0, int(v.n("cooldown_s", 300)));
            rule.dwell_s = std::max(0, int(v.n("dwell_s", 0)));
            rule.level = LevelOk(v.s("level", "warn"));
            rule.enabled = v.t("enabled", true);
            {
                std::lock_guard<std::mutex> lk(g_mu);
                if (rule.id <= 0) {
                    int max_id = 0;
                    for (const auto &r : g_rules) max_id = std::max(max_id, r.id);
                    rule.id = max_id + 1;
                }
                bool replaced = false;
                for (auto &r : g_rules) if (r.id == rule.id) { r = rule; replaced = true; break; }
                if (!replaced) g_rules.push_back(rule);
                SaveRulesLocked();
            }
            Result r;
            r.body = "{\"ok\":true,\"rule\":" + RuleJson(rule) + "}";
            return r;
        }
        return ErrResult(405, "method not allowed");
    }
    if (path.rfind(root + "/rules/", 0) == 0 && method == "DELETE") {
        const std::string id = path.substr((root + "/rules/").size());
        const int rule_id = std::atoi(id.c_str());
        if (rule_id <= 0) return ErrResult(400, "规则 id 不合法");
        std::lock_guard<std::mutex> lk(g_mu);
        const size_t before = g_rules.size();
        g_rules.erase(std::remove_if(g_rules.begin(), g_rules.end(),
                                     [rule_id](const Rule &r) { return r.id == rule_id; }),
                      g_rules.end());
        if (g_rules.size() == before) return ErrResult(404, "规则不存在");
        SaveRulesLocked();
        Result r;
        r.body = "{\"ok\":true}";
        return r;
    }

    // ---- 告警中心 ----
    if (path == root + "/alarms" && method == "GET") {
        const AlarmQuery aq = ReadAlarmQuery(query);
        std::vector<Alarm> matches;
        int pending = 0;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            for (const auto &a : g_alarms) {
                if (!MatchAlarm(a, aq.hours, aq.state, aq.keyword)) continue;
                matches.push_back(a);
                if (a.state == "new") ++pending;
            }
        }
        const int total = int(matches.size());
        const int start = aq.page * aq.size;
        std::ostringstream o;
        o << "{\"ok\":true,\"total\":" << total << ",\"pending\":" << pending
          << ",\"page\":" << aq.page << ",\"size\":" << aq.size << ",\"items\":[";
        for (int i = start; i < total && i < start + aq.size; ++i) {
            if (i > start) o << ',';
            o << AlarmJson(matches[size_t(i)]);
        }
        o << "]}";
        Result r;
        r.body = o.str();
        return r;
    }
    if (path == root + "/alarms/summary" && method == "GET") {
        const AlarmQuery aq = ReadAlarmQuery(query);
        int pending = 0, total = 0, info = 0, warn = 0, alarm = 0, critical = 0;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            for (const auto &a : g_alarms) {
                if (!MatchAlarm(a, aq.hours, "", "")) continue;
                ++total;
                if (a.state == "new") ++pending;
                if (a.level == "info") ++info;
                else if (a.level == "warn") ++warn;
                else if (a.level == "alarm") ++alarm;
                else if (a.level == "critical") ++critical;
            }
        }
        std::ostringstream o;
        o << "{\"ok\":true,\"pending\":" << pending << ",\"total\":" << total
          << ",\"levels\":{\"info\":" << info << ",\"warn\":" << warn
          << ",\"alarm\":" << alarm << ",\"critical\":" << critical << "}}";
        Result r;
        r.body = o.str();
        return r;
    }
    if (path == root + "/alarms/export.csv" && method == "GET") {
        const AlarmQuery aq = ReadAlarmQuery(query);
        std::vector<Alarm> matches;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            for (const auto &a : g_alarms) {
                if (MatchAlarm(a, aq.hours, aq.state, aq.keyword)) matches.push_back(a);
            }
        }
        std::ostringstream o;
        o << "时间,标签,置信度,等级,状态,模型,会话,规则\n";
        for (const auto &a : matches) {
            o << CsvCell(TimeText(a.ts)) << ',' << CsvCell(a.label) << ',' << Num(a.score, 3) << ','
              << CsvCell(a.level) << ',' << CsvCell(a.state) << ',' << CsvCell(a.model) << ','
              << CsvCell(a.slot) << ',' << CsvCell(a.rule) << '\n';
        }
        Result r;
        r.raw = true;
        r.content_type = "text/csv; charset=utf-8";
        r.extra_header = "Content-Disposition: attachment; filename=\"yolo_alarms.csv\"\r\n";
        r.body = o.str();
        return r;
    }
    if (path == root + "/alarms/ack" && method == "POST") {
        JVal v;
        if (!ParseJson(body, &v) || v.type != JVal::OBJ) return ErrResult(400, "请求体不是 JSON 对象");
        std::set<std::string> ids;
        if (const JVal *arr = v.find("ids"); arr && arr->type == JVal::ARR) {
            for (const auto &item : arr->arr) if (item.type == JVal::STR) ids.insert(item.str);
        }
        int changed = 0;
        {
            std::lock_guard<std::mutex> lk(g_mu);
            for (auto &a : g_alarms) {
                if (ids.count(a.id) && a.state == "new") { a.state = "acked"; ++changed; }
            }
        }
        Result r;
        r.body = "{\"ok\":true,\"acked\":" + std::to_string(changed) + "}";
        return r;
    }
    if (path.rfind(root + "/alarms/", 0) == 0) {
        std::string rest = path.substr((root + "/alarms/").size());
        bool want_image = false;
        bool want_state = false;
        if (rest.size() > 6 && rest.compare(rest.size() - 6, 6, "/image") == 0) {
            want_image = true;
            rest = rest.substr(0, rest.size() - 6);
        } else if (rest.size() > 6 && rest.compare(rest.size() - 6, 6, "/state") == 0) {
            want_state = true;
            rest = rest.substr(0, rest.size() - 6);
        }
        const std::string id = rest;
        if (id.empty()) return ErrResult(404, "告警不存在");

        if (want_image) {
            std::string name;
            {
                std::lock_guard<std::mutex> lk(g_mu);
                for (const auto &a : g_alarms) if (a.id == id) { name = a.image; break; }
            }
            if (name.empty()) return ErrResult(404, "该告警没有证据图");
            const std::string path_file = EvidenceDir() + "/" + name;
            const std::string bytes = ReadAll(path_file);
            if (bytes.empty()) return ErrResult(404, "证据图文件不存在");
            Result r;
            r.raw = true;
            r.content_type = "image/jpeg";
            r.body = bytes;
            return r;
        }
        if (want_state) {
            if (method != "POST") return ErrResult(405, "method not allowed");
            const std::string state = query.count("state") ? query.at("state") : "";
            if (state != "new" && state != "acked" && state != "closed" && state != "false_positive")
                return ErrResult(400, "状态不合法");
            std::lock_guard<std::mutex> lk(g_mu);
            for (auto &a : g_alarms) {
                if (a.id == id) {
                    a.state = state;
                    Result r;
                    r.body = "{\"ok\":true,\"alarm\":" + AlarmJson(a) + "}";
                    return r;
                }
            }
            return ErrResult(404, "告警不存在");
        }
        if (method == "GET") {
            std::lock_guard<std::mutex> lk(g_mu);
            for (const auto &a : g_alarms) {
                if (a.id == id) {
                    Result r;
                    r.body = "{\"ok\":true,\"alarm\":" + AlarmJson(a) + "}";
                    return r;
                }
            }
            return ErrResult(404, "告警不存在");
        }
        return ErrResult(405, "method not allowed");
    }

    return ErrResult(404, "unknown yolo api");
}

}  // namespace yolo_api
