#include "asr_engine.hpp"

#include "vosk_api.h"

#include <fcntl.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <vector>

namespace {

bool IsCjk(char32_t cp)
{
    return (cp >= 0x3400 && cp <= 0x4DBF) || (cp >= 0x4E00 && cp <= 0x9FFF);
}

// UTF-8 解码一个码点; 失败返回 0xFFFD 并前进 1 字节。
char32_t NextCp(const std::string &s, size_t *i)
{
    const unsigned char c = static_cast<unsigned char>(s[*i]);
    auto at = [&](size_t k) -> unsigned char {
        return *i + k < s.size() ? static_cast<unsigned char>(s[*i + k]) : 0;
    };
    if (c < 0x80) { ++*i; return c; }
    if ((c & 0xE0) == 0xC0) { *i += 2; return ((c & 0x1F) << 6) | (at(1) & 0x3F); }
    if ((c & 0xF0) == 0xE0) {
        *i += 3;
        return ((c & 0x0F) << 12) | ((at(1) & 0x3F) << 6) | (at(2) & 0x3F);
    }
    if ((c & 0xF8) == 0xF0) {
        *i += 4;
        return ((c & 0x07) << 18) | ((at(1) & 0x3F) << 12) |
               ((at(2) & 0x3F) << 6) | (at(3) & 0x3F);
    }
    *i += 1;
    return 0xFFFD;
}

// Vosk 中文按字/词用空格分隔; 只去掉两个汉字之间的空格。
std::string CleanText(const std::string &in)
{
    std::vector<char32_t> cps;
    for (size_t i = 0; i < in.size();) cps.push_back(NextCp(in, &i));

    std::vector<char32_t> out;
    for (size_t k = 0; k < cps.size(); ++k) {
        if (cps[k] == U' ' && !out.empty() && k + 1 < cps.size() &&
            IsCjk(out.back()) && IsCjk(cps[k + 1]))
            continue;
        out.push_back(cps[k]);
    }
    // 去掉首尾空白
    size_t a = 0, b = out.size();
    while (a < b && (out[a] == U' ' || out[a] == U'\n' || out[a] == U'\r' || out[a] == U'\t')) ++a;
    while (b > a && (out[b - 1] == U' ' || out[b - 1] == U'\n' ||
                     out[b - 1] == U'\r' || out[b - 1] == U'\t')) --b;

    std::string res;
    for (size_t k = a; k < b; ++k) {
        const char32_t cp = out[k];
        if (cp < 0x80) {
            res += static_cast<char>(cp);
        } else if (cp < 0x800) {
            res += static_cast<char>(0xC0 | (cp >> 6));
            res += static_cast<char>(0x80 | (cp & 0x3F));
        } else if (cp < 0x10000) {
            res += static_cast<char>(0xE0 | (cp >> 12));
            res += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            res += static_cast<char>(0x80 | (cp & 0x3F));
        } else {
            res += static_cast<char>(0xF0 | (cp >> 18));
            res += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
            res += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            res += static_cast<char>(0x80 | (cp & 0x3F));
        }
    }
    // 连续空格压成一个
    std::string squeezed;
    bool prev_space = false;
    for (char ch : res) {
        const bool sp = ch == ' ';
        if (sp && prev_space) continue;
        squeezed += ch;
        prev_space = sp;
    }
    return squeezed;
}

size_t CountCps(const std::string &s)
{
    size_t n = 0;
    for (size_t i = 0; i < s.size();) { NextCp(s, &i); ++n; }
    return n;
}

// 从 Vosk 的 JSON 结果里取字符串字段(仅 text/partial, 内容不含复杂转义)。
std::string JsonText(const char *json, const char *key)
{
    if (!json) return {};
    const std::string s(json);
    const std::string pat = std::string("\"") + key + "\"";
    size_t p = s.find(pat);
    if (p == std::string::npos) return {};
    p = s.find(':', p + pat.size());
    if (p == std::string::npos) return {};
    p = s.find('"', p);
    if (p == std::string::npos) return {};
    ++p;
    std::string out;
    for (; p < s.size(); ++p) {
        if (s[p] == '\\' && p + 1 < s.size()) {
            const char n = s[++p];
            if (n == 'n') out += '\n';
            else if (n == 't') out += '\t';
            else if (n == 'r') out += '\r';
            else out += n;
        } else if (s[p] == '"') {
            break;
        } else {
            out += s[p];
        }
    }
    return out;
}

int RunCmd(const std::vector<std::string> &argv)
{
    const pid_t pid = ::fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        int devnull = ::open("/dev/null", O_RDWR);
        if (devnull >= 0) {
            ::dup2(devnull, STDOUT_FILENO);
            ::dup2(devnull, STDERR_FILENO);
            if (devnull > 2) ::close(devnull);
        }
        std::vector<char *> cargv;
        for (auto &a : argv) cargv.push_back(const_cast<char *>(a.c_str()));
        cargv.push_back(nullptr);
        ::execv(cargv[0], cargv.data());
        ::_exit(127);
    }
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0) return -1;
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

VoskModel *g_model = nullptr;
std::mutex g_model_mu;

}  // namespace

AsrEngine::AsrEngine(std::string model_path, std::string device, int sample_rate,
                     int min_text_chars, bool set_mic_volume, std::string mixer_card,
                     std::string mic_control, int mic_volume, Callbacks cb)
    : model_path_(std::move(model_path)), device_(std::move(device)),
      mixer_card_(std::move(mixer_card)), mic_control_(std::move(mic_control)),
      sample_rate_(sample_rate), min_text_chars_(min_text_chars),
      set_mic_volume_(set_mic_volume), mic_volume_(mic_volume), cb_(std::move(cb))
{
}

AsrEngine::~AsrEngine()
{
    Stop();
    std::lock_guard<std::mutex> lk(lifecycle_mu_);
    if (reader_.joinable()) reader_.join();
    std::lock_guard<std::mutex> mg(g_model_mu);
    if (g_model) {
        vosk_model_free(g_model);
        g_model = nullptr;
    }
}

void AsrEngine::SetState(const std::string &s)
{
    bool changed = false;
    {
        std::lock_guard<std::mutex> g(state_mu_);
        changed = s != state_;
        state_ = s;
    }
    if (changed) {
        std::cout << "[asr] [status] " << s << std::endl;
        if (cb_.status) cb_.status(s);
    }
}

std::string AsrEngine::State() const
{
    std::lock_guard<std::mutex> g(state_mu_);
    return state_;
}

void AsrEngine::PublishStatus() const
{
    if (cb_.status) cb_.status(State());
}

void AsrEngine::PublishText(const std::string &s) const
{
    if (cb_.text) cb_.text(s);
}

void AsrEngine::PublishPartial(const std::string &s) const
{
    if (cb_.partial) cb_.partial(s);
}

bool AsrEngine::EnsureModel()
{
    std::lock_guard<std::mutex> g(g_model_mu);
    if (g_model) return true;
    struct stat st{};
    if (::stat(model_path_.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) {
        SetState("error: model not found: " + model_path_);
        return false;
    }
    vosk_set_log_level(-1);
    g_model = vosk_model_new(model_path_.c_str());
    if (!g_model) {
        SetState("error: model load failed: " + model_path_);
        return false;
    }
    std::cout << "[asr] Vosk 模型已加载: " << model_path_ << std::endl;
    return true;
}

void AsrEngine::EnsureMicVolume()
{
    if (!set_mic_volume_) return;
    const std::string vol = std::to_string(mic_volume_) + "%";
    const int rc = RunCmd({"/usr/bin/amixer", "-c", mixer_card_, "sset", mic_control_, vol});
    if (rc != 0)
        std::cerr << "[asr] 设置麦克风音量失败(" << mixer_card_ << "/" << mic_control_ << ")"
                  << std::endl;
}

void AsrEngine::Start(const std::string &reason)
{
    std::lock_guard<std::mutex> lk(lifecycle_mu_);
    if (!EnsureModel()) return;
    if (reader_.joinable()) {
        desired_ = false;
        stop_event_ = true;
        const int pid = child_pid_.load();
        if (pid > 0) ::kill(pid, SIGTERM);
        reader_.join();
    }
    desired_ = true;
    stop_event_ = false;
    reader_ = std::thread([this] { ReaderLoop(); });
    std::cout << "[asr] 开始聆听" << (reason.empty() ? "" : "（" + reason + "）") << std::endl;
}

void AsrEngine::Stop()
{
    std::lock_guard<std::mutex> lk(lifecycle_mu_);
    desired_ = false;
    stop_event_ = true;
    const int pid = child_pid_.load();
    if (pid > 0) ::kill(pid, SIGTERM);
    SetState("stopped");
    PublishPartial("");
}

void AsrEngine::ReaderLoop()
{
    double backoff = 1.0;
    while (!stop_event_.load() && desired_.load()) {
        int pipefd[2];
        if (::pipe(pipefd) != 0) {
            SetState("error: arecord pipe failed");
            break;
        }
        const pid_t pid = ::fork();
        if (pid == 0) {
            ::close(pipefd[0]);
            ::dup2(pipefd[1], STDOUT_FILENO);
            if (pipefd[1] > 2) ::close(pipefd[1]);
            int devnull = ::open("/dev/null", O_RDWR);
            if (devnull >= 0) {
                ::dup2(devnull, STDERR_FILENO);
                if (devnull > 2) ::close(devnull);
            }
            const std::string rate = std::to_string(sample_rate_);
            std::vector<std::string> args = {
                "/usr/bin/arecord", "-q", "-D", device_, "-f", "S16_LE",
                "-r", rate, "-c", "1", "-t", "raw"};
            std::vector<char *> cargv;
            for (auto &a : args) cargv.push_back(const_cast<char *>(a.c_str()));
            cargv.push_back(nullptr);
            ::execv(cargv[0], cargv.data());
            ::_exit(127);
        }
        ::close(pipefd[1]);
        if (pid < 0) {
            ::close(pipefd[0]);
            SetState("error: arecord start failed");
            std::this_thread::sleep_for(std::chrono::seconds(1));
            continue;
        }
        child_pid_ = pid;
        EnsureMicVolume();
        VoskRecognizer *rec = vosk_recognizer_new(g_model, static_cast<float>(sample_rate_));
        if (!rec) {
            ::close(pipefd[0]);
            ::kill(pid, SIGTERM);
            ::waitpid(pid, nullptr, 0);
            child_pid_ = -1;
            SetState("error: recognizer create failed");
            break;
        }
        SetState("listening");
        backoff = 1.0;

        auto last_partial_at = std::chrono::steady_clock::now();
        std::string last_partial;
        char buf[4000];
        while (!stop_event_.load() && desired_.load()) {
            const ssize_t n = ::read(pipefd[0], buf, sizeof(buf));
            if (n <= 0) break;
            const int final = vosk_recognizer_accept_waveform(rec, buf, static_cast<int>(n));
            if (final) {
                const std::string text = CleanText(JsonText(vosk_recognizer_result(rec), "text"));
                if (!text.empty() && CountCps(text) >= static_cast<size_t>(min_text_chars_))
                    PublishText(text);
                if (!last_partial.empty()) PublishPartial("");
                last_partial.clear();
            } else {
                const auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration<double>(now - last_partial_at).count() >= 0.3) {
                    last_partial_at = now;
                    std::string part = CleanText(JsonText(vosk_recognizer_partial_result(rec), "partial"));
                    if (part != last_partial) {
                        last_partial = part;
                        PublishPartial(part);
                    }
                }
            }
        }
        ::close(pipefd[0]);
        ::kill(pid, SIGTERM);
        int status = 0;
        ::waitpid(pid, &status, 0);
        child_pid_ = -1;
        vosk_recognizer_free(rec);

        if (stop_event_.load() || !desired_.load()) break;
        const int rc = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        SetState("error: arecord exited rc=" + std::to_string(rc));
        std::this_thread::sleep_for(std::chrono::milliseconds(
            static_cast<int>(backoff * 1000)));
        backoff = std::min(backoff * 2.0, 10.0);
    }
    PublishPartial("");
    if (!desired_.load()) SetState("stopped");
}
