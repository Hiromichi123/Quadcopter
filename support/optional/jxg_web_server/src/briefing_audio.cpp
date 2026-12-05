#include "briefing_audio.hpp"

#include <alsa/asoundlib.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace fs = std::filesystem;

namespace {

bool LoadWavMono(const std::string &path, int *rate, std::vector<int16_t> *mono)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    auto read_u16 = [&f]() -> uint16_t {
        uint16_t v = 0;
        f.read(reinterpret_cast<char *>(&v), 2);
        return v;
    };
    auto read_u32 = [&f]() -> uint32_t {
        uint32_t v = 0;
        f.read(reinterpret_cast<char *>(&v), 4);
        return v;
    };
    char riff[4];
    f.read(riff, 4);
    if (std::string(riff, 4) != "RIFF") return false;
    read_u32();
    char wave[4];
    f.read(wave, 4);
    if (std::string(wave, 4) != "WAVE") return false;

    uint16_t channels = 1, bits = 16;
    uint32_t sr = 48000;
    std::vector<char> data;
    while (f) {
        char id[4];
        f.read(id, 4);
        if (!f) break;
        const uint32_t size = read_u32();
        const std::string cid(id, 4);
        if (cid == "fmt ") {
            read_u16();
            channels = read_u16();
            sr = read_u32();
            read_u32();
            read_u16();
            bits = read_u16();
        } else if (cid == "data") {
            data.resize(size);
            f.read(data.data(), static_cast<std::streamsize>(size));
        } else {
            f.seekg(static_cast<std::streamoff>(size), std::ios::cur);
        }
    }
    if (bits != 16 || data.empty()) return false;

    const size_t n = data.size() / 2;
    std::vector<int16_t> samples(n);
    std::memcpy(samples.data(), data.data(), n * 2);
    mono->clear();
    if (channels <= 1) {
        *mono = std::move(samples);
    } else {
        mono->reserve(n / channels);
        for (size_t i = 0; i < n; i += channels) mono->push_back(samples[i]);
    }
    *rate = static_cast<int>(sr);
    return !mono->empty();
}

std::vector<int16_t> ResampleMono(const std::vector<int16_t> &in, int src_sr, int dst_sr)
{
    if (src_sr == dst_sr || in.empty()) return in;
    const double ratio = static_cast<double>(dst_sr) / src_sr;
    const size_t n_out = static_cast<size_t>(in.size() * ratio);
    std::vector<int16_t> out(n_out);
    for (size_t i = 0; i < n_out; ++i) {
        const double pos = i / ratio;
        const size_t i0 = static_cast<size_t>(pos);
        const size_t i1 = std::min(i0 + 1, in.size() - 1);
        const double frac = pos - static_cast<double>(i0);
        const double v = in[i0] * (1.0 - frac) + in[i1] * frac;
        out[i] = static_cast<int16_t>(v);
    }
    return out;
}

std::vector<std::string> SplitScenes(const std::string &s)
{
    std::vector<std::string> out;
    size_t i = 0;
    while (i <= s.size()) {
        size_t j = s.find(',', i);
        if (j == std::string::npos) j = s.size();
        std::string t = s.substr(i, j - i);
        while (!t.empty() && std::isspace(static_cast<unsigned char>(t.front()))) t.erase(t.begin());
        while (!t.empty() && std::isspace(static_cast<unsigned char>(t.back()))) t.pop_back();
        if (!t.empty()) out.push_back(t);
        i = j + 1;
    }
    return out;
}

std::string Join(const std::vector<std::string> &v)
{
    std::string out;
    for (size_t i = 0; i < v.size(); ++i) {
        if (i) out += ",";
        out += v[i];
    }
    return out;
}

}  // namespace

BriefingAudioPlayer::BriefingAudioPlayer(std::string audio_dir, std::string device,
                                         int sample_rate, int channels, double gain,
                                         StatusFn status)
    : audio_dir_(std::move(audio_dir)), device_(std::move(device)),
      sample_rate_(sample_rate), channels_(channels), gain_(gain), status_(std::move(status))
{
}

BriefingAudioPlayer::~BriefingAudioPlayer()
{
    StopPlayback();
    std::lock_guard<std::mutex> lk(mtx_);
    if (worker_.joinable()) worker_.join();
}

void BriefingAudioPlayer::Publish(const std::string &s) const
{
    if (status_) status_(s);
}

void BriefingAudioPlayer::StopPlayback()
{
    stop_ = true;
    playing_ = false;
    ++gen_;  // 让当前 worker 的完成回调失效
}

void BriefingAudioPlayer::HandleCommand(const std::string &raw)
{
    std::string cmd = raw;
    while (!cmd.empty() && (cmd.back() == ' ' || cmd.back() == '\n' ||
                            cmd.back() == '\r' || cmd.back() == '\t')) cmd.pop_back();
    while (!cmd.empty() && (cmd.front() == ' ' || cmd.front() == '\t')) cmd.erase(cmd.begin());
    if (cmd.empty()) return;

    if (cmd == "stop") {
        StopPlayback();
        Publish("stopped");
        return;
    }
    if (cmd == "list") {
        ListFiles();
        return;
    }
    const std::vector<std::string> names = SplitScenes(cmd);
    if (names.empty()) return;

    std::lock_guard<std::mutex> lk(mtx_);
    const uint64_t gen = ++gen_;
    stop_ = true;  // 让旧线程退出
    if (worker_.joinable()) worker_.join();
    stop_ = false;
    worker_ = std::thread([this, names, gen] { PlaySequence(names, gen); });
}

void BriefingAudioPlayer::ListFiles() const
{
    std::string out = "audio list:";
    std::error_code ec;
    if (!fs::is_directory(audio_dir_, ec)) {
        Publish("audio_dir not found: " + audio_dir_);
        return;
    }
    for (const auto &e : fs::directory_iterator(audio_dir_)) {
        if (e.path().extension() == ".wav") out += " " + e.path().stem().string();
    }
    Publish(out);
}

void BriefingAudioPlayer::PlaySequence(std::vector<std::string> names, uint64_t gen)
{
    playing_ = true;
    const size_t total = names.size();
    size_t played = 0;
    for (size_t k = 0; k < total; ++k) {
        if (stop_.load() || gen != gen_.load()) { playing_ = false; return; }
        const std::string tag = total > 1
            ? names[k] + " (" + std::to_string(k + 1) + "/" + std::to_string(total) + ")"
            : names[k];
        if (PlayOne(names[k], gen, tag)) ++played;
    }
    playing_ = false;
    if (gen != gen_.load() || stop_.load()) return;
    if (played == 0) {
        Publish("nothing played: " + Join(names));
    } else {
        Publish(total > 1 ? "done: " + Join(names) : "done: " + names[0]);
    }
}

bool BriefingAudioPlayer::PlayOne(const std::string &name_in, uint64_t gen,
                                  const std::string &tag)
{
    std::string name = name_in;
    if (name.size() > 4 && name.substr(name.size() - 4) == ".wav")
        name = name.substr(0, name.size() - 4);
    const fs::path wav = fs::path(audio_dir_) / (name + ".wav");
    if (!fs::exists(wav)) {
        Publish("not found: " + name);
        return false;
    }

    int src_sr = 0;
    std::vector<int16_t> mono;
    if (!LoadWavMono(wav.string(), &src_sr, &mono)) {
        Publish("wav load failed: " + name);
        return false;
    }
    if (stop_.load() || gen != gen_.load()) return false;

    std::vector<int16_t> pcm = ResampleMono(mono, src_sr, sample_rate_);
    ApplyGain(pcm);

    snd_pcm_t *pcm_dev = nullptr;
    if (snd_pcm_open(&pcm_dev, device_.c_str(), SND_PCM_STREAM_PLAYBACK, 0) < 0) {
        pcm_dev = nullptr;
        Publish("audio open failed: " + device_);
        return false;
    }
    if (snd_pcm_set_params(pcm_dev, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED,
                           channels_, sample_rate_, 1, 100000) < 0) {
        snd_pcm_close(pcm_dev);
        Publish("audio open failed: " + device_);
        return false;
    }

    Publish("playing: " + tag);

    std::vector<int16_t> interleaved;
    if (channels_ > 1) interleaved.resize(1024 * static_cast<size_t>(channels_));
    const size_t period = 1024;
    size_t pos = 0;
    bool ok = true;
    while (pos < pcm.size()) {
        if (stop_.load() || gen != gen_.load()) {
            snd_pcm_drop(pcm_dev);
            ok = false;
            break;
        }
        const size_t n = std::min(period, pcm.size() - pos);
        snd_pcm_sframes_t w;
        if (channels_ == 1) {
            w = snd_pcm_writei(pcm_dev, pcm.data() + pos, static_cast<snd_pcm_uframes_t>(n));
        } else {
            for (size_t i = 0; i < n; ++i)
                for (int c = 0; c < channels_; ++c)
                    interleaved[i * channels_ + c] = pcm[pos + i];
            w = snd_pcm_writei(pcm_dev, interleaved.data(), static_cast<snd_pcm_uframes_t>(n));
        }
        if (w < 0) {
            w = snd_pcm_recover(pcm_dev, w, 1);
            if (w < 0) { ok = false; break; }
            continue;
        }
        pos += static_cast<size_t>(w);
    }
    if (ok) snd_pcm_drain(pcm_dev);
    snd_pcm_close(pcm_dev);

    if (gen == gen_.load() && !stop_.load() && !ok)
        Publish("interrupted: " + name);
    return ok;
}

void BriefingAudioPlayer::ApplyGain(std::vector<int16_t> &pcm) const
{
    if (gain_ <= 0.0 || std::abs(gain_ - 1.0) < 1e-6) return;
    constexpr double kFull = 32767.0;
    constexpr double kThr = 0.90;
    const double kn = 1.0 - kThr;
    for (int16_t &s : pcm) {
        double x = s / kFull * gain_;
        const double a = std::abs(x);
        if (a > kThr) x = std::copysign(kThr + kn * std::tanh((a - kThr) / kn), x);
        s = static_cast<int16_t>(std::lround(std::clamp(x, -1.0, 1.0) * kFull));
    }
}
