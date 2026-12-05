#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

// 离线语音转写(原 rl_briefing/asr_node.py 的内嵌实现)。
// ALSA 采集走 arecord 子进程, 识别走 Vosk C API, 话题契约保持不变:
//   /rl_asr/control start|stop|status
//   /rl_asr/text, /rl_asr/partial, /rl_asr/status
class AsrEngine
{
public:
    struct Callbacks
    {
        std::function<void(const std::string &)> text;
        std::function<void(const std::string &)> partial;
        std::function<void(const std::string &)> status;
    };

    AsrEngine(std::string model_path, std::string device, int sample_rate,
              int min_text_chars, bool set_mic_volume, std::string mixer_card,
              std::string mic_control, int mic_volume, Callbacks cb);
    ~AsrEngine();

    void Start(const std::string &reason = "");
    void Stop();
    void PublishStatus() const;
    std::string State() const;

private:
    std::string model_path_, device_, mixer_card_, mic_control_;
    int sample_rate_ = 16000;
    int min_text_chars_ = 2;
    bool set_mic_volume_ = true;
    int mic_volume_ = 100;
    Callbacks cb_;

    mutable std::mutex state_mu_;
    std::string state_ = "stopped";

    std::mutex lifecycle_mu_;
    std::thread reader_;
    std::atomic<bool> desired_{false};
    std::atomic<bool> stop_event_{false};
    std::atomic<int> child_pid_{-1};

    void SetState(const std::string &s);
    bool EnsureModel();
    void EnsureMicVolume();
    void ReaderLoop();
    void PublishPartial(const std::string &s) const;
    void PublishText(const std::string &s) const;
};
