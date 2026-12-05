#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// 作业交底语音播放(原 rl_briefing/briefing_player 的内嵌实现)。
//
// 只做本地播放与状态回报, 不依赖 ROS:
//   "<名称>" / "<a,b,c>" / "stop" / "list"
// 状态串与旧节点完全一致(playing:/done:/stopped/not found:/...),
// 由调用方发布到 /rl_briefing/status。
class BriefingAudioPlayer
{
public:
    using StatusFn = std::function<void(const std::string &)>;

    BriefingAudioPlayer(std::string audio_dir, std::string device,
                        int sample_rate, int channels, double gain,
                        StatusFn status);
    ~BriefingAudioPlayer();

    void HandleCommand(const std::string &raw);
    void StopPlayback();
    bool Playing() const { return playing_.load(); }

private:
    struct Pcm
    {
        int sample_rate = 0;
        std::vector<int16_t> mono;
    };

    std::string audio_dir_, device_;
    int sample_rate_ = 48000;
    int channels_ = 2;
    double gain_ = 2.0;
    StatusFn status_;

    std::mutex mtx_;
    std::thread worker_;
    std::atomic<uint64_t> gen_{0};
    std::atomic<bool> stop_{false};
    std::atomic<bool> playing_{false};

    void Publish(const std::string &s) const;
    void ListFiles() const;
    void PlaySequence(std::vector<std::string> names, uint64_t gen);
    bool PlayOne(const std::string &name, uint64_t gen, const std::string &tag);
    void ApplyGain(std::vector<int16_t> &pcm) const;
};
