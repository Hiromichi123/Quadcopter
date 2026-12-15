#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace core {

// One AnalyzeScene result. Raw row runs are reduced once by the task adapter.
// The PID consumes observations at image time, not at the runner loop rate.
struct Instance {
    double x{}, y{};  // mask centroid, pixels
    std::uint32_t area{}, left{}, right{}, top{}, bottom{};
    bool covers_aim{};
};

struct SceneContext {
    std::int64_t stamp_ns{};
    std::string frame;
    std::uint32_t width{}, height{};
    std::vector<Instance> matches;
};

} // namespace core
