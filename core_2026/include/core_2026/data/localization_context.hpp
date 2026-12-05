#pragma once

#include <string>

#include "core_2026/data/sample_timing.hpp"
#include "core_2026/drone_state.hpp"

namespace core_2026 {

// One localization update from odometry or LiDAR, read from IStateProvider by
// control and arrival checks. Its update cadence belongs to the localization source.
struct LocalizationContext {
    DroneState state;
    SampleTiming timing;
    std::string frame_id; // Local world frame of the state.
};

} // namespace core_2026
