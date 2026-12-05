#pragma once

#include <cstdint>
#include <string>

#include "core_2026/data/sample_timing.hpp"

namespace core_2026 {

struct VisionObservation {
    bool is_detected{};
    std::int32_t center_x{}, center_y{}; // pixels
    std::int32_t center_x_error{};       // pixels
    std::string label;
};

// One processed observation for IVisionProvider consumers. The source stamp can
// refer to its camera frame. A valid observation can report no detection.
struct VisionContext {
    VisionObservation observation;
    SampleTiming timing;
    std::string frame_id; // Frame of the originating camera.
};

} // namespace core_2026
