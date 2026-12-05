#pragma once

#include <chrono>
#include <optional>

namespace core_2026 {

// Used by localization, vision and DVS providers to carry the time of one sample.
// source_stamp uses the upstream clock. received_at uses a local monotonic clock
// for age checks and must be recorded by the receiving adapter.
struct SampleTiming {
    std::chrono::steady_clock::time_point received_at;
    std::optional<std::chrono::nanoseconds> source_stamp;
};

} // namespace core_2026
