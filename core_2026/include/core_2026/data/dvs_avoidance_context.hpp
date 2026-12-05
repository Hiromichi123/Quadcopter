#pragma once

#include "core_2026/data/sample_timing.hpp"
#include "core_2026/velocity.hpp"

namespace core_2026 {

// One event-driven avoidance recommendation from IDvsAvoidProvider. The
// consuming controller requests a fresh recommendation using the receive time.
struct DvsAvoidanceContext {
    Velocity command;
    SampleTiming timing;
};

} // namespace core_2026
