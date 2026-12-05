#pragma once

#include "core/data/sample_timing.hpp"
#include "core/velocity.hpp"

namespace core {

// One event-driven avoidance recommendation from IDvsAvoidProvider. The
// consuming controller requests a fresh recommendation using the receive time.
struct DvsAvoidanceContext {
    Velocity command;
    SampleTiming timing;
};

} // namespace core
