#pragma once

#include <chrono>
#include <optional>

#include "core_2026/data/dvs_avoidance_context.hpp"

namespace core_2026 {

class IDvsAvoidProvider {
public:
    virtual ~IDvsAvoidProvider() = default;

    // Empty when no command was received within max_age on the monotonic clock.
    [[nodiscard]] virtual std::optional<DvsAvoidanceContext> get_dvs_avoidance_context(
        std::chrono::nanoseconds max_age) const = 0;
};

} // namespace core_2026
