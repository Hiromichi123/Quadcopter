#pragma once

#include <chrono>
#include <optional>

#include "core/data/dvs_avoidance_context.hpp"

namespace core {

class IDvsAvoidProvider {
public:
    virtual ~IDvsAvoidProvider() = default;

    // Empty when no command was received within max_age on the monotonic clock.
    [[nodiscard]] virtual std::optional<DvsAvoidanceContext> get_dvs_avoidance_context(
        std::chrono::nanoseconds max_age) const = 0;
};

} // namespace core
