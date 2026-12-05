#pragma once

#include "core_2026/target.hpp"
#include "core_2026/velocity.hpp"

namespace core_2026 {

class ICommandPublisher {
public:
    virtual ~ICommandPublisher() = default;

    virtual void publish_position(const Target& target) = 0;
    virtual void publish_velocity(const Velocity& velocity) = 0;
};

} // namespace core_2026
