#pragma once

#include "core/target.hpp"
#include "core/velocity.hpp"

namespace core {

class ICommandPublisher {
public:
    virtual ~ICommandPublisher() = default;

    virtual void publish_position(const Target& target) = 0;
    virtual void publish_velocity(const Velocity& velocity) = 0;
};

} // namespace core
