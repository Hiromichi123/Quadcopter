#pragma once

#include "core/target.hpp"
#include "core/velocity.hpp"

namespace core {

class ICommandPublisher {
public:
    virtual ~ICommandPublisher() = default;

    // Position and velocity commands use the local world frame.
    virtual bool uses_planar_position_control() const { return false; }
    virtual void publish_position(const Target& target) = 0;
    virtual void publish_velocity(const Velocity& velocity) = 0;
};

} // namespace core
