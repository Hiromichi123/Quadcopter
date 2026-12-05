#pragma once

namespace core {

// Linear components in m/s and angular components in rad/s.
// The caller and adapter must use the same command frame.
struct Velocity {
    float vx{}, vy{}, vz{};
    float yaw_rate{}, pitch_rate{}, roll_rate{};
};

} // namespace core
