#pragma once

namespace core {

// Linear components in m/s and angular components in rad/s.
// The caller and adapter must use the same command frame.
struct Velocity {
    float vx{}, vy{}, vz{};
    float yaw_rate{}, pitch_rate{}, roll_rate{};

    constexpr Velocity() = default;
    constexpr Velocity(float x, float y, float z, float yaw = 0, float pitch = 0, float roll = 0)
        : vx(x), vy(y), vz(z), yaw_rate(yaw), pitch_rate(pitch), roll_rate(roll) {}
};

} // namespace core
