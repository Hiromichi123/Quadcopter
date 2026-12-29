#pragma once

namespace core {

// Position (m) and heading (rad) in the local world frame.
struct Target {
    float x{}, y{}, z{}, yaw{};

    constexpr Target() = default;
    constexpr Target(float x, float y, float z, float yaw = 0)
        : x(x), y(y), z(z), yaw(yaw) {}
};

} // namespace core
