#pragma once

namespace core {

// Position (m) and heading (rad) in the local world frame.
struct Target {
    float x{}, y{}, z{}, yaw{};
};

} // namespace core
