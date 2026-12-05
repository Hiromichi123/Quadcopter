#pragma once

namespace core_2026 {

// Position (m) and heading (rad) in the local world frame.
struct Target {
    float x{}, y{}, z{}, yaw{};
};

} // namespace core_2026
