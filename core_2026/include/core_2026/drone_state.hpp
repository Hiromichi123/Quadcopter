#pragma once

namespace core_2026 {

// Position and linear velocity use the local world frame.
struct DroneState {
    float x{}, y{}, z{};     // m
    float vx{}, vy{}, vz{};  // m/s
    float roll{}, pitch{}, yaw{}; // rad
};

} // namespace core_2026
