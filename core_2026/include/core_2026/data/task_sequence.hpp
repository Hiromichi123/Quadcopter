#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "core_2026/target.hpp"
#include "core_2026/velocity.hpp"

namespace core_2026 {

// A platform profile selects the actions accepted by the parser. Hardware
// adapters check their own frames, limits and readiness at execution time.
enum class TaskPlatform {
    PwmDifferential,
    Quadruped,
    Aircraft,
};

struct TakeoffStep {
    float target_altitude;
    float timeout_sec;
};

struct GoToTargetStep {
    Target target;
    float timeout_sec;
    float stable_time_sec;
};

struct TrackVelocityStep {
    Velocity velocity;
    float duration_sec;
};

struct LandStep {
    float timeout_sec;
};

struct DriveToStep {
    float x;
    float y;
    std::optional<float> yaw; // Omitted when final heading is unconstrained.
    std::string frame_id;
    float timeout_sec;
};

struct DriveVelocityStep {
    float vx;
    float vy;
    float yaw_rate;
    float duration_sec;
};

struct CheckStandStep {
    float timeout_sec;
};

enum class QuadrupedPosture { Standing, Locomotion, Resting };

struct SetPostureStep {
    QuadrupedPosture posture;
    std::optional<float> settle_sec;
};

struct WaitStep {
    float duration_sec;
};

struct DetectRegionStep {
    std::uint16_t region_id;
};

using TaskStep = std::variant<TakeoffStep, GoToTargetStep, TrackVelocityStep, LandStep,
                             DriveToStep, DriveVelocityStep, CheckStandStep, SetPostureStep,
                             WaitStep, DetectRegionStep>;

// Validated input for a task consumer. A running executor owns its cursor and
// runtime context separately. This object itself does not dispatch commands.
struct TaskSequence {
    static constexpr int schema_version = 1;
    std::string id;
    TaskPlatform platform;
    std::vector<TaskStep> steps;
};

} // namespace core_2026
