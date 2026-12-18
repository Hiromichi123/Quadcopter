#pragma once

#include <array>
#include <optional>
#include <vector>

#include "core/data/scene_context.hpp"
#include "core/data/task_sequence.hpp"

namespace core {

// Rectified nadir camera, image top = body forward, image right = body right.
// The image dimensions and optical frame identify the calibrated stream.
struct CameraModel {
    std::string frame;
    int width{}, height{};
    double fx{}, fy{}, cx{}, cy{};
    void validate() const;
};

struct ServoConfig {
    double kp{0.45}, ki{0.02}, kd{0.04};
    double max_speed{0.25}, tolerance{0.025}, pulse_sec{0.1};
    double max_jump{0.18}, max_age_sec{0.5};
    int stable_frames{3};
    void validate() const;
};

Instance measure_mask(const std::vector<std::uint32_t>& runs, unsigned width, unsigned height,
                      double aim_x, double aim_y);

const Instance& select_target(const SceneContext& scene, Selection selector);

// Returns nullptr on loss. Multiple plausible associations fail closed.
const Instance* associate_target(const Instance& previous, const SceneContext& scene, double max_jump);

class VisualServo {
public:
    VisualServo(CameraModel camera, ServoConfig config, Selection selector, bool landing);
    // Empty command means the target has been stable for enough distinct frames.
    std::optional<TrackVelocityStep> update(const SceneContext& scene);

private:
    struct Axis {
        double integral{}, last_error{};
        double update(double error, double dt, const ServoConfig& config);
    };
    CameraModel camera_;
    ServoConfig config_;
    Selection selector_;
    bool landing_;
    std::optional<Instance> last_;
    std::int64_t stamp_{};
    int stable_{};
    Axis forward_, left_;
};

std::array<GoToTargetStep, 3> plan_bypass(const Instance& marker, const CameraModel& camera,
                                        const Target& pose, double ground_z, const VisualStep& step);

} // namespace core
