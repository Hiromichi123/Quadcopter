#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "core/data/task_sequence.hpp"

namespace mission_runner {

using core::GoToTargetStep;
using core::LandStep;
using core::TakeoffStep;
using core::TrackVelocityStep;

using MissionStep = std::variant<TakeoffStep, GoToTargetStep, TrackVelocityStep, LandStep, core::VisualStep>;

struct MissionPlan {
    std::string id;
    std::vector<MissionStep> steps;
};

// Initialized once from the validated JSON plan. The mission loop owns the
// cursor, and the step executor only reads the context for the active step.
class MissionContext {
public:
    explicit MissionContext(MissionPlan plan) : plan_(std::move(plan)) {}

    [[nodiscard]] const MissionPlan& plan() const { return plan_; }
    [[nodiscard]] std::size_t step_index() const { return index_; }
    [[nodiscard]] bool complete() const { return index_ == plan_.steps.size(); }
    [[nodiscard]] const MissionStep& current_step() const { return plan_.steps.at(index_); }

    [[nodiscard]] std::string task_id(std::size_t index) const {
        return plan_.id + "/" + std::to_string(index + 1);
    }

    void advance() {
        if (!complete()) {
            ++index_;
        }
    }

private:
    MissionPlan plan_;
    std::size_t index_{};
};

} // namespace mission_runner
