#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "core_2026/data/task_sequence.hpp"

namespace mission_runner {

using core_2026::GoToTargetStep;
using core_2026::LandStep;
using core_2026::TakeoffStep;
using core_2026::TrackVelocityStep;

using MissionStep = std::variant<TakeoffStep, GoToTargetStep, TrackVelocityStep, LandStep>;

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
