#include "mission.hpp"

#include <stdexcept>
#include <type_traits>
#include <utility>

#include "core_2026/task_sequence_parser.hpp"

namespace mission_runner {

MissionPlan parse_mission(const std::filesystem::path& path) {
    auto sequence = core_2026::load_task_sequence(path);
    if (sequence.platform != core_2026::TaskPlatform::Aircraft) {
        throw std::runtime_error("mission_runner only executes aircraft task sequences");
    }

    MissionPlan mission{std::move(sequence.id), {}};
    mission.steps.reserve(sequence.steps.size());
    for (const auto& step : sequence.steps) {
        const auto adapt = [&mission](const auto& command) {
            if constexpr (std::is_constructible_v<MissionStep, decltype(command)>) {
                mission.steps.emplace_back(command);
            } else {
                const auto index = std::to_string(mission.steps.size() + 1);
                throw std::runtime_error("step " + index + ": action is not implemented by the current flight runner");
            }
        };
        std::visit(adapt, step);
    }
    return mission;
}

} // namespace mission_runner
