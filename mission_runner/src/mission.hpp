#pragma once

#include <filesystem>

#include "data/mission_context.hpp"

namespace mission_runner {

MissionPlan parse_mission(const std::filesystem::path& path);

} // namespace mission_runner
