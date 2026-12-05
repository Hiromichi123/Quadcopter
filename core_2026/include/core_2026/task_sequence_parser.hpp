#pragma once

#include <filesystem>
#include <iosfwd>

#include "core_2026/data/task_sequence.hpp"

namespace core_2026 {

// Parse and validate a complete task. Invalid JSON, unsupported versions,
// fields and platform/action combinations throw std::runtime_error.
[[nodiscard]] TaskSequence parse_task_sequence(std::istream& input);
[[nodiscard]] TaskSequence load_task_sequence(const std::filesystem::path& path);

} // namespace core_2026
