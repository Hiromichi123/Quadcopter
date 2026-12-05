#pragma once

#include <filesystem>
#include <iosfwd>

#include "core/data/task_sequence.hpp"

namespace core {

// Parse and validate a complete task. Invalid JSON, unsupported versions,
// fields and platform/action combinations throw std::runtime_error.
[[nodiscard]] TaskSequence parse_task_sequence(std::istream& input);
[[nodiscard]] TaskSequence load_task_sequence(const std::filesystem::path& path);

} // namespace core
