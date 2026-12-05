#pragma once

#include <optional>

#include "core_2026/data/vision_context.hpp"

namespace core_2026 {

class IVisionProvider {
public:
    virtual ~IVisionProvider() = default;

    // Empty until a vision observation is available.
    [[nodiscard]] virtual std::optional<VisionContext> get_vision_context() const = 0;
};

} // namespace core_2026
