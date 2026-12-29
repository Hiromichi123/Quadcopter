#pragma once

#include <optional>

#include "core/data/vision_context.hpp"

namespace core {

class IVisionProvider {
public:
    virtual ~IVisionProvider() = default;

    // Empty until a vision observation is available.
    [[nodiscard]] virtual std::optional<VisionContext> get_vision_context() const = 0;
};

} // namespace core
