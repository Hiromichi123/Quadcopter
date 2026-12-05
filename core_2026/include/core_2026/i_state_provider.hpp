#pragma once

#include <optional>

#include "core_2026/data/localization_context.hpp"

namespace core_2026 {

class IStateProvider {
public:
    virtual ~IStateProvider() = default;

    // Empty until a valid localization sample is available.
    [[nodiscard]] virtual std::optional<LocalizationContext> get_localization_context() const = 0;
};

} // namespace core_2026
