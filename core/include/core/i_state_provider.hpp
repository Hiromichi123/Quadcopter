#pragma once

#include <optional>

#include "core/data/localization_context.hpp"

namespace core {

class IStateProvider {
public:
    virtual ~IStateProvider() = default;

    // Empty until a valid localization sample is available.
    [[nodiscard]] virtual std::optional<LocalizationContext> get_localization_context() const = 0;
};

} // namespace core
