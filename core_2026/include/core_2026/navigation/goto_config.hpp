#pragma once

#include <array>
#include <cmath>
#include <string>

namespace local_nav {

struct GotoConfig {
    double kp_vx{0.70};
    double kp_yaw{0.45};
    double kd_yaw{0.12};
    double max_vx{0.40};
    double max_yaw_rate{0.35};
    double derivative_limit{0.15};
    double tol_xy{0.40};
    double tol_yaw{0.50};
};

struct GotoParameterSpec {
    const char* name;
    const char* description;
    double GotoConfig::* member;
    double min;
    double max;
    double step;
};

inline constexpr std::array<GotoParameterSpec, 8> kGotoParameterSpecs{{
    {"kp_vx", "线速度P (1/s)", &GotoConfig::kp_vx, 0.10, 2.00, 0.01},
    {"kp_yaw", "角速度P (1/s)", &GotoConfig::kp_yaw, 0.10, 2.00, 0.01},
    {"kd_yaw", "角速度D", &GotoConfig::kd_yaw, 0.00, 0.50, 0.01},
    {"max_vx", "最大前进速度 (m/s)", &GotoConfig::max_vx, 0.00, 0.50, 0.01},
    {"max_yaw_rate", "最大角速度 (rad/s)", &GotoConfig::max_yaw_rate, 0.00, 1.00, 0.01},
    {"derivative_limit", "D项限幅 (rad/s)", &GotoConfig::derivative_limit, 0.00, 0.35, 0.01},
    {"tol_xy", "位置到点死区 (m)", &GotoConfig::tol_xy, 0.05, 1.00, 0.01},
    {"tol_yaw", "终点航向容差 (rad，仅goto_pose)", &GotoConfig::tol_yaw, 0.02, 1.57, 0.01},
}};

inline const GotoParameterSpec* goto_parameter_spec(const std::string& name) {
    for (const auto& spec : kGotoParameterSpecs) if (name == spec.name) return &spec;
    return nullptr;
}

inline bool valid_goto_config(const GotoConfig& config) {
    for (const auto& spec : kGotoParameterSpecs) {
        const double value = config.*(spec.member);
        if (!std::isfinite(value) || value < spec.min || value > spec.max) return false;
    }
    return true;
}

} // namespace local_nav
