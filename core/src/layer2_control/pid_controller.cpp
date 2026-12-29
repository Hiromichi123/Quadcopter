#include "core/layer2_control/pid_controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace core {

void PidController::set_gains(PidGains g) {
    if (!std::isfinite(g.kp) || !std::isfinite(g.ki) || !std::isfinite(g.kd) ||
        !std::isfinite(g.i_limit) || !std::isfinite(g.out_limit) ||
        g.i_limit < 0 || g.out_limit < 0)
        throw std::invalid_argument("invalid PID gains");
    gains_ = g;
    reset();
}

void PidController::reset() {
    integral_ = prev_error_ = 0;
    initialized_ = false;
}

float PidController::update(float error, double dt) {
    return update(error, dt, initialized_ && dt > 0 ? (error - prev_error_) / dt : 0);
}

float PidController::update(float error, double dt, float rate) {
    if (!std::isfinite(error) || !std::isfinite(rate) || !std::isfinite(dt) || dt < 0)
        throw std::invalid_argument("invalid PID sample");
    const auto& g = gains_;
    integral_ = std::clamp(integral_ + error * float(dt), -g.i_limit, g.i_limit);
    prev_error_ = error;
    initialized_ = true;
    float out = g.kp * error + g.ki * integral_ + g.kd * rate;
    return g.out_limit > 0 ? std::clamp(out, -g.out_limit, g.out_limit) : out;
}

} // namespace core
