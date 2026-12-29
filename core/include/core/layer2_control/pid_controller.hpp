#pragma once

namespace core {

struct PidGains {
    float kp{1}, ki{0.1f}, kd{0.2f};
    float i_limit{0.5f}, out_limit{1};  // Zero output limit disables clipping.
};

struct PidConfig {
    PidGains xy{};
    PidGains z{1.5f, 0.2f, 0.1f, 0.3f, 1};
    PidGains yaw{1, 0.3f, 0.2f, 0.5f, 0.6f};
};

class PidController {
public:
    explicit PidController(PidGains gains) { set_gains(gains); }
    float update(float error, double dt);
    float update(float error, double dt, float error_rate);
    void reset();
    void set_gains(PidGains gains);
    PidGains get_gains() const { return gains_; }
private:
    PidGains gains_;
    float integral_{}, prev_error_{};
    bool initialized_{};
};

} // namespace core
