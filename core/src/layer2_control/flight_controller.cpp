#include "core/layer2_control/flight_controller.hpp"
#include <algorithm>
#include <cmath>
#include <thread>

namespace core {
namespace {
double seconds(FlightController::Clock::duration d) {
    return std::chrono::duration<double>(d).count();
}

float wrap(float angle) { return std::remainder(angle, 6.28318530718f); }

bool finite(std::initializer_list<float> values) {
    return std::all_of(values.begin(), values.end(), [](float f) { return std::isfinite(f); });
}

bool valid(Velocity v) {
    return finite({v.vx, v.vy, v.vz, v.yaw_rate, v.pitch_rate, v.roll_rate});
}
} // namespace

FlightController::FlightController(IStateProvider& state, ICommandPublisher& cmd, ControlConfig c)
    : state_(state), cmd_(cmd), config_(c), x_(c.pid.xy), y_(c.pid.xy), z_(c.pid.z), yaw_(c.pid.yaw) {
    if (!finite({c.distance, c.yaw, c.speed}) || c.distance <= 0 || c.yaw <= 0 ||
        c.speed <= 0 || !std::isfinite(c.max_age_sec) || c.max_age_sec <= 0)
        throw std::invalid_argument("invalid control thresholds");
}

void FlightController::set_pid_config(PidConfig cfg) {
    // Validate all axes before committing. Reset history when changing gains.
    PidController xy(cfg.xy), z(cfg.z), yaw(cfg.yaw);
    x_ = y_ = xy;
    z_ = z;
    yaw_ = yaw;
    config_.pid = cfg;
}

void FlightController::begin(double duration, Time now) {
    if (active()) throw std::logic_error("controller already running");
    if (!std::isfinite(duration) || duration <= 0) throw std::invalid_argument("invalid duration");
    start_ = last_tick_ = now;
    duration_ = duration;
    feedback_ = {ControlStatus::Running};
    stable_since_.reset();
    last_sample_.reset();
    x_.reset();
    y_.reset();
    z_.reset();
    yaw_.reset();
}

void FlightController::start_target(Target target, TargetMode mode, double timeout, double stable, Time now) {
    if (!finite({target.x, target.y, target.z, target.yaw}) || !std::isfinite(stable) ||
        stable < 0 || stable > timeout) throw std::invalid_argument("invalid target");
    begin(timeout, now);
    target_ = target;
    mode_ = mode;
    required_ = stable;
}

void FlightController::start_velocity(Velocity v, double duration, VelocityFrame frame, Time now) {
    if (!valid(v)) throw std::invalid_argument("invalid velocity");
    begin(duration, now);
    target_.reset();
    velocity_ = v;
    velocity_frame_ = frame;
    hold_altitude_ = false;
}

ControlFeedback FlightController::finish(ControlStatus status) {
    feedback_.status = status;
    // Successful position setpoints remain latched. Velocity commands are finite.
    if (status != ControlStatus::Succeeded || !target_ || mode_ != TargetMode::Position)
        cmd_.publish_velocity({});
    return feedback_;
}

void FlightController::cancel() {
    if (active()) finish(ControlStatus::Canceled);
}

ControlFeedback FlightController::tick(Time now) {
    if (!active()) return feedback_;
    if (now < last_tick_) return finish(ControlStatus::InvalidState);
    last_tick_ = now;
    if (target_ && seconds(now - start_) > duration_) return finish(ControlStatus::Timeout);
    const auto sample = state_.get_localization_context();
    if (!sample) return finish(ControlStatus::InvalidState);
    const auto stamp = sample->timing.received_at;
    const auto& s = sample->state;
    if (stamp > now || seconds(now - stamp) > config_.max_age_sec ||
        (last_sample_ && (stamp < *last_sample_ || frame_ != sample->frame_id)) ||
        !finite({s.x, s.y, s.z, s.yaw, s.vx, s.vy, s.vz}))
        return finish(ControlStatus::InvalidState);

    const bool planar = cmd_.uses_planar_position_control();
    const double dt = last_sample_ ? seconds(stamp - *last_sample_) : 0;
    if (dt > config_.max_age_sec) return finish(ControlStatus::InvalidState);
    if (!last_sample_) start_z_ = s.z;
    const bool fresh = !last_sample_ || stamp > *last_sample_;
    last_sample_ = stamp;
    frame_ = sample->frame_id;
    if (!target_) {
        // TrackVelocity carries float32 seconds. Compare in that precision at tick boundaries.
        if (float(seconds(now - start_)) >= float(duration_)) return finish(ControlStatus::Succeeded);
        auto v = velocity_;
        if (velocity_frame_ == VelocityFrame::Body) {
            const float c = std::cos(s.yaw), sn = std::sin(s.yaw);
            v.vx = c * velocity_.vx - sn * velocity_.vy;
            v.vy = sn * velocity_.vx + c * velocity_.vy;
        }
        if (hold_altitude_) {
            const float error = start_z_ - s.z;
            v.vz = std::abs(error) > .1f ? std::clamp(error, -.1f, .1f) : 0.f;
        }
        if (planar) v.vz = 0;
        if (!valid(v)) return finish(ControlStatus::InvalidState);
        cmd_.publish_velocity(v);
        return feedback_;
    }

    const Target& goal = *target_;
    float dx = goal.x - s.x, dy = goal.y - s.y, dz = planar ? 0 : goal.z - s.z;
    float angle = wrap(goal.yaw - s.yaw);
    feedback_.distance = std::hypot(dx, dy, dz);
    feedback_.yaw_error = angle;
    if (!finite({feedback_.distance, angle})) return finish(ControlStatus::InvalidState);
    const float speed = std::hypot(s.vx, s.vy, planar ? 0.f : s.vz);
    if (feedback_.distance < config_.distance && std::abs(angle) < config_.yaw && speed < config_.speed) {
        if (!stable_since_) stable_since_ = std::max(start_, stamp);
        feedback_.stable_sec = std::max(0., seconds(stamp - *stable_since_));
    } else {
        stable_since_.reset();
        feedback_.stable_sec = 0;
    }
    const bool arrived = mode_ != TargetMode::Maintain && stable_since_ && feedback_.stable_sec >= required_;
    if (mode_ == TargetMode::Position) {
        Target out = goal;
        if (planar) out.z = s.z;
        cmd_.publish_position(out);
    } else if (!arrived) {
        // Measured velocity damps the approach without a derivative kick.
        // Repeated reads of the same sample never advance integration or dwell.
        if (fresh) {
            const float rate = dt > 0 ? wrap(angle - previous_yaw_error_) / dt : 0;
            previous_yaw_error_ = angle;
            if (!std::isfinite(rate)) return finish(ControlStatus::InvalidState);
            last_output_ = {x_.update(dx, dt, -s.vx), y_.update(dy, dt, -s.vy),
                            planar ? 0.f : z_.update(dz, dt, -s.vz), yaw_.update(angle, dt, rate)};
        }
        if (!valid(last_output_)) return finish(ControlStatus::InvalidState);
        cmd_.publish_velocity(last_output_);
    }
    return arrived ? finish(ControlStatus::Succeeded) : feedback_;
}

ControlStatus FlightController::wait(int hz) {
    while (tick(Clock::now()).status == ControlStatus::Running)
        std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / hz));
    return feedback_.status;
}

ControlStatus FlightController::run_target(Target t, TargetMode mode, float timeout, float stable, int hz) {
    if (hz <= 0) throw std::invalid_argument("invalid control rate");
    start_target(t, mode, timeout, stable, Clock::now());
    return wait(hz);
}

ControlStatus FlightController::fly_to_target(const Target& t, float timeout, float stable, int hz) {
    return run_target(t, TargetMode::Position, timeout, stable, hz);
}

ControlStatus FlightController::fly_to_target_pid(const Target& t, float timeout, float stable, int hz) {
    return run_target(t, TargetMode::VelocityPid, timeout, stable, hz);
}

void FlightController::fly_by_velocity(const Velocity& v) {
    if (active()) throw std::logic_error("controller already running");
    if (!valid(v)) throw std::invalid_argument("invalid velocity");
    Velocity out = v;
    if (cmd_.uses_planar_position_control()) out.vz = 0;
    cmd_.publish_velocity(out);
}

ControlStatus FlightController::fly_by_vel_duration(const Velocity& v, float duration) {
    start_velocity(v, duration, VelocityFrame::World, Clock::now());
    // Preserve the legacy level-flight correction without discarding explicit vertical motion.
    hold_altitude_ = v.vz == 0;
    return wait(20);
}

ControlStatus FlightController::fly_by_path(const Path& path) {
    for (const auto& point : path) {
        auto status = fly_to_target(point, 10.f, 0.5f);
        if (status != ControlStatus::Succeeded) return status;
    }
    return ControlStatus::Succeeded;
}
} // namespace core
