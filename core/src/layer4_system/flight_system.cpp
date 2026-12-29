#include "core/layer4_system/flight_system.hpp"

namespace core {

FlightSystem::FlightSystem(IStateProvider& state, ICommandPublisher& cmd, ControlConfig cfg)
    : controller_(state, cmd, cfg) {}

void FlightSystem::require_ready() {
    if (phase_ == FlightPhase::Maintaining) {
        controller_.cancel();
        phase_ = FlightPhase::Ready;
    }
    if (phase_ != FlightPhase::Ready)
        throw std::logic_error("expected idle airborne vehicle");
}

void FlightSystem::begin(Target t, double timeout, double stable, FlightPhase phase, Time now) {
    controller_.start_target(t, TargetMode::VelocityPid, timeout, stable, now);
    phase_ = phase;
}

void FlightSystem::takeoff(Target target, double timeout, Time now) {
    if (phase_ != FlightPhase::Grounded) throw std::logic_error("already airborne");
    begin(target, timeout, 0.6, FlightPhase::TakingOff, now);
}

void FlightSystem::move(const GoToTargetStep& step, Time now) {
    require_ready();
    begin(step.target, step.timeout_sec, step.stable_time_sec, FlightPhase::Moving, now);
}

void FlightSystem::track(const TrackVelocityStep& step, Time now) {
    require_ready();
    controller_.start_velocity(step.velocity, step.duration_sec, VelocityFrame::Body, now);
    phase_ = FlightPhase::Moving;
}

void FlightSystem::hold(Target anchor, double stable, Time now) {
    require_ready();
    begin(anchor, stable + 6, stable, FlightPhase::Holding, now);
}

ControlFeedback FlightSystem::tick(Time now) {
    if (!controller_.active()) throw std::logic_error("no active flight action");
    auto feedback = controller_.tick(now);
    if (feedback.status == ControlStatus::Succeeded) phase_ = FlightPhase::Ready;
    else if (feedback.status != ControlStatus::Running) phase_ = FlightPhase::Fault;
    return feedback;
}

void FlightSystem::maintain(Target t, double timeout, Time now) {
    require_ready();
    controller_.start_target(t, TargetMode::Maintain, timeout, 0, now);
    phase_ = FlightPhase::Maintaining;
}

void FlightSystem::land() {
    require_ready();
    phase_ = FlightPhase::Landing;
}

void FlightSystem::abort() {
    controller_.cancel();
    if (phase_ != FlightPhase::Grounded) phase_ = FlightPhase::Fault;
}

void FlightSystem::confirmed_landed() {
    if (phase_ != FlightPhase::Landing && phase_ != FlightPhase::Fault)
        throw std::logic_error("unexpected landing confirmation");
    phase_ = FlightPhase::Grounded;
}

} // namespace core
