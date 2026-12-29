#pragma once

#include "core/data/task_sequence.hpp"
#include "core/layer2_control/flight_controller.hpp"

namespace core {

// Airborne session. The HAL owns physical arming, takeoff initiation, ground
// contact and disarming. This layer never infers landing from altitude alone.
enum class FlightPhase { Grounded, TakingOff, Ready, Moving, Holding, Maintaining, Landing, Fault };

class FlightSystem {
public:
    using Time = FlightController::Time;
    FlightSystem(IStateProvider&, ICommandPublisher&, ControlConfig);
    FlightPhase phase() const { return phase_; }
    void takeoff(Target target, double timeout, Time now);
    void move(const GoToTargetStep&, Time now);
    void track(const TrackVelocityStep&, Time now);
    void hold(Target anchor, double stable, Time now);
    ControlFeedback tick(Time now);
    // Latch a completed waypoint during observation. Superseded by the next action.
    void maintain(Target, double timeout, Time now);
    void land();
    void confirmed_landed();
    void abort();

private:
    void require_ready();
    void begin(Target, double timeout, double stable, FlightPhase, Time);
    FlightController controller_;
    FlightPhase phase_{FlightPhase::Grounded};
};

} // namespace core
