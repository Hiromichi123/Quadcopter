#include "core/layer1_hal/drone_hal.hpp"
#include "core/layer4_system/flight_system.hpp"
#include <cmath>
#include <iostream>
#include <limits>

using namespace core;
using namespace std::chrono_literals;
using Clock = FlightController::Clock;

#define CHECK(test) do { if (!(test)) throw std::runtime_error(#test); } while (false)

int main() {
    const auto t = Clock::now();
    Velocity v{};
    Target sent{};
    int positions = 0;
    DroneHAL hal([&](auto cmd){ v = cmd; }, [&](auto goal){ sent = goal; ++positions; });
    CHECK(!hal.get_localization_context());
    FlightController c(hal, hal);
    const Target point{1, 2, 3, 0};
    {
        using namespace fly_to_target_args;
        CHECK(c.fly_to_target(timeout_sec = 2, target = point, stable_time_sec = 0.f,
                              frame_rate = 10) == ControlStatus::InvalidState);
        CHECK(positions == 0);
        hal.update(LocalizationContext{{1,2,3}, {t, {}}, "map"});
        CHECK(c.fly_to_target(target = point, stable_time_sec = 0) == ControlStatus::Succeeded);
        CHECK(positions == 1 && sent.z == 3);
        CHECK(c.fly_to_target_pid(stable_time_sec = 0, target = point) == ControlStatus::Succeeded);
    }
    c.set_pid_config(set_pid_config_args::cfg = PidConfig{});
    c.fly_by_velocity(fly_by_velocity_args::velocity = Velocity{.25f,0,0});
    CHECK(v.vx == .25f);
    {
        using namespace fly_by_vel_duration_args;
        CHECK(c.fly_by_vel_duration(duration = .001f, velocity = Velocity{.5f,0,0}) == ControlStatus::Succeeded);
        CHECK(v.vx == 0);
    }
    Path path{point, point};
    DroneHAL missing([](auto){});
    FlightController stopped(missing, missing);
    CHECK(stopped.fly_by_path(fly_by_path_args::path_ptr = &path) == ControlStatus::InvalidState);
    CHECK(path.size() == 2);

    PidController pid({0,1,1,.5f,.4f});
    CHECK(pid.update(1, 0) == 0);
    CHECK(pid.update(1, 1) == .4f);
    pid.reset();
    CHECK(pid.update(1, .1) == .1f);

    c.start_target(point, TargetMode::VelocityPid, 2, .2, t);
    CHECK(c.tick(t).status == ControlStatus::Running);
    CHECK(c.tick(t + 250ms).stable_sec == 0);
    hal.update(LocalizationContext{{1,2,3}, {t + 300ms, {}}, "map"});
    CHECK(c.tick(t + 300ms).status == ControlStatus::Succeeded);
    c.start_target({10,2,3,0}, TargetMode::VelocityPid, 1, 0, t + 300ms);
    CHECK(c.tick(t + 300ms).status == ControlStatus::Running && v.vx == 1);
    CHECK(c.tick(t + 900ms).status == ControlStatus::InvalidState && v.vx == 0);
    c.start_target(point, TargetMode::Position, .1, 0, t);
    CHECK(c.tick(t + 200ms).status == ControlStatus::Timeout);
    c.start_velocity({1,0,0}, 2, VelocityFrame::World, t + 300ms);
    c.tick(t + 300ms);
    c.cancel();
    CHECK(c.tick(t + 300ms).status == ControlStatus::Canceled && v.vx == 0);

    DroneHAL flat([&](auto cmd){v = cmd;}, {}, true);
    FlightController planar(flat, flat);
    DroneState s{};
    s.yaw = 3.13f;
    flat.update(LocalizationContext{s, {t, {}}, "map"});
    planar.start_target({0,0,20,-3.13f}, TargetMode::VelocityPid, 1, 0, t);
    CHECK(planar.tick(t).status == ControlStatus::Succeeded);
    planar.start_velocity({1,0,1}, 1, VelocityFrame::Body, t);
    planar.tick(t);
    CHECK(v.vx < -.99f && v.vz == 0);
    s.x = std::numeric_limits<float>::quiet_NaN();
    flat.update(LocalizationContext{s, {t+50ms, {}}, "map"});
    CHECK(planar.tick(t+50ms).status == ControlStatus::InvalidState && v.vx == 0);
    hal.update(DvsAvoidanceContext{{}, {t-5s, {}}});
    CHECK(!hal.get_dvs_avoidance_context(1s));
    hal.update(VisionContext{{true}, {t, {}}, "down"});
    CHECK(hal.get_vision_context()->observation.is_detected);
    std::cout << "Flight control and HAL checks passed\n";
}
