#pragma once

#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include "core/layer0_common/named_args.hpp"
#include "core/layer0_common/path.hpp"
#include "core/layer1_hal/i_command_publisher.hpp"
#include "core/layer1_hal/i_state_provider.hpp"
#include "core/layer2_control/pid_controller.hpp"

namespace core {

namespace fly_to_target_args {
struct TargetTag {};
struct TimeoutSecTag {};
struct StableTimeSecTag {};
struct FrameRateTag {};
inline constexpr named_args::ArgProxy<TargetTag> target{};
inline constexpr named_args::ArgProxy<TimeoutSecTag> timeout_sec{};
inline constexpr named_args::ArgProxy<StableTimeSecTag> stable_time_sec{};
inline constexpr named_args::ArgProxy<FrameRateTag> frame_rate{};
}
namespace fly_to_target_pid_args = fly_to_target_args;
namespace fly_by_velocity_args {
struct VelocityTag {};
inline constexpr named_args::ArgProxy<VelocityTag> velocity{};
}
namespace fly_by_vel_duration_args {
using fly_by_velocity_args::VelocityTag;
using fly_by_velocity_args::velocity;
struct DurationTag {};
inline constexpr named_args::ArgProxy<DurationTag> duration{};
}
namespace fly_by_path_args {
struct PathPtrTag {};
inline constexpr named_args::ArgProxy<PathPtrTag> path_ptr{};
}
namespace set_pid_config_args {
struct CfgTag {};
inline constexpr named_args::ArgProxy<CfgTag> cfg{};
}

enum class ControlStatus { Idle, Running, Succeeded, Timeout, InvalidState, Canceled };
enum class TargetMode { Position, VelocityPid, Maintain };
enum class VelocityFrame { World, Body };

struct ControlConfig {
    PidConfig pid{};
    float distance{0.25f}, yaw{0.1f}, speed{0.1f};
    double max_age_sec{0.5};
};

struct ControlFeedback {
    ControlStatus status{ControlStatus::Idle};
    double stable_sec{};
    float distance{}, yaw_error{};
};

// One owner drives a controller. Use tick() from a callback, or the blocking
// wrappers with a provider updated independently of the calling thread.
class FlightController {
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    FlightController(IStateProvider&, ICommandPublisher&, ControlConfig = {});
    void start_target(Target, TargetMode, double timeout, double stable, Time now);
    void start_velocity(Velocity, double duration, VelocityFrame, Time now);
    ControlFeedback tick(Time now);
    void cancel();
    bool active() const { return feedback_.status == ControlStatus::Running; }

    ControlStatus fly_to_target(const Target&, float timeout = 10, float stable = 0.1f, int hz = 30);
    ControlStatus fly_to_target_pid(const Target&, float timeout = 10, float stable = 0.1f, int hz = 30);
    void fly_by_velocity(const Velocity&);
    ControlStatus fly_by_vel_duration(const Velocity&, float duration);
    ControlStatus fly_by_path(const Path&);
    void set_pid_config(PidConfig);

    template<class... A, std::enable_if_t<(named_args::is_arg_v<A> && ...), int> = 0>
    ControlStatus fly_to_target(A&&... a) { return named_target(TargetMode::Position, a...); }

    template<class... A, std::enable_if_t<(named_args::is_arg_v<A> && ...), int> = 0>
    ControlStatus fly_to_target_pid(A&&... a) { return named_target(TargetMode::VelocityPid, a...); }

    template<class... A, std::enable_if_t<(named_args::is_arg_v<A> && ...), int> = 0>
    void fly_by_velocity(A&&... a) {
        using namespace fly_by_velocity_args;
        named_args::allowed<VelocityTag>::check<A...>();
        fly_by_velocity(named_args::require<VelocityTag>(a...));
    }

    template<class... A, std::enable_if_t<(named_args::is_arg_v<A> && ...), int> = 0>
    ControlStatus fly_by_vel_duration(A&&... a) {
        using namespace fly_by_vel_duration_args;
        named_args::allowed<VelocityTag, DurationTag>::check<A...>();
        return fly_by_vel_duration(named_args::require<VelocityTag>(a...),
                                   named_args::require<DurationTag>(a...));
    }

    template<class... A, std::enable_if_t<(named_args::is_arg_v<A> && ...), int> = 0>
    ControlStatus fly_by_path(A&&... a) {
        using namespace fly_by_path_args;
        named_args::allowed<PathPtrTag>::check<A...>();
        const Path* p = named_args::require<PathPtrTag>(a...);
        if (!p) throw std::invalid_argument("null path");
        return fly_by_path(*p);
    }

    template<class... A, std::enable_if_t<(named_args::is_arg_v<A> && ...), int> = 0>
    void set_pid_config(A&&... a) {
        using namespace set_pid_config_args;
        named_args::allowed<CfgTag>::check<A...>();
        set_pid_config(named_args::require<CfgTag>(a...));
    }

private:
    template<class... A>
    ControlStatus named_target(TargetMode mode, const A&... a) {
        using namespace fly_to_target_args;
        named_args::allowed<TargetTag, TimeoutSecTag, StableTimeSecTag, FrameRateTag>::check<A...>();
        return run_target(named_args::require<TargetTag>(a...), mode,
                          named_args::get<TimeoutSecTag>(10.f, a...),
                          named_args::get<StableTimeSecTag>(0.1f, a...),
                          named_args::get<FrameRateTag>(30, a...));
    }

    void begin(double seconds, Time now);
    ControlFeedback finish(ControlStatus);
    ControlStatus wait(int hz);
    ControlStatus run_target(Target, TargetMode, float, float, int);
    IStateProvider& state_;
    ICommandPublisher& cmd_;
    ControlConfig config_;
    PidController x_, y_, z_, yaw_;
    ControlFeedback feedback_;
    Time start_{}, last_tick_{};
    std::optional<Time> last_sample_, stable_since_;
    std::string frame_;
    double duration_{}, required_{};
    std::optional<Target> target_;
    TargetMode mode_{};
    Velocity velocity_{}, last_output_{};
    VelocityFrame velocity_frame_{};
    bool hold_altitude_{};
    float start_z_{}, previous_yaw_error_{};
};

} // namespace core
