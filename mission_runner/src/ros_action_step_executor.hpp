#pragma once

#include <chrono>
#include <deque>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <messages/action/analyze_scene.hpp>
#include <messages/action/go_to_target.hpp>
#include <messages/action/land.hpp>
#include <messages/action/hold_position.hpp>
#include <messages/action/takeoff.hpp>
#include <messages/action/track_velocity.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "core/visual_task.hpp"
#include "execution.hpp"
#include "mission_supervisor.hpp"

namespace mission_runner {

class RosActionStepExecutor final : public IStepExecutor {
public:
    RosActionStepExecutor(const rclcpp::Node::SharedPtr& node, MissionSupervisor& supervisor);
    void step_completed() override { supervisor_.finish_step(); }

    bool prepare(const MissionContext& context) override;
    bool execute(const MissionContext& context) override;

private:
    const auto& client_for(const TakeoffStep&) const { return takeoff_; }
    const auto& client_for(const GoToTargetStep&) const { return go_to_target_; }
    const auto& client_for(const TrackVelocityStep&) const { return track_velocity_; }
    const auto& client_for(const LandStep&) const { return land_; }

    using Clock = std::chrono::steady_clock;
    using Pose = geometry_msgs::msg::PoseStamped;
    using Analyze = messages::action::AnalyzeScene;

    bool find_and_hold(const core::VisualStep& step, const std::string& id, Clock::time_point deadline);
    bool hold(const std::string& id, float stable_sec, Clock::time_point deadline);
    std::chrono::nanoseconds server_wait() const;
    bool prepare_visual(const core::VisualStep& step);
    bool execute_visual(const core::VisualStep& step, const std::string& id);
    bool dispatch(const core::FlightCommand& command, const std::string& id,
                  Clock::time_point deadline = Clock::time_point::max());
    core::SceneContext observe(const core::VisualStep& step, std::int64_t after, Clock::time_point deadline);
    core::Target pose_at(std::int64_t stamp) const;

    template<class Action>
    bool send_goal(rclcpp_action::Client<Action>& client, const typename Action::Goal& goal,
                   Clock::time_point deadline);

    rclcpp::Node::SharedPtr node_;
    MissionSupervisor& supervisor_;
    rclcpp_action::Client<messages::action::HoldPosition>::SharedPtr hold_;
    core::CameraModel camera_;
    core::ServoConfig servo_;
    double ground_z_{};
    std::string pose_frame_;
    std::deque<Pose::ConstSharedPtr> poses_;
    rclcpp::Subscription<Pose>::SharedPtr pose_subscription_;
    rclcpp_action::Client<Analyze>::SharedPtr analyze_;
    rclcpp_action::Client<messages::action::Takeoff>::SharedPtr takeoff_;
    rclcpp_action::Client<messages::action::GoToTarget>::SharedPtr go_to_target_;
    rclcpp_action::Client<messages::action::TrackVelocity>::SharedPtr track_velocity_;
    rclcpp_action::Client<messages::action::Land>::SharedPtr land_;
};

} // namespace mission_runner
