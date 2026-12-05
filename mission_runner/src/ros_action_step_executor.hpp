#pragma once

#include <messages/action/go_to_target.hpp>
#include <messages/action/land.hpp>
#include <messages/action/takeoff.hpp>
#include <messages/action/track_velocity.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "execution.hpp"

namespace mission_runner {

class RosActionStepExecutor final : public IStepExecutor {
public:
    explicit RosActionStepExecutor(const rclcpp::Node::SharedPtr& node);

    bool prepare(const MissionContext& context) override;
    bool execute(const MissionContext& context) override;

private:
    const auto& client_for(const TakeoffStep&) const { return takeoff_; }
    const auto& client_for(const GoToTargetStep&) const { return go_to_target_; }
    const auto& client_for(const TrackVelocityStep&) const { return track_velocity_; }
    const auto& client_for(const LandStep&) const { return land_; }

    template<class Action>
    bool send_goal(rclcpp_action::Client<Action>& client, const typename Action::Goal& goal);

    rclcpp::Node::SharedPtr node_;
    rclcpp_action::Client<messages::action::Takeoff>::SharedPtr takeoff_;
    rclcpp_action::Client<messages::action::GoToTarget>::SharedPtr go_to_target_;
    rclcpp_action::Client<messages::action::TrackVelocity>::SharedPtr track_velocity_;
    rclcpp_action::Client<messages::action::Land>::SharedPtr land_;
};

} // namespace mission_runner
