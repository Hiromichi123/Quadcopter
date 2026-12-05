#include "ros_action_step_executor.hpp"

#include <array>
#include <chrono>

namespace mission_runner {
namespace {

using messages::action::GoToTarget;
using messages::action::Land;
using messages::action::Takeoff;
using messages::action::TrackVelocity;

template<class Goal>
Goal goal_for_task(const std::string& task_id) {
    Goal goal;
    goal.task_id = task_id;
    goal.priority = 4; // MISSION_COMMAND in the Action contract.
    return goal;
}

Takeoff::Goal make_goal(const TakeoffStep& step, const std::string& id) {
    auto goal = goal_for_task<Takeoff::Goal>(id);
    goal.target_altitude = step.target_altitude;
    goal.timeout_sec = step.timeout_sec;
    return goal;
}

GoToTarget::Goal make_goal(const GoToTargetStep& step, const std::string& id) {
    auto goal = goal_for_task<GoToTarget::Goal>(id);
    goal.x = step.target.x;
    goal.y = step.target.y;
    goal.z = step.target.z;
    goal.yaw = step.target.yaw;
    goal.timeout_sec = step.timeout_sec;
    goal.stable_time_sec = step.stable_time_sec;
    return goal;
}

TrackVelocity::Goal make_goal(const TrackVelocityStep& step, const std::string& id) {
    auto goal = goal_for_task<TrackVelocity::Goal>(id);
    goal.vx = step.velocity.vx;
    goal.vy = step.velocity.vy;
    goal.vz = step.velocity.vz;
    goal.yaw_rate = step.velocity.yaw_rate;
    goal.duration_sec = step.duration_sec;
    return goal;
}

Land::Goal make_goal(const LandStep& step, const std::string& id) {
    auto goal = goal_for_task<Land::Goal>(id);
    goal.timeout_sec = step.timeout_sec;
    return goal;
}

} // namespace

RosActionStepExecutor::RosActionStepExecutor(const rclcpp::Node::SharedPtr& node)
    : node_(node),
      takeoff_(rclcpp_action::create_client<Takeoff>(node, "takeoff")),
      go_to_target_(rclcpp_action::create_client<GoToTarget>(node, "go_to_target")),
      track_velocity_(rclcpp_action::create_client<TrackVelocity>(node, "track_velocity")),
      land_(rclcpp_action::create_client<Land>(node, "land")) {}

bool RosActionStepExecutor::prepare(const MissionContext& context) {
    // Check each required server before dispatching any step.
    std::array<bool, std::variant_size_v<MissionStep>> ready{};
    const auto& steps = context.plan().steps;
    for (auto index = context.step_index(); index < steps.size(); ++index) {
        const auto& step = steps[index];
        auto& available = ready[step.index()];
        if (available) {
            continue;
        }
        available = std::visit([this](const auto& command) {
            return client_for(command)->wait_for_action_server(std::chrono::seconds(5));
        }, step);
        if (!available) {
            const auto id = context.task_id(index);
            RCLCPP_ERROR(node_->get_logger(), "Step '%s': required Action server is unavailable", id.c_str());
            return false;
        }
    }
    return true;
}

bool RosActionStepExecutor::execute(const MissionContext& context) {
    const auto id = context.task_id(context.step_index());
    return std::visit([this, &id](const auto& command) {
        return send_goal(*client_for(command), make_goal(command, id));
    }, context.current_step());
}

template<class Action>
bool RosActionStepExecutor::send_goal(rclcpp_action::Client<Action>& client, const typename Action::Goal& goal) {
    RCLCPP_INFO(node_->get_logger(), "Sending step '%s'", goal.task_id.c_str());
    auto response = client.async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(node_, response) != rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "Step '%s': failed to receive goal response", goal.task_id.c_str());
        return false;
    }

    const auto handle = response.get();
    if (!handle) {
        RCLCPP_ERROR(node_->get_logger(), "Step '%s': goal rejected", goal.task_id.c_str());
        return false;
    }

    auto result = client.async_get_result(handle);
    if (rclcpp::spin_until_future_complete(node_, result) != rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "Step '%s': failed to receive result", goal.task_id.c_str());
        return false;
    }
    const auto& outcome = result.get();
    if (outcome.code != rclcpp_action::ResultCode::SUCCEEDED || !outcome.result || !outcome.result->success) {
        RCLCPP_ERROR(node_->get_logger(), "Step '%s' failed (action status %d, error code %u): %s",
                     goal.task_id.c_str(), static_cast<int>(outcome.code),
                     outcome.result ? static_cast<unsigned>(outcome.result->error_code) : 0u,
                     outcome.result ? outcome.result->message.c_str() : "");
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Step '%s' completed", goal.task_id.c_str());
    return true;
}

} // namespace mission_runner
