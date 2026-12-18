#include "ros_action_step_executor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <type_traits>
#include <chrono>

namespace mission_runner {
namespace {

using messages::action::GoToTarget;
using messages::action::Land;
using messages::action::HoldPosition;
using messages::action::Takeoff;
using messages::action::TrackVelocity;

const char* action_name(const Takeoff::Goal&) { return "takeoff"; }
const char* action_name(const GoToTarget::Goal&) { return "go_to_target"; }
const char* action_name(const TrackVelocity::Goal&) { return "track_velocity"; }
const char* action_name(const Land::Goal&) { return "land"; }
const char* action_name(const HoldPosition::Goal&) { return "hold_position"; }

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

template<class Future>
bool wait_until(const rclcpp::Node::SharedPtr& node, const Future& future,
                std::chrono::steady_clock::time_point deadline) {
    using Clock = std::chrono::steady_clock;
    const auto now = Clock::now();
    if (deadline <= now) return false;
    const auto remaining = deadline == Clock::time_point::max() ? std::chrono::nanoseconds(-1)
                                                               : deadline - now;
    return rclcpp::spin_until_future_complete(node, future, remaining) == rclcpp::FutureReturnCode::SUCCESS;
}

} // namespace

RosActionStepExecutor::RosActionStepExecutor(const rclcpp::Node::SharedPtr& node,
                                           MissionSupervisor& supervisor)
    : node_(node), supervisor_(supervisor),
      takeoff_(rclcpp_action::create_client<Takeoff>(node, "takeoff")),
      go_to_target_(rclcpp_action::create_client<GoToTarget>(node, "go_to_target")),
      track_velocity_(rclcpp_action::create_client<TrackVelocity>(node, "track_velocity")),
      land_(rclcpp_action::create_client<Land>(node, "land")) {}

std::chrono::nanoseconds RosActionStepExecutor::server_wait() const {
    const auto remaining = supervisor_.deadline() - Clock::now();
    if (remaining <= Clock::duration::zero()) {
        throw MissionFailure("MISSION_TIMEOUT", "Parent deadline reached during preflight");
    }
    return std::min(Clock::duration(std::chrono::seconds(5)), remaining);
}

bool RosActionStepExecutor::prepare(const MissionContext& context) {
    const auto& steps = context.plan().steps;
    for (auto index = context.step_index(); index < steps.size(); ++index) {
        const bool ready = std::visit([this](const auto& command) {
            if constexpr (std::is_same_v<std::decay_t<decltype(command)>, core::VisualStep>) {
                return prepare_visual(command);
            } else {
                return client_for(command)->wait_for_action_server(server_wait());
            }
        }, steps[index]);
        if (!ready) {
            throw MissionFailure("ACTION_UNAVAILABLE", context.task_id(index) + ": required Action unavailable");
        }
    }
    return true;
}

bool RosActionStepExecutor::execute(const MissionContext& context) {
    if (Clock::now() >= supervisor_.deadline()) {
        throw MissionFailure("MISSION_TIMEOUT", "Parent mission budget exhausted");
    }
    const auto id = context.task_id(context.step_index());
    return std::visit([this, &id](const auto& command) {
        if constexpr (std::is_same_v<std::decay_t<decltype(command)>, core::VisualStep>) {
            using Op = core::VisualOperation;
            switch (command.operation) {
                case Op::Inspect: supervisor_.begin_step("inspect"); break;
                case Op::IfSeen: supervisor_.begin_step("if_seen"); break;
                case Op::Align: supervisor_.begin_step("align"); break;
                case Op::LandOn: supervisor_.begin_step("land_on"); break;
                case Op::Bypass: supervisor_.begin_step("bypass"); break;
                case Op::FindAndHold: supervisor_.begin_step("find_and_hold"); break;
            }
            return execute_visual(command, id);
        } else {
            supervisor_.begin_step(action_name(make_goal(command, id)));
            return dispatch(command, id);
        }
    }, context.current_step());
}

bool RosActionStepExecutor::dispatch(const core::FlightCommand& command, const std::string& id,
                                     Clock::time_point deadline) {
    return std::visit([&](const auto& step) {
        return send_goal(*client_for(step), make_goal(step, id), std::min(deadline, supervisor_.deadline()));
    }, command);
}

template<class Action>
bool RosActionStepExecutor::send_goal(rclcpp_action::Client<Action>& client, const typename Action::Goal& goal,
                                       Clock::time_point deadline) {
    if (Clock::now() >= deadline) return false;
    RCLCPP_INFO(node_->get_logger(), "Sending step '%s'", goal.task_id.c_str());
    Json::Value action;
    action["action_id"] = goal.task_id;
    action["action"] = action_name(goal);
    if constexpr (std::is_same_v<Action, TrackVelocity>) {
        action["vx"] = goal.vx;
        action["vy"] = goal.vy;
        action["vz"] = goal.vz;
        action["yaw_rate"] = goal.yaw_rate;
        action["duration_sec"] = goal.duration_sec;
    } else if constexpr (std::is_same_v<Action, HoldPosition>) {
        action["stable_time_sec"] = goal.stable_time_sec;
    }
    supervisor_.event("executing", "ACTION_SENT", goal.task_id, action);
    auto response = client.async_send_goal(goal);
    if (!wait_until(node_, response, deadline)) {
        supervisor_.event("executing", "GOAL_TIMEOUT", goal.task_id, action);
        return false;
    }

    const auto handle = response.get();
    if (!handle) {
        supervisor_.event("executing", "GOAL_REJECTED", goal.task_id, action);
        return false;
    }

    auto result = client.async_get_result(handle);
    if (!wait_until(node_, result, deadline)) {
        if (rclcpp::ok()) client.async_cancel_goal(handle);
        supervisor_.event("executing", "RESULT_TIMEOUT", goal.task_id, action);
        return false;
    }
    const auto& outcome = result.get();
    if (outcome.code != rclcpp_action::ResultCode::SUCCEEDED || !outcome.result || !outcome.result->success) {
        action["status"] = static_cast<int>(outcome.code);
        if (outcome.result) action["error_code"] = outcome.result->error_code;
        supervisor_.event("executing", "ACTION_ERROR",
                          outcome.result ? outcome.result->message : "Missing result", action);
        RCLCPP_ERROR(node_->get_logger(), "Step '%s' failed (action status %d, error code %u): %s",
                     goal.task_id.c_str(), static_cast<int>(outcome.code),
                     outcome.result ? static_cast<unsigned>(outcome.result->error_code) : 0u,
                     outcome.result ? outcome.result->message.c_str() : "");
        return false;
    }

    supervisor_.event("executing", "ACTION_COMPLETED", goal.task_id, action);
    return true;
}

bool RosActionStepExecutor::hold(const std::string& id, float stable_sec, Clock::time_point deadline) {
    auto goal = goal_for_task<HoldPosition::Goal>(id);
    goal.stable_time_sec = stable_sec;
    if (!send_goal(*hold_, goal, deadline)) return false;
    supervisor_.event("holding", "HOLD_CONFIRMED", id);
    return true;
}

bool RosActionStepExecutor::prepare_visual(const core::VisualStep& step) {
    using Op = core::VisualOperation;

    if (!analyze_) {
        analyze_ = rclcpp_action::create_client<Analyze>(node_, "analyze_scene");
        camera_.frame = node_->declare_parameter<std::string>("vision.frame", "");
        camera_.width = node_->declare_parameter<int>("vision.width", 0);
        camera_.height = node_->declare_parameter<int>("vision.height", 0);
        camera_.fx = node_->declare_parameter("vision.fx", 0.0);
        camera_.fy = node_->declare_parameter("vision.fy", 0.0);
        camera_.cx = node_->declare_parameter("vision.cx", -1.0);
        camera_.cy = node_->declare_parameter("vision.cy", -1.0);
        servo_.kp = node_->declare_parameter("vision.kp", servo_.kp);
        servo_.ki = node_->declare_parameter("vision.ki", servo_.ki);
        servo_.kd = node_->declare_parameter("vision.kd", servo_.kd);
        servo_.max_speed = node_->declare_parameter("vision.max_speed", servo_.max_speed);
        servo_.tolerance = node_->declare_parameter("vision.tolerance", servo_.tolerance);
        servo_.pulse_sec = node_->declare_parameter("vision.pulse_sec", servo_.pulse_sec);
        servo_.stable_frames = node_->declare_parameter("vision.stable_frames", servo_.stable_frames);
        servo_.max_jump = node_->declare_parameter("vision.max_jump", servo_.max_jump);
        servo_.max_age_sec = node_->declare_parameter("vision.max_age_sec", servo_.max_age_sec);
        ground_z_ = node_->declare_parameter("vision.ground_z", std::numeric_limits<double>::quiet_NaN());
        pose_frame_ = node_->declare_parameter<std::string>("vision.pose_frame", "startup_navigation");
        servo_.validate();
    }
    if (step.operation == Op::Align || step.operation == Op::LandOn ||
        step.operation == Op::Bypass || step.operation == Op::FindAndHold) {
        camera_.validate();
    }
    if (!analyze_->wait_for_action_server(server_wait())) return false;
    if (step.operation == Op::Bypass) {
        if (!std::isfinite(ground_z_) || pose_frame_.empty()) {
            throw std::runtime_error("bypass requires vision.ground_z and vision.pose_frame");
        }
        if (!pose_subscription_) {
            pose_subscription_ = node_->create_subscription<Pose>("navigation_pose", rclcpp::SensorDataQoS(),
                [this](Pose::ConstSharedPtr pose) {
                    poses_.push_back(std::move(pose));
                    if (poses_.size() > 100) poses_.pop_front();
                });
        }
        return go_to_target_->wait_for_action_server(server_wait());
    }
    if (step.operation == Op::FindAndHold) {
        if (!hold_) hold_ = rclcpp_action::create_client<HoldPosition>(node_, "hold_position");
        return track_velocity_->wait_for_action_server(server_wait()) && hold_->wait_for_action_server(server_wait());
    }
    if (step.operation == Op::Align || step.operation == Op::LandOn) {
        return track_velocity_->wait_for_action_server(server_wait()) &&
               (step.operation != Op::LandOn || land_->wait_for_action_server(server_wait()));
    }
    for (const auto* branch : {&step.on_seen, &step.on_absent}) {
        for (const auto& command : *branch) {
            if (!std::visit([&](const auto& c) { return client_for(c)->wait_for_action_server(server_wait()); },
                            command)) return false;
        }
    }
    return true;
}

core::SceneContext RosActionStepExecutor::observe(const core::VisualStep& step, std::int64_t after,
                                                Clock::time_point deadline) {
    const auto& query = step.target;
    Analyze::Goal goal;
    goal.label = query.label;
    goal.color = query.color;
    goal.shape = query.shape;
    goal.after_stamp = rclcpp::Time(after);
    if (Clock::now() >= deadline) throw std::runtime_error("vision timeout before request");
    auto response = analyze_->async_send_goal(goal);
    if (!wait_until(node_, response, deadline) || !response.get()) {
        throw std::runtime_error("scene request timed out or rejected");
    }
    auto handle = response.get();
    auto result = analyze_->async_get_result(handle);
    if (!wait_until(node_, result, deadline)) {
        if (rclcpp::ok()) analyze_->async_cancel_goal(handle);
        throw std::runtime_error("scene result timed out");
    }
    const auto& outcome = result.get();
    const auto& frame = outcome.result;
    if (outcome.code != rclcpp_action::ResultCode::SUCCEEDED || !frame || frame->error_code != Analyze::Result::OK) {
        throw std::runtime_error(frame ? "scene failure: " + frame->message : "no scene result");
    }
    core::SceneContext scene{rclcpp::Time(frame->image_stamp).nanoseconds(), frame->frame_id,
                             frame->width, frame->height, {}};
    const double age = (node_->now().nanoseconds() - scene.stamp_ns) * 1e-9;
    // A one-shot inspection may use a slow VLM. Motion needs fresh measurements.
    const auto max_age = step.operation == core::VisualOperation::Inspect
        ? double(step.timeout_sec) : servo_.max_age_sec;
    if (!scene.width || !scene.height || scene.stamp_ns <= after || age < 0 ||
        age > max_age || Clock::now() >= deadline) {
        throw std::runtime_error("stale, repeated or invalid scene");
    }
    for (const auto& item : frame->segments) {
        if (!std::isfinite(item.confidence) || item.confidence < 0 || item.confidence > 1) {
            throw std::runtime_error("invalid segment confidence");
        }
        auto object = core::measure_mask(item.runs, scene.width, scene.height, camera_.cx, camera_.cy);
        if (item.confidence < query.min_confidence ||
            (!query.label.empty() && item.label != query.label) ||
            (!query.shape.empty() && item.shape != query.shape) ||
            (!query.color.empty() && item.color != query.color)) continue;
        if (object.area >= query.min_area_px) scene.matches.push_back(object);
    }
    Json::Value details;
    details["matches"] = Json::UInt64(scene.matches.size());
    details["stamp_ns"] = Json::Int64(scene.stamp_ns);
    supervisor_.event("observing", "SCENE_ANALYZED", "analyze_scene", details);
    return scene;
}

core::Target RosActionStepExecutor::pose_at(std::int64_t stamp) const {
    Pose::ConstSharedPtr closest;
    double skew = 0.15;
    for (const auto& pose : poses_) {
        const auto time = rclcpp::Time(pose->header.stamp).nanoseconds();
        const double diff = std::abs(double(time - stamp)) * 1e-9;
        if (time > 0 && pose->header.frame_id == pose_frame_ && diff <= skew) {
            closest = pose;
            skew = diff;
        }
    }
    if (!closest) throw std::runtime_error("missing synchronized navigation pose");
    const double age = (node_->now().nanoseconds() - rclcpp::Time(closest->header.stamp).nanoseconds()) * 1e-9;
    if (age < 0 || age > servo_.max_age_sec) throw std::runtime_error("stale navigation pose");
    const auto& q = closest->pose.orientation;
    const auto& p = closest->pose.position;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!(std::abs(norm - 1) < 0.001 && q.x*q.x + q.y*q.y < 0.002)) {
        throw std::runtime_error("bypass requires a level pose and normalized orientation");
    }
    const double yaw = std::atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z));
    return {float(p.x), float(p.y), float(p.z), float(yaw)};
}

bool RosActionStepExecutor::execute_visual(const core::VisualStep& step, const std::string& id) {
    using Op = core::VisualOperation;
    const auto deadline = std::min(supervisor_.deadline(), Clock::now() +
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(step.timeout_sec)));
    if (step.operation == Op::FindAndHold) return find_and_hold(step, id, deadline);
    std::int64_t after = node_->now().nanoseconds();
    auto scene = observe(step, after, deadline);
    RCLCPP_INFO(node_->get_logger(), "%s: %zu matches in %ux%u", id.c_str(), scene.matches.size(),
                scene.width, scene.height);
    for (const auto& item : scene.matches) {
        RCLCPP_INFO(node_->get_logger(), "center=(%.1f,%.1f), area=%u px, bounds=[%u,%u,%u,%u]",
                    item.x, item.y, item.area, item.left, item.top, item.right, item.bottom);
    }
    if (step.operation == Op::Inspect) {
        std::array<unsigned, 3> columns{};
        for (const auto& item : scene.matches) {
            ++columns[static_cast<unsigned>(3 * item.x / scene.width)];
        }
        Json::Value observation;
        observation["stamp_ns"] = Json::Int64(scene.stamp_ns);
        observation["frame"] = scene.frame;
        observation["width"] = scene.width;
        observation["height"] = scene.height;
        observation["count"] = Json::UInt64(scene.matches.size());
        observation["objects"] = Json::arrayValue;
        for (const auto& item : scene.matches) {
            if (observation["objects"].size() == 64) break;
            Json::Value detected;
            detected["x"] = item.x;
            detected["y"] = item.y;
            detected["area_px"] = item.area;
            for (auto edge : {item.left, item.top, item.right, item.bottom}) detected["bbox"].append(edge);
            observation["objects"].append(detected);
        }
        observation["truncated"] = scene.matches.size() > observation["objects"].size();
        supervisor_.event("observing", "INSPECTION_RESULT", id, observation);
        RCLCPP_INFO(node_->get_logger(), "left=%u center=%u right=%u", columns[0], columns[1], columns[2]);
        return true;
    }
    if (Clock::now() >= deadline) throw std::runtime_error("vision timeout before decision");
    if (step.operation == Op::IfSeen) {
        const bool seen = !scene.matches.empty();
        const auto& branch = seen ? step.on_seen : step.on_absent;
        for (std::size_t i = 0; i < branch.size(); ++i) {
            if (!dispatch(branch[i], id + (seen ? "/then/" : "/else/") + std::to_string(i+1))) return false;
        }
        return true;
    }
    if (step.operation == Op::Bypass) {
        if (scene.frame != camera_.frame || scene.width != unsigned(camera_.width) ||
            scene.height != unsigned(camera_.height)) throw std::runtime_error("unexpected landmark camera");
        const auto& marker = core::select_target(scene, step.target.select);
        const auto route = core::plan_bypass(marker, camera_, pose_at(scene.stamp_ns), ground_z_, step);
        for (std::size_t i = 0; i < route.size(); ++i) {
            if (!dispatch(route[i], id + "/bypass/" + std::to_string(i+1))) return false;
        }
        return true;
    }
    const bool landing = step.operation == Op::LandOn;
    core::VisualServo controller(camera_, servo_, step.target.select, landing);
    for (unsigned tick = 1; Clock::now() < deadline; ++tick) {
        const auto correction = controller.update(scene);
        if (!correction) {
            return !landing || dispatch(LandStep{step.land_timeout_sec}, id + "/land");
        }
        if (!dispatch(*correction, id + "/align/" + std::to_string(tick), deadline)) return false;
        after = std::max(scene.stamp_ns, node_->now().nanoseconds());
        scene = observe(step, after, deadline);
    }
    throw std::runtime_error("visual alignment timed out");
}
} // namespace mission_runner
