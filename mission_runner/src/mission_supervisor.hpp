#pragma once

#include <chrono>
#include <deque>
#include <fstream>
#include <stdexcept>

#include <json/json.h>
#include <messages/msg/mission_status.hpp>
#include <messages/srv/decide_mission.hpp>
#include <rclcpp/rclcpp.hpp>

#include "data/mission_context.hpp"
#include "core/data/scene_context.hpp"

namespace mission_runner {

struct MissionFailure : std::runtime_error {
    MissionFailure(const std::string& code, const std::string& message)
        : std::runtime_error(message), code(code) {}
    std::string code;
};

// Owns a run, not a controller. Only typed, validated decisions leave this class.
class MissionSupervisor {
public:
    using Clock = std::chrono::steady_clock;
    MissionSupervisor(rclcpp::Node::SharedPtr node, const MissionContext& context);
    void event(const std::string& phase, const std::string& code, const std::string& message,
               Json::Value details = Json::objectValue, bool needs_decision = false);
    // Machine-readable outcome for a parent planner, independent of JSONL history.
    const Json::Value& result() const { return result_; }
    Clock::time_point deadline() const { return deadline_; }
    void begin_step(const std::string& operation);
    void finish_step();
    std::size_t select_target(const core::VisualQuery& query, const core::SceneContext& scene,
                              Clock::time_point deadline);
    unsigned replan(const core::VisualQuery& query, Clock::time_point deadline);

private:
    using Status = messages::msg::MissionStatus;
    using Decide = messages::srv::DecideMission;
    Json::Value decide(const std::string& reason, const core::VisualQuery& query,
                       Json::Value candidates, Clock::time_point deadline);
    rclcpp::Node::SharedPtr node_;
    const MissionContext& context_;
    rclcpp::Publisher<Status>::SharedPtr publisher_;
    rclcpp::Client<Decide>::SharedPtr client_;
    std::string run_id_, step_id_, operation_;
    std::uint64_t sequence_{};
    std::ofstream journal_;
    Clock::time_point start_{Clock::now()};
    std::deque<std::string> history_;
    Json::Value result_{Json::objectValue};
    std::string parent_node_;
    Clock::time_point deadline_{Clock::time_point::max()};
    bool enabled_;
    int remaining_, timeout_ms_;
};

} // namespace mission_runner
