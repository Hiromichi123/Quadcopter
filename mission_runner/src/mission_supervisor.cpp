#include "mission_supervisor.hpp"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <random>
#include <sstream>
#include <utility>

namespace mission_runner {
namespace {

std::string encode(const Json::Value& value) {
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    writer["emitUTF8"] = true;
    return Json::writeString(writer, value);
}

Json::Value parse(const std::string& text) {
    Json::CharReaderBuilder builder;
    Json::CharReaderBuilder::strictMode(&builder.settings_);
    builder["stackLimit"] = 16;
    builder["rejectDupKeys"] = true;
    builder["failIfExtra"] = true;
    Json::Value value;
    std::string errors;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    if (text.size() > 1024 || !reader->parse(text.data(), text.data()+text.size(), &value, &errors)
        || !value.isObject()) {
        throw MissionFailure("INVALID_DECISION", "Invalid decision JSON");
    }
    return value;
}

Json::Value tool(const std::string& name) {
    Json::Value rule;
    rule["type"] = "object";
    rule["properties"]["tool"]["enum"].append(name);
    rule["required"].append("tool");
    rule["additionalProperties"] = false;
    return rule;
}

Json::Value search_plan() {
    Json::Value plan(Json::arrayValue);
    for (auto op : {"search", "align", "hold"}) plan.append(op);
    return plan;
}

std::string default_directory() {
    if (auto path = std::getenv("ROS_HOME")) return std::string(path) + "/mission_history";
    if (auto home = std::getenv("HOME")) return std::string(home) + "/.ros/mission_history";
    return "";
}

} // namespace

MissionSupervisor::MissionSupervisor(rclcpp::Node::SharedPtr node, const MissionContext& context)
    : node_(std::move(node)), context_(context) {
    publisher_ = node_->create_publisher<Status>("mission_status", rclcpp::QoS(64).transient_local());
    parent_node_ = node_->declare_parameter<std::string>("planner.node_id", "");
    const auto budget = node_->declare_parameter<int>("planner.timeout_ms", 0);
    if (budget < 0 || budget > 3600000) throw std::invalid_argument("Invalid planner.timeout_ms");
    if (budget) deadline_ = start_ + std::chrono::milliseconds(budget);
    enabled_ = node_->declare_parameter("agent.enabled", false);
    remaining_ = node_->declare_parameter("agent.max_decisions", 3);
    timeout_ms_ = node_->declare_parameter("agent.timeout_ms", 8000);
    if (remaining_ < 1 || remaining_ > 8 || timeout_ms_ < 100 || timeout_ms_ > 30000) {
        throw std::invalid_argument("Invalid agent decision limit (1..8) or timeout_ms (100..30000)");
    }
    if (enabled_) client_ = node_->create_client<Decide>("decide_mission");
    const auto dir = node_->declare_parameter("history_dir", default_directory());
    run_id_ = std::to_string(node_->now().nanoseconds()) + "-" + std::to_string(std::random_device{}());
    if (!dir.empty()) {
        std::error_code error;
        std::filesystem::create_directories(dir, error);
        const auto path = std::filesystem::path(dir) / (run_id_ + ".jsonl");
        journal_.open(path);
        if (!journal_) RCLCPP_WARN(node_->get_logger(), "History unavailable: %s", path.c_str());
        else RCLCPP_INFO(node_->get_logger(), "History: %s", path.c_str());
    }
}

void MissionSupervisor::event(const std::string& phase, const std::string& code,
                              const std::string& message, Json::Value details, bool needs_decision) {
    Status status;
    status.version = 1;
    const auto now = node_->now();
    status.stamp = now;
    status.run_id = run_id_;
    status.task_id = context_.plan().id;
    status.sequence = ++sequence_;
    status.completed = context_.step_index();
    status.total = context_.plan().steps.size();
    status.step_id = step_id_;
    status.phase = phase;
    status.code = code;
    status.message = message;
    status.needs_decision = needs_decision;
    details["operation"] = operation_;
    if (code == "MISSION_STARTED") {
        details["agent_enabled"] = enabled_;
        details["max_decisions"] = remaining_;
        details["decision_timeout_ms"] = timeout_ms_;
    }
    if (!parent_node_.empty()) details["parent_node"] = parent_node_;
    status.details_json = encode(details);

    // Keep the last device-level failure even if the outer loop reports ACTION_FAILED.
    if (code == "ACTION_ERROR" || code == "GOAL_TIMEOUT" || code == "RESULT_TIMEOUT" ||
        code == "GOAL_REJECTED") {
        result_["action_failure"]["code"] = code;
        result_["action_failure"]["details"] = details;
    }
    if (code == "INSPECTION_RESULT") result_["observation"] = details;
    if (code == "ACTION_SENT") result_["last_dispatched"] = details["action_id"];
    if (code == "ACTION_COMPLETED") result_["last_confirmed"] = details["action_id"];
    if (phase == "succeeded" || phase == "failed") {
        result_["version"] = 1;
        result_["run_id"] = run_id_;
        result_["parent_node"] = parent_node_;
        result_["task_id"] = status.task_id;
        result_["step_id"] = step_id_;
        result_["completed"] = status.completed;
        result_["total"] = status.total;
        result_["phase"] = phase;
        result_["code"] = code;
        result_["message"] = message;
    }
    if (rclcpp::ok()) publisher_->publish(status);

    history_.push_back(code);
    if (history_.size() > 12) history_.pop_front();
    if (journal_.is_open()) {
        Json::Value entry;
        entry["version"] = status.version;
        entry["stamp_ns"] = Json::Int64(now.nanoseconds());
        entry["elapsed_ms"] = Json::Int64(std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now() - start_).count());
        entry["run_id"] = run_id_;
        entry["task_id"] = status.task_id;
        entry["sequence"] = Json::UInt64(sequence_);
        entry["completed"] = status.completed;
        entry["total"] = status.total;
        entry["step_id"] = step_id_;
        entry["phase"] = phase;
        entry["code"] = code;
        entry["message"] = message;
        entry["needs_decision"] = needs_decision;
        entry["details"] = std::move(details);
        journal_ << encode(entry) << std::endl;
        if (!journal_) {
            journal_.close();
            RCLCPP_WARN(node_->get_logger(), "History write failed");
        }
    }
    RCLCPP_INFO(node_->get_logger(), "%s %s %s", step_id_.c_str(), code.c_str(), message.c_str());
}

void MissionSupervisor::begin_step(const std::string& operation) {
    step_id_ = context_.task_id(context_.step_index());
    operation_ = operation;
    event("executing", "STEP_STARTED", operation_);
}

void MissionSupervisor::finish_step() {
    event("executing", "STEP_COMPLETED", operation_);
    step_id_.clear();
    operation_.clear();
}

std::size_t MissionSupervisor::select_target(const core::VisualQuery& query, const core::SceneContext& scene,
                                            Clock::time_point deadline) {
    if (scene.matches.size() > 16) throw MissionFailure("TOO_MANY_TARGETS", "Candidate limit exceeded");
    Json::Value candidates(Json::arrayValue);
    for (const auto& item : scene.matches) {
        Json::Value candidate;
        candidate["id"] = candidates.size() + 1;
        candidate["x"] = item.x;
        candidate["y"] = item.y;
        candidate["area_px"] = item.area;
        candidates.append(candidate);
    }
    const auto choice = decide("TARGET_AMBIGUOUS", query, candidates, deadline);
    return choice["target_id"].asUInt() - 1;
}

unsigned MissionSupervisor::replan(const core::VisualQuery& query, Clock::time_point deadline) {
    const auto choice = decide("TARGET_LOST", query, Json::arrayValue, deadline);
    return choice["search_frames"].asUInt();
}

Json::Value MissionSupervisor::decide(const std::string& reason, const core::VisualQuery& query,
                                      Json::Value candidates, Clock::time_point deadline) {
    using namespace std::chrono;
    const bool selecting = reason == "TARGET_AMBIGUOUS";
    auto action = tool(selecting ? "select_target" : "replan");
    if (selecting) {
        for (const auto& c : candidates) action["properties"]["target_id"]["enum"].append(c["id"]);
        action["required"].append("target_id");
    } else {
        action["properties"]["plan"]["enum"].append(search_plan());
        action["required"].append("plan");
        for (int n : {2, 3, 4}) action["properties"]["search_frames"]["enum"].append(n);
        action["required"].append("search_frames");
    }
    Json::Value schema;
    schema["oneOf"].append(action);
    schema["oneOf"].append(tool("stop"));

    Json::Value context;
    context["goal"]["operation"] = operation_;
    context["goal"]["color"] = query.color;
    context["goal"]["shape"] = query.shape;
    context["goal"]["label"] = query.label;
    context["reason"] = reason;
    context["candidates"] = candidates;
    context["completed"] = Json::UInt64(context_.step_index());
    context["remaining_decisions"] = remaining_;
    for (const auto& code : history_) context["history"].append(code);

    Json::Value data;
    const auto request_id = run_id_ + "/" + std::to_string(sequence_ + 1);
    data["request_id"] = request_id;
    data["context"] = context;
    data["schema"] = schema;
    data["agent_enabled"] = enabled_;
    event("decision", reason, "A decision is required", data, true);
    if (!enabled_) throw MissionFailure("AGENT_DISABLED", reason);
    if (!remaining_) throw MissionFailure("BUDGET_EXHAUSTED", reason);
    --remaining_;

    const auto until = std::min(deadline, Clock::now() + milliseconds(timeout_ms_));
    const auto discovery = std::min(Clock::duration(seconds(1)), until - Clock::now());
    if (discovery <= Clock::duration::zero()) throw MissionFailure("DECISION_TIMEOUT", reason);
    if (!client_->wait_for_service(discovery)) {
        throw MissionFailure("AGENT_UNAVAILABLE", "No decision service");
    }
    const auto remaining = duration_cast<milliseconds>(until - Clock::now()).count();
    if (remaining <= 0) throw MissionFailure("DECISION_TIMEOUT", reason);
    auto request = std::make_shared<Decide::Request>();
    request->request_id = request_id;
    request->context_json = encode(context);
    request->schema_json = encode(schema);
    request->timeout_ms = remaining;
    auto future = client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future, milliseconds(remaining)) !=
        rclcpp::FutureReturnCode::SUCCESS || Clock::now() >= until) {
        client_->remove_pending_request(future);
        throw MissionFailure("DECISION_TIMEOUT", reason);
    }
    const auto response = future.get();
    if (response->request_id != request_id) throw MissionFailure("STALE_DECISION", "Request ID mismatch");
    if (!response->error.empty()) throw MissionFailure("AGENT_ERROR", response->error.substr(0, 256));
    const auto choice = parse(response->decision_json);
    Json::Value accepted;
    accepted["request_id"] = request_id;
    accepted["decision"] = choice;
    if (choice.size() == 1 && choice["tool"] == "stop") {
        event("holding", "STOP_ACCEPTED", "Decision validated", accepted);
        throw MissionFailure("AGENT_STOP", "Agent declined to continue");
    }
    // Check type as well as range: JsonCpp's isUInt() also accepts integral doubles.
    const auto& number = choice[selecting ? "target_id" : "search_frames"];
    const bool integer = number.type() == Json::intValue || number.type() == Json::uintValue;
    if (!integer || !number.isUInt() || (selecting
        ? choice.size() != 2 || choice["tool"] != "select_target" || number.asUInt() < 1 ||
          number.asUInt() > candidates.size()
        : choice.size() != 3 || choice["tool"] != "replan" || choice["plan"] != search_plan() ||
          number.asUInt() < 2 || number.asUInt() > 4)) {
        throw MissionFailure("INVALID_DECISION", "Unexpected tool, plan or arguments");
    }
    event("executing", selecting ? "TARGET_SELECTED" : "PLAN_ACCEPTED", "Decision validated", accepted);
    return choice;
}

} // namespace mission_runner
