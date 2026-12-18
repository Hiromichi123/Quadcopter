#include "core/task_sequence_parser.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

#include <json/json.h>

namespace core {
namespace {

using Fields = std::initializer_list<std::string_view>;

void check_fields(const Json::Value& object, Fields required, Fields optional = {}) {
    if (!object.isObject()) {
        throw std::runtime_error("expected an object");
    }
    for (const auto& key : object.getMemberNames()) {
        if (std::find(required.begin(), required.end(), key) == required.end() &&
            std::find(optional.begin(), optional.end(), key) == optional.end()) {
            throw std::runtime_error("unknown field '" + key + "'");
        }
    }
    for (const auto key : required) {
        if (!object.isMember(std::string(key))) {
            throw std::runtime_error("missing field '" + std::string(key) + "'");
        }
    }
}

std::string read_string(const Json::Value& value, const char* field) {
    if (!value[field].isString() || value[field].asString().empty()) {
        throw std::runtime_error(std::string(field) + " must be a nonempty string");
    }
    return value[field].asString();
}

float read_number(const Json::Value& value, const char* field) {
    if (!value[field].isNumeric()) {
        throw std::runtime_error(std::string(field) + " must be a number");
    }
    const auto number = value[field].asDouble();
    if (!std::isfinite(number) || std::abs(number) > std::numeric_limits<float>::max()) {
        throw std::runtime_error(std::string(field) + " is outside the finite float range");
    }
    return static_cast<float>(number);
}

float read_positive(const Json::Value& value, const char* field) {
    const auto number = read_number(value, field);
    if (number <= 0.0f) {
        throw std::runtime_error(std::string(field) + " must be positive");
    }
    return number;
}

float read_nonnegative(const Json::Value& value, const char* field) {
    const auto number = read_number(value, field);
    if (value[field].asDouble() < 0.0) {
        throw std::runtime_error(std::string(field) + " must be nonnegative");
    }
    return number;
}

bool is_json_integer(const Json::Value& value) {
    return value.type() == Json::intValue || value.type() == Json::uintValue;
}

TaskPlatform parse_platform(std::string_view name) {
    if (name == "pwm_differential") return TaskPlatform::PwmDifferential;
    if (name == "quadruped") return TaskPlatform::Quadruped;
    if (name == "aircraft") return TaskPlatform::Aircraft;
    throw std::runtime_error("unknown platform '" + std::string(name) + "'");
}

TaskStep parse_takeoff(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "target_altitude", "timeout_sec"});
    return TakeoffStep{
        read_positive(step, "target_altitude"), read_positive(step, "timeout_sec"),
    };
}

TaskStep parse_go_to_target(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "x", "y", "z", "yaw", "timeout_sec", "stable_time_sec"});
    const GoToTargetStep target{
        {read_number(step, "x"), read_number(step, "y"), read_number(step, "z"), read_number(step, "yaw")},
        read_positive(step, "timeout_sec"),
        read_number(step, "stable_time_sec"),
    };
    if (step["stable_time_sec"].asDouble() < 0.0 || target.stable_time_sec > target.timeout_sec) {
        throw std::runtime_error("stable_time_sec must be between zero and timeout_sec");
    }
    return target;
}

TaskStep parse_track_velocity(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "vx", "vy", "vz", "yaw_rate", "duration_sec"});
    return TrackVelocityStep{
        {read_number(step, "vx"), read_number(step, "vy"), read_number(step, "vz"),
         read_number(step, "yaw_rate"), 0.0f, 0.0f},
        read_positive(step, "duration_sec"),
    };
}

TaskStep parse_land(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "timeout_sec"});
    return LandStep{read_positive(step, "timeout_sec")};
}

TaskStep parse_drive_to(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "x", "y", "frame_id", "timeout_sec"}, {"yaw"});
    std::optional<float> yaw;
    if (step.isMember("yaw")) {
        yaw = read_number(step, "yaw");
    }
    return DriveToStep{
        read_number(step, "x"), read_number(step, "y"), yaw,
        read_string(step, "frame_id"), read_positive(step, "timeout_sec"),
    };
}

TaskStep parse_drive_velocity(const Json::Value& step, TaskPlatform platform) {
    check_fields(step, {"action", "vx", "yaw_rate", "duration_sec"}, {"vy"});
    const float lateral = step.isMember("vy") ? read_number(step, "vy") : 0.0f;
    if (platform == TaskPlatform::PwmDifferential && step.isMember("vy") && step["vy"].asDouble() != 0.0) {
        throw std::runtime_error("pwm_differential does not support nonzero vy");
    }
    return DriveVelocityStep{
        read_number(step, "vx"), lateral, read_number(step, "yaw_rate"),
        read_positive(step, "duration_sec"),
    };
}

TaskStep parse_check_stand(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "timeout_sec"});
    return CheckStandStep{read_positive(step, "timeout_sec")};
}

TaskStep parse_set_posture(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "posture"}, {"settle_sec"});
    const auto name = read_string(step, "posture");
    constexpr std::pair<std::string_view, QuadrupedPosture> postures[] = {
        {"standing", QuadrupedPosture::Standing},
        {"locomotion", QuadrupedPosture::Locomotion},
        {"resting", QuadrupedPosture::Resting},
    };
    for (const auto& [label, posture] : postures) {
        if (label == name) {
            std::optional<float> settle;
            if (step.isMember("settle_sec")) {
                settle = read_nonnegative(step, "settle_sec");
            }
            return SetPostureStep{posture, settle};
        }
    }
    throw std::runtime_error("unknown posture '" + name + "'");
}

TaskStep parse_wait(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "duration_sec"});
    return WaitStep{read_nonnegative(step, "duration_sec")};
}

TaskStep parse_detect_region(const Json::Value& step, TaskPlatform) {
    check_fields(step, {"action", "region_id"});
    const auto& id = step["region_id"];
    if (!is_json_integer(id) || !id.isUInt() || id.asUInt() == 0 ||
        id.asUInt() > std::numeric_limits<std::uint16_t>::max()) {
        throw std::runtime_error("region_id must be an integer from 1 to 65535");
    }
    return DetectRegionStep{static_cast<std::uint16_t>(id.asUInt())};
}

TaskStep parse_step(const Json::Value& step, TaskPlatform platform, bool legacy);

std::vector<FlightCommand> parse_branch(const Json::Value& steps) {
    if (!steps.isArray() || steps.empty()) {
        throw std::runtime_error("branch must be a nonempty array of flight actions");
    }
    std::vector<FlightCommand> commands;
    for (const auto& item : steps) {
        const auto step = parse_step(item, TaskPlatform::Aircraft, true);
        std::visit([&commands](const auto& command) {
            if constexpr (std::is_constructible_v<FlightCommand, decltype(command)>) {
                commands.emplace_back(command);
            } else {
                throw std::runtime_error("invalid branch action");
            }
        }, step);
    }
    return commands;
}

VisualQuery parse_query(const Json::Value& value) {
    check_fields(value, {}, {"label", "color", "shape", "select", "min_confidence", "min_area_px"});
    VisualQuery query;
    if (value.isMember("label")) query.label = read_string(value, "label");
    if (value.isMember("color")) {
        query.color = read_string(value, "color");
        if (query.color != "yellow" && query.color != "red" &&
            query.color != "green" && query.color != "blue") {
            throw std::runtime_error("unsupported target color");
        }
    }
    if (value.isMember("shape")) {
        query.shape = read_string(value, "shape");
        if (query.shape != "circle" && query.shape != "rectangle") {
            throw std::runtime_error("unsupported target shape");
        }
    }
    if (query.color.empty() && query.label.empty() && query.shape.empty()) {
        throw std::runtime_error("target needs a color, label or shape");
    }
    if (value.isMember("select")) {
        const auto name = read_string(value, "select");
        if (name == "leftmost") query.select = Selection::Leftmost;
        else if (name == "rightmost") query.select = Selection::Rightmost;
        else if (name == "largest") query.select = Selection::Largest;
        else if (name == "nearest_center") query.select = Selection::NearestCenter;
        else if (name != "unique") throw std::runtime_error("unsupported target selector");
    }
    if (value.isMember("min_confidence")) {
        query.min_confidence = read_nonnegative(value, "min_confidence");
        if (query.min_confidence > 1) throw std::runtime_error("min_confidence exceeds 1");
    }
    if (value.isMember("min_area_px")) {
        const auto& area = value["min_area_px"];
        if (!is_json_integer(area) || !area.isUInt() || !area.asUInt()) {
            throw std::runtime_error("min_area_px must be a positive integer");
        }
        query.min_area_px = area.asUInt();
    }
    return query;
}

TaskStep parse_visual(const Json::Value& step, TaskPlatform) {
    const auto op = read_string(step, "operation");
    VisualStep result;
    if (op == "if_seen") {
        check_fields(step, {"action", "operation", "target", "then"}, {"else", "timeout_sec"});
        result.operation = VisualOperation::IfSeen;
        result.on_seen = parse_branch(step["then"]);
        if (step.isMember("else")) result.on_absent = parse_branch(step["else"]);
    } else if (op == "bypass") {
        check_fields(step, {"action", "operation", "target", "side", "clearance_m"}, {"timeout_sec"});
        result.operation = VisualOperation::Bypass;
        const auto side = read_string(step, "side");
        if (side != "left" && side != "right") throw std::runtime_error("expected side left or right");
        result.pass_right = side == "right";
        result.clearance_m = read_positive(step, "clearance_m");
    } else if (op == "find_and_hold") {
        check_fields(step, {"action", "operation", "target"}, {"timeout_sec", "hold_sec"});
        result.operation = VisualOperation::FindAndHold;
        if (step.isMember("hold_sec")) result.hold_sec = read_positive(step, "hold_sec");
    } else if (op == "land_on") {
        check_fields(step, {"action", "operation", "target"}, {"timeout_sec", "land_timeout_sec"});
        result.operation = VisualOperation::LandOn;
        if (step.isMember("land_timeout_sec")) result.land_timeout_sec = read_positive(step, "land_timeout_sec");
    } else {
        check_fields(step, {"action", "operation", "target"}, {"timeout_sec"});
        if (op == "inspect") result.operation = VisualOperation::Inspect;
        else if (op == "align") result.operation = VisualOperation::Align;
        else throw std::runtime_error("unsupported vision operation");
    }
    result.target = parse_query(step["target"]);
    if (step.isMember("timeout_sec")) result.timeout_sec = read_positive(step, "timeout_sec");
    if (result.operation == VisualOperation::FindAndHold &&
        (result.hold_sec > 30 || result.hold_sec >= result.timeout_sec)) {
        throw std::runtime_error("hold_sec must be <= 30 s and shorter than timeout_sec");
    }
    if (result.timeout_sec > 300) throw std::runtime_error("vision timeout exceeds 300 s");
    return result;
}

enum class ActionProfile { Vision, Flight, Ground, Quadruped, Shared };

bool supports(TaskPlatform platform, ActionProfile profile) {
    switch (profile) {
        case ActionProfile::Vision:
        case ActionProfile::Flight: return platform == TaskPlatform::Aircraft;
        case ActionProfile::Ground: return platform != TaskPlatform::Aircraft;
        case ActionProfile::Quadruped: return platform == TaskPlatform::Quadruped;
        case ActionProfile::Shared: return true;
    }
    return false;
}

struct ActionSpec {
    std::string_view name;
    ActionProfile profile;
    TaskStep (*parse)(const Json::Value&, TaskPlatform);
};

// Add a typed payload and a row here to register another action.
constexpr ActionSpec actions[] = {
    {"vision", ActionProfile::Vision, parse_visual},
    {"takeoff", ActionProfile::Flight, parse_takeoff},
    {"go_to_target", ActionProfile::Flight, parse_go_to_target},
    {"track_velocity", ActionProfile::Flight, parse_track_velocity},
    {"land", ActionProfile::Flight, parse_land},
    {"drive_to", ActionProfile::Ground, parse_drive_to},
    {"drive_velocity", ActionProfile::Ground, parse_drive_velocity},
    {"check_stand", ActionProfile::Quadruped, parse_check_stand},
    {"set_posture", ActionProfile::Quadruped, parse_set_posture},
    {"wait", ActionProfile::Shared, parse_wait},
    {"detect_region", ActionProfile::Shared, parse_detect_region},
};

TaskStep parse_step(const Json::Value& step, TaskPlatform platform, bool legacy) {
    if (!step.isObject()) {
        throw std::runtime_error("expected a step object");
    }
    const auto name = read_string(step, "action");
    for (const auto& action : actions) {
        if (action.name != name) {
            continue;
        }
        if (!supports(platform, action.profile) || (legacy && action.profile != ActionProfile::Flight)) {
            throw std::runtime_error("action '" + name + "' is not supported for this task platform or format");
        }
        return action.parse(step, platform);
    }
    throw std::runtime_error("unknown action '" + name + "'");
}

} // namespace

TaskSequence parse_task_sequence(std::istream& input) {
    Json::CharReaderBuilder reader;
    Json::CharReaderBuilder::strictMode(&reader.settings_);
    Json::Value root;
    std::string error;
    if (!Json::parseFromStream(reader, input, &root, &error)) {
        throw std::runtime_error("invalid JSON: " + error);
    }

    // Preserve the existing unversioned flight-only mission_runner format.
    const bool legacy = root.isObject() && root.isMember("mission_id");
    if (legacy) {
        check_fields(root, {"mission_id", "steps"});
    } else {
        check_fields(root, {"version", "task_id", "platform", "steps"});
        const auto& version = root["version"];
        if (!is_json_integer(version) || !version.isInt() || version.asInt() != TaskSequence::schema_version) {
            throw std::runtime_error("unsupported task sequence version");
        }
    }

    TaskSequence sequence{
        read_string(root, legacy ? "mission_id" : "task_id"),
        legacy ? TaskPlatform::Aircraft : parse_platform(read_string(root, "platform")),
        {},
    };
    const auto& steps = root["steps"];
    if (!steps.isArray() || steps.empty()) {
        throw std::runtime_error("steps must be a nonempty array");
    }
    sequence.steps.reserve(steps.size());
    for (Json::ArrayIndex index = 0; index < steps.size(); ++index) {
        try {
            sequence.steps.push_back(parse_step(steps[index], sequence.platform, legacy));
        } catch (const std::runtime_error& exception) {
            throw std::runtime_error("step " + std::to_string(index + 1) + ": " + exception.what());
        }
    }
    return sequence;
}

TaskSequence load_task_sequence(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot open mission file '" + path.string() + "'");
    }
    return parse_task_sequence(input);
}

} // namespace core
