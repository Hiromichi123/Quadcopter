#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include "core/task_sequence_parser.hpp"
#include "core/visual_task.hpp"

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::logic_error(message);
}

template<class F>
void rejects(F operation) {
    try {
        operation();
    } catch (const std::runtime_error&) {
        return;
    }
    throw std::logic_error("expected rejection");
}

core::TaskSequence parse(const std::string& step) {
    std::istringstream json(R"({"version":1,"platform":"aircraft","task_id":"test","steps":[)" + step + "]}");
    return core::parse_task_sequence(json);
}
} // namespace

int main() {
    using namespace core;
    const auto hold = parse(R"({"action":"vision","operation":"find_and_hold","target":{"color":"yellow","shape":"circle"},"hold_sec":2})");
    const auto& step = std::get<VisualStep>(hold.steps.front());
    check(step.operation == VisualOperation::FindAndHold && step.hold_sec == 2, "find and hold");
    rejects([] { parse(R"({"action":"vision","operation":"find_and_hold","target":{"color":"yellow"},"hold_sec":0})"); });
    rejects([] { parse(R"({"action":"vision","operation":"find_and_hold","target":{"color":"yellow"},"hold_sec":4,"timeout_sec":4})"); });
    rejects([] { parse(R"({"action":"vision","operation":"find_and_hold","target":{"color":"yellow"},"vx":1})"); });
    auto branch = parse(R"({"action":"vision","operation":"if_seen","target":{"label":"marker"},
        "then":[{"action":"land","timeout_sec":20}],"else":[{"action":"takeoff","target_altitude":1,"timeout_sec":10}]})");
    const auto& decision = std::get<VisualStep>(branch.steps.front());
    check(decision.on_seen.size() == 1 && decision.on_absent.size() == 1, "both branches compiled");
    rejects([] { parse(R"({"action":"vision","operation":"if_seen","target":{"color":"yellow"},
        "then":[{"action":"land","timeout_sec":1}],"else":[{"action":"vision","operation":"inspect","target":{"label":"tree"}}]})"); });
    rejects([] { parse(R"({"action":"vision","operation":"align","target":{}})"); });
    rejects([] { parse(R"({"action":"vision","operation":"land_on","target":{"shape":"circle"},"vx":1})"); });
    rejects([] { parse(R"({"action":"vision","operation":"bypass","target":{"color":"red"},"side":"left","clearance_m":0})"); });
    rejects([] {
        std::istringstream json(R"({"mission_id":"old","steps":[{"action":"vision","operation":"inspect","target":{"label":"tree"}}]})");
        (void)parse_task_sequence(json);
    });
    const auto mask = measure_mask({11,3,21,3}, 10, 5, 2, 2);
    check(mask.area == 6 && mask.x == 2 && mask.y == 1.5 && mask.covers_aim, "mask geometry");
    rejects([] { measure_mask({8,4}, 10, 5, 0, 0); });
    rejects([] { measure_mask({8,2,9,1}, 10, 5, 0, 0); });
    rejects([] { measure_mask({8}, 10, 5, 0, 0); });

    CameraModel camera{"down", 320, 240, 200, 200, 160, 120};
    Instance marker{200, 120, 600, 186, 214, 106, 134, false};
    Instance other{30, 120, 600, 16, 44, 106, 134, false};
    SceneContext scene{1000000000, "down", 320, 240, {marker, other}};
    rejects([&] { select_target(scene, Selection::Unique); });
    check(select_target(scene, Selection::Rightmost).x == 200, "rightmost");
    VisualServo servo(camera, {}, Selection::Rightmost, true);
    const auto pulse = servo.update(scene);
    check(pulse && pulse->velocity.vy < 0 && pulse->velocity.vx == 0, "right correction in FLU");
    rejects([&] { servo.update(scene); });
    scene.stamp_ns += 150000000;
    scene.matches = {other};
    rejects([&] { servo.update(scene); });
    marker.x = 160;
    marker.left = 146;
    marker.right = 174;
    marker.covers_aim = true;
    scene.matches = {marker};
    for (int i = 0; i < 3; ++i) {
        scene.stamp_ns += 100000000;
        check(servo.update(scene).has_value() == (i < 2), "requires three distinct centered frames");
    }
    scene.matches.front().covers_aim = false;
    rejects([&] { VisualServo(camera, {}, Selection::Unique, true).update(scene); });
    VisualStep bypass;
    bypass.clearance_m = 0.4;
    bypass.pass_right = true;
    marker.top = 24;
    marker.bottom = 52;
    const auto route = plan_bypass(marker, camera, {0, 0, 2, 0}, 0, bypass);
    check(route[0].target.y < -0.4 && route[1].target.x > 1 && route[2].target.y == 0, "right route");
    bypass.pass_right = false;
    check(plan_bypass(marker, camera, {0, 0, 2, 0}, 0, bypass)[0].target.y > 0.4, "left route");
    rejects([&] { plan_bypass(marker, camera, {0, 0, 2, 0}, 2, bypass); });
    std::cout << "PASS visual task parsing, mask, association, servo and routes\n";
}
