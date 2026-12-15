#include "mission.hpp"
#include "ros_action_step_executor.hpp"

#include <cstdio>
#include <exception>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
    int status = 1;
    try {
        const auto arguments = rclcpp::init_and_remove_ros_arguments(argc, argv);
        if (arguments.size() == 3 && arguments[1] == "--validate") {
            const auto plan = mission_runner::parse_mission(arguments[2]);
            std::printf("Validated aircraft task '%s' (%zu steps)\n", plan.id.c_str(), plan.steps.size());
            status = 0;
        } else if (arguments.size() != 2 || arguments[1] == "--validate") {
            std::fprintf(stderr, "Usage: mission_runner [--validate] <mission.json> [--ros-args ...]\n");
            status = 2;
        } else {
            mission_runner::MissionContext context(mission_runner::parse_mission(arguments[1]));
            const auto node = rclcpp::Node::make_shared("mission_runner");
            mission_runner::RosActionStepExecutor executor(node);
            if (mission_runner::run_mission(context, executor)) {
                RCLCPP_INFO(node->get_logger(), "Mission completed (%zu steps)", context.step_index());
                status = 0;
            }
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "mission_runner: %s\n", error.what());
    }
    rclcpp::shutdown();
    return status;
}
