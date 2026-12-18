#include "mission.hpp"
#include "ros_action_step_executor.hpp"

#include <cstdio>
#include <exception>
#include <fstream>
#include <filesystem>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
    int status = 1;
    try {
        const auto arguments = rclcpp::init_and_remove_ros_arguments(argc, argv);
        const bool report = arguments.size() == 4 && arguments[1] == "--report";
        if (arguments.size() == 3 && arguments[1] == "--validate") {
            const auto plan = mission_runner::parse_mission(arguments[2]);
            std::printf("Validated aircraft task '%s' (%zu steps)\n", plan.id.c_str(), plan.steps.size());
            status = 0;
        } else if (!report && (arguments.size() != 2 || arguments[1] == "--validate" || arguments[1] == "--report")) {
            std::fprintf(stderr, "Usage: mission_runner [--validate | --report <result.json>] <mission.json> [--ros-args ...]\n");
            status = 2;
        } else {
            mission_runner::MissionContext context(mission_runner::parse_mission(arguments[report ? 3 : 1]));
            std::ofstream output;
            if (report) {
                if (std::filesystem::exists(arguments[2])) {
                    throw std::runtime_error("Use a new path for the mission result");
                }
                output.open(arguments[2], std::ios::out);
                if (!output) throw std::runtime_error("Cannot create mission result file");
            }
            const auto node = rclcpp::Node::make_shared("mission_runner");
            mission_runner::MissionSupervisor supervisor(node, context);
            supervisor.event("preparing", "MISSION_STARTED", "Checking dependencies");
            try {
                mission_runner::RosActionStepExecutor executor(node, supervisor);
                if (mission_runner::run_mission(context, executor)) {
                    supervisor.event("succeeded", "MISSION_COMPLETED", "Mission completed");
                    status = 0;
                } else {
                    supervisor.event("failed", "ACTION_FAILED", "Required Action failed");
                }
            } catch (const mission_runner::MissionFailure& error) {
                supervisor.event("failed", error.code, error.what());
            } catch (const std::exception& error) {
                supervisor.event("failed", "EXECUTION_ERROR", error.what());
            }
            if (report) {
                output << supervisor.result() << std::endl;
                if (!output) throw std::runtime_error("Cannot write mission result");
            }
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "mission_runner: %s\n", error.what());
    }
    rclcpp::shutdown();
    return status;
}
