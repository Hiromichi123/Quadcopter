cmake_minimum_required(VERSION 3.8)
project(mission_runner)

find_package(ament_cmake REQUIRED)
find_package(core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(messages REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(mission_runner src/main.cpp src/mission.cpp src/ros_action_step_executor.cpp)
target_compile_features(mission_runner PRIVATE cxx_std_17)
target_link_libraries(mission_runner core::task_sequence)
ament_target_dependencies(mission_runner geometry_msgs messages rclcpp rclcpp_action)

install(TARGETS mission_runner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
