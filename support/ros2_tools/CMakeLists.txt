cmake_minimum_required(VERSION 3.8)
project(ros2_tools)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(core_2026 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(realsense2 QUIET)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LidarPose.msg"
  "msg/LocalSafetyMap.msg"
  DEPENDENCIES nav_msgs std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_export_dependencies(
  core_2026 rclcpp rcl_interfaces geometry_msgs std_msgs nav_msgs tf2 rosidl_default_runtime
)

add_executable(lidar_data_node src/lidar_data_node.cpp)
target_link_libraries(lidar_data_node ${cpp_typesupport_target})
ament_target_dependencies(lidar_data_node rclcpp geometry_msgs tf2 tf2_geometry_msgs nav_msgs)

add_executable(lidar_to_px4_bridge src/lidar_to_px4_bridge.cpp)
ament_target_dependencies(lidar_to_px4_bridge rclcpp geometry_msgs nav_msgs)

add_executable(ground_camera_node src/ground_camera_node.cpp)
ament_target_dependencies(ground_camera_node rclcpp sensor_msgs OpenCV cv_bridge)

if(realsense2_FOUND)
  add_executable(d435_node src/d435_node.cpp)
  target_include_directories(d435_node PRIVATE ${realsense2_INCLUDE_DIRS})
  target_link_libraries(d435_node ${realsense2_LIBRARY})
  ament_target_dependencies(d435_node rclcpp sensor_msgs OpenCV cv_bridge realsense2)
  install(TARGETS d435_node DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "realsense2 not found; skipping d435_node")
endif()

add_executable(navigation_origin_node src/navigation_origin_node.cpp)
add_executable(local_obstacle_node src/local_obstacle_node.cpp)
foreach(node navigation_origin_node local_obstacle_node)
  target_include_directories(${node} PRIVATE include)
  target_link_libraries(${node} nlohmann_json::nlohmann_json)
  ament_target_dependencies(${node}
    rclcpp rcl_interfaces std_msgs geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs)
endforeach()
target_link_libraries(local_obstacle_node ${cpp_typesupport_target})
ament_target_dependencies(local_obstacle_node sensor_msgs)

add_library(local_safety SHARED src/local_safety.cpp)
target_include_directories(local_safety PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(local_safety
  PUBLIC core_2026::core_2026 ${cpp_typesupport_target}
  PRIVATE nlohmann_json::nlohmann_json
)
ament_target_dependencies(local_safety PUBLIC rclcpp rcl_interfaces std_msgs nav_msgs)
ament_export_targets(export_local_safety HAS_LIBRARY_TARGET)

include(CTest)
if(BUILD_TESTING)
  foreach(test_name bounded_pose_buffer local_safety_evidence local_safety)
    add_executable(${test_name}_selftest test/${test_name}_selftest.cpp)
    target_include_directories(${test_name}_selftest PRIVATE include)
    add_test(NAME ${test_name}_selftest COMMAND ${test_name}_selftest)
  endforeach()
  ament_target_dependencies(bounded_pose_buffer_selftest tf2)
  target_link_libraries(local_safety_selftest local_safety nlohmann_json::nlohmann_json)
  set_tests_properties(local_safety_selftest PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=82")

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  lidar_data_node lidar_to_px4_bridge ground_camera_node navigation_origin_node local_obstacle_node
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS local_safety EXPORT export_local_safety LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY msg launch DESTINATION share/${PROJECT_NAME})

ament_package()
