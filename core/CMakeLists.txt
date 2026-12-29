cmake_minimum_required(VERSION 3.8)
project(core)

find_package(ament_cmake REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)

add_library(core INTERFACE)
target_compile_features(core INTERFACE cxx_std_17)
target_include_directories(core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(flight_control STATIC src/layer2_control/flight_controller.cpp
  src/layer2_control/pid_controller.cpp src/layer4_system/flight_system.cpp)
target_link_libraries(flight_control PUBLIC core)
set_target_properties(flight_control PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(task_sequence STATIC src/task_sequence_parser.cpp src/visual_task.cpp)
target_link_libraries(task_sequence PUBLIC core PRIVATE JsonCpp::JsonCpp)
set_target_properties(task_sequence PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(TARGETS core task_sequence flight_control
  EXPORT export_core
  ARCHIVE DESTINATION lib
)
ament_export_targets(export_core)
ament_export_dependencies(jsoncpp)

include(CTest)
if(BUILD_TESTING)
  add_executable(flight_control_selftest test/flight_control_selftest.cpp)
  target_link_libraries(flight_control_selftest PRIVATE flight_control)
  add_test(NAME flight_control_selftest COMMAND flight_control_selftest)
  add_executable(visual_task_selftest test/visual_task_selftest.cpp)
  target_link_libraries(visual_task_selftest PRIVATE task_sequence)
  add_test(NAME visual_task_selftest COMMAND visual_task_selftest)
  foreach(test_name goto_control local_navigation local_recovery soft_buffer)
    add_executable(${test_name}_selftest test/${test_name}_selftest.cpp)
    target_link_libraries(${test_name}_selftest PRIVATE core)
    add_test(NAME ${test_name}_selftest COMMAND ${test_name}_selftest)
  endforeach()
endif()

ament_package()
