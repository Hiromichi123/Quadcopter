cmake_minimum_required(VERSION 3.8)
project(core_2026)

find_package(ament_cmake REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)

add_library(core_2026 INTERFACE)
target_compile_features(core_2026 INTERFACE cxx_std_17)
target_include_directories(core_2026 INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(task_sequence STATIC src/task_sequence_parser.cpp)
target_link_libraries(task_sequence PUBLIC core_2026 PRIVATE JsonCpp::JsonCpp)
set_target_properties(task_sequence PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(TARGETS core_2026 task_sequence
  EXPORT export_core_2026
  ARCHIVE DESTINATION lib
)
ament_export_targets(export_core_2026)
ament_export_dependencies(jsoncpp)

include(CTest)
if(BUILD_TESTING)
  foreach(test_name goto_control local_navigation local_recovery soft_buffer)
    add_executable(${test_name}_selftest test/${test_name}_selftest.cpp)
    target_link_libraries(${test_name}_selftest PRIVATE core_2026)
    add_test(NAME ${test_name}_selftest COMMAND ${test_name}_selftest)
  endforeach()
endif()

ament_package()
