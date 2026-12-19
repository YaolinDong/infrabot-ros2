# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Yaolin Dong
cmake_minimum_required(VERSION 3.16)
project(infrabot_hardware LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)
find_package(urdf REQUIRED)
# Tool::read_active and the applied profile are part of the build contract.
find_package(infrabot_sdk 0.2.2 CONFIG REQUIRED)

add_executable(read_tool src/read_tool.cpp)
target_link_libraries(read_tool PRIVATE infrabot_sdk::infrabot_sdk)
install(TARGETS read_tool DESTINATION lib/${PROJECT_NAME})

add_library(${PROJECT_NAME} SHARED src/infrabot_system.cpp src/joint_support.cpp src/lift_preparation.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  infrabot_sdk::infrabot_sdk)
target_link_libraries(${PROJECT_NAME} PRIVATE kdl_parser::kdl_parser orocos-kdl urdf::urdf
  ${std_srvs_TARGETS})
pluginlib_export_plugin_description_file(hardware_interface infrabot_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(infrabot_description REQUIRED)
  ament_add_gmock(test_joint_support test/test_joint_support.cpp test/test_lift_preparation.cpp)
  target_compile_definitions(test_joint_support PRIVATE
    H7C_TEST_URDF="${infrabot_description_DIR}/../urdf/infrabot_h7c.urdf")
  target_link_libraries(test_joint_support ${PROJECT_NAME} orocos-kdl)

  ament_add_gmock(test_load_infrabot_system test/test_load_infrabot_system.cpp)
  target_link_libraries(test_load_infrabot_system hardware_interface::hardware_interface rclcpp::rclcpp
    infrabot_sdk::infrabot_sdk)
  # The resource manager finds the plugin through the ament index of this build.
  add_dependencies(test_load_infrabot_system ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle infrabot_sdk)
ament_package()
