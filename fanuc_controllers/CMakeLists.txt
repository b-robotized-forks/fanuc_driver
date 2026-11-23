# SPDX-FileCopyrightText: 2025-2026, FANUC America Corporation
# SPDX-FileCopyrightText: 2025-2026, FANUC CORPORATION
#
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(fanuc_controllers)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
get_property(importTargets DIRECTORY "${CMAKE_SOURCE_DIR}" PROPERTY IMPORTED_TARGETS)
message(STATUS "Imported targets: ${importTargets}")



if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(fanuc_hardware_interface REQUIRED)
find_package(fanuc_libs REQUIRED)
find_package(fanuc_msgs REQUIRED)
find_package(rmi_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(joint_trajectory_controller REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Include directories
include_directories(include)

# JointTrajectoryController is a ChainableControllerInterface in newer ros2_controllers.
# Its update() is final then, and the scaled controller overrides update_and_write_commands().
get_target_property(_jtc_include_dirs joint_trajectory_controller::joint_trajectory_controller
    INTERFACE_INCLUDE_DIRECTORIES)
find_file(_jtc_header joint_trajectory_controller/joint_trajectory_controller.hpp
    PATHS ${_jtc_include_dirs} ${joint_trajectory_controller_INCLUDE_DIRS}
    NO_DEFAULT_PATH NO_CACHE REQUIRED)
file(STRINGS "${_jtc_header}" _jtc_chainable REGEX "update_and_write_commands")
if (_jtc_chainable)
  message(STATUS "JointTrajectoryController is chainable: ${_jtc_header}")
  set(SCALED_JTC_PLUGINS_XML scaled_joint_trajectory_controller_chainable_plugins.xml)
else ()
  set(SCALED_JTC_PLUGINS_XML scaled_joint_trajectory_controller_plugins.xml)
endif ()

# Build the scaled joint trajectory controller library
add_library(scaled_joint_trajectory_controller SHARED
    src/scaled_joint_trajectory_controller.cpp
)

# Link dependencies
target_link_libraries(scaled_joint_trajectory_controller
  ${controller_interface_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${hardware_interface_TARGETS}
  ${joint_trajectory_controller_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${realtime_tools_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
)
target_link_libraries(scaled_joint_trajectory_controller fanuc_hardware_interface::fanuc_hardware_interface_constants)
if (_jtc_chainable)
  target_compile_definitions(scaled_joint_trajectory_controller PUBLIC FANUC_CONTROLLERS_CHAINABLE_JTC)
endif ()

# Build the FANUC GPIO controller library
add_library(fanuc_gpio_controller SHARED
    src/fanuc_gpio_controller.cpp
)

# Link dependencies
target_link_libraries(fanuc_gpio_controller
  ${ament_index_cpp_TARGETS}
  ${controller_interface_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${fanuc_msgs_TARGETS}
  ${hardware_interface_TARGETS}
  ${joint_trajectory_controller_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${realtime_tools_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
)
target_link_libraries(fanuc_gpio_controller fanuc_libs::fanuc_client fanuc_libs::gpio_config
    fanuc_hardware_interface::fanuc_hardware_interface_constants)

# Build the FANUC force sensor broadcaster library
add_library(fanuc_force_sensor_broadcaster SHARED
    src/fanuc_force_sensor_broadcaster.cpp
)

# Link dependencies
target_link_libraries(fanuc_force_sensor_broadcaster
  ${ament_index_cpp_TARGETS}
  ${controller_interface_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${fanuc_msgs_TARGETS}
  ${hardware_interface_TARGETS}
  ${joint_trajectory_controller_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${realtime_tools_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
)
target_link_libraries(fanuc_force_sensor_broadcaster fanuc_libs::fanuc_client
    fanuc_hardware_interface::fanuc_hardware_interface_constants)

# Build the FANUC RMI Controller library
add_library(fanuc_rmi_controller SHARED
    src/fanuc_rmi_controller.cpp
)

# Link dependencies
target_link_libraries(fanuc_rmi_controller
  ${ament_index_cpp_TARGETS}
  ${controller_interface_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${rmi_msgs_TARGETS}
  ${hardware_interface_TARGETS}
  ${lifecycle_msgs_TARGETS}
  ${pluginlib_TARGETS}
  ${rclcpp_TARGETS}
  ${realtime_tools_TARGETS}
)
target_link_libraries(fanuc_rmi_controller fanuc_libs::fanuc_client
    fanuc_hardware_interface::fanuc_hardware_interface_constants)

set_target_properties(fanuc_rmi_controller PROPERTIES CXX_STANDARD 20)

if (BUILD_TESTING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  enable_testing()
  add_subdirectory(test)
endif ()

# Install the library
install(TARGETS
    scaled_joint_trajectory_controller fanuc_gpio_controller fanuc_force_sensor_broadcaster
    fanuc_rmi_controller
    DESTINATION lib/${PROJECT_NAME}
)

# Install plugin description
install(FILES
    fanuc_gpio_controller_plugins.xml
    fanuc_force_sensor_broadcaster_plugins.xml
    fanuc_rmi_controller_plugins.xml
    DESTINATION share/${PROJECT_NAME}
)

# Export pluginlib plugins
pluginlib_export_plugin_description_file(controller_interface ${SCALED_JTC_PLUGINS_XML})
pluginlib_export_plugin_description_file(controller_interface fanuc_gpio_controller_plugins.xml)
pluginlib_export_plugin_description_file(controller_interface fanuc_force_sensor_broadcaster_plugins.xml)
pluginlib_export_plugin_description_file(controller_interface fanuc_rmi_controller_plugins.xml)

ament_package()
