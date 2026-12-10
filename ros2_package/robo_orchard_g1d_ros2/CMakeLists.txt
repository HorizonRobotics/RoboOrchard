# Project RoboOrchard
#
# Copyright (c) 2024-2026 Horizon Robotics. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
# implied. See the License for the specific language governing
# permissions and limitations under the License.

cmake_minimum_required(VERSION 3.16)
project(robo_orchard_g1d_ros2 LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(UnitreeSDK2 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(g1d_driver_node src/g1d_driver_node.cpp)
target_compile_features(g1d_driver_node PRIVATE cxx_std_17)
target_include_directories(g1d_driver_node PRIVATE include ${orocos_kdl_INCLUDE_DIRS})
ament_target_dependencies(
  g1d_driver_node
  diagnostic_msgs
  geometry_msgs
  kdl_parser
  nav_msgs
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_srvs
  tf2_ros
)
target_link_libraries(g1d_driver_node UnitreeSDK2::SDK ${orocos_kdl_LIBRARIES})
# Bundled CycloneDDS shared libraries live outside standard system paths.
set_target_properties(g1d_driver_node PROPERTIES
  INSTALL_RPATH "${UnitreeSDK2_LIBRARY_DIR};${UnitreeSDK2_DDS_LIBRARY_DIR}"
  INSTALL_RPATH_USE_LINK_PATH TRUE)

install(TARGETS g1d_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(g1d_control_test tests/control_test.cpp)
  if(TARGET g1d_control_test)
    target_compile_features(g1d_control_test PRIVATE cxx_std_17)
    target_include_directories(g1d_control_test PRIVATE include)
  endif()

  ament_add_gtest(g1d_kinematics_test tests/kinematics_test.cpp)
  if(TARGET g1d_kinematics_test)
    target_compile_features(g1d_kinematics_test PRIVATE cxx_std_17)
    target_include_directories(g1d_kinematics_test PRIVATE include ${orocos_kdl_INCLUDE_DIRS})
    ament_target_dependencies(g1d_kinematics_test geometry_msgs kdl_parser)
    target_link_libraries(g1d_kinematics_test ${orocos_kdl_LIBRARIES})
    target_compile_definitions(g1d_kinematics_test PRIVATE
      TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixture.urdf")
  endif()

  add_executable(g1d_fake_robot tests/fake_robot.cpp)
  target_compile_features(g1d_fake_robot PRIVATE cxx_std_17)
  target_link_libraries(g1d_fake_robot UnitreeSDK2::SDK)
  set_target_properties(g1d_fake_robot PROPERTIES
    BUILD_RPATH "${UnitreeSDK2_LIBRARY_DIR};${UnitreeSDK2_DDS_LIBRARY_DIR}"
    BUILD_RPATH_USE_ORIGIN TRUE)

  ament_add_pytest_test(g1d_launch_config tests/test_launch_config.py)

  ament_add_pytest_test(g1d_ros_integration tests/test_ros_integration.py
    TIMEOUT 120
    ENV
      "G1D_DRIVER=$<TARGET_FILE:g1d_driver_node>"
      "G1D_FAKE=$<TARGET_FILE:g1d_fake_robot>"
      "G1D_TEST_URDF=${CMAKE_CURRENT_SOURCE_DIR}/tests/fixture.urdf"
      "LD_LIBRARY_PATH=${UnitreeSDK2_DDS_LIBRARY_DIR}:$ENV{LD_LIBRARY_PATH}")
endif()

ament_export_include_directories(include)
ament_package()
