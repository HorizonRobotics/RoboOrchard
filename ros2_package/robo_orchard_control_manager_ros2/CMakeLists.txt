cmake_minimum_required(VERSION 3.16)
project(robo_orchard_control_manager_ros2 LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(robo_orchard_teleop_msg_ros2 REQUIRED)
find_package(yaml-cpp REQUIRED)

ament_python_install_package(${PROJECT_NAME})

add_library(control_manager_core STATIC
  src/config.cpp
  src/control_manager_node.cpp
)
target_include_directories(control_manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(control_manager_core
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_srvs
  robo_orchard_teleop_msg_ros2
)
target_link_libraries(control_manager_core yaml-cpp)

add_executable(control_manager_node src/main.cpp)
target_link_libraries(control_manager_node control_manager_core)

install(TARGETS control_manager_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config/
    DESTINATION share/${PROJECT_NAME}/config
  )
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_control_manager_cpp
    tests/test_control_manager_cpp.cpp
  )
  target_link_libraries(test_control_manager_cpp control_manager_core)

  ament_add_pytest_test(test_control_manager_py
    tests
    TIMEOUT 120
  )
endif()

ament_package()
