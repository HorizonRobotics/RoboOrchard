cmake_minimum_required(VERSION 3.16)
project(robo_orchard_deploy_ros2 LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(robo_orchard_deploy_msg_ros2 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)
find_package(CURL REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(osqp QUIET)

ament_python_install_package(${PROJECT_NAME})

add_library(deploy_core STATIC
  src/config.cpp
  src/npy_codec.cpp
  src/command_limiter.cpp
  src/model_request.cpp
  src/obs_manager.cpp
  src/action_exec.cpp
  src/trajectory_stitcher.cpp
)
target_include_directories(deploy_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(deploy_core
  rclcpp
  cv_bridge
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_srvs
  robo_orchard_deploy_msg_ros2
)
target_link_libraries(deploy_core
  ${OpenCV_LIBS}
  CURL::libcurl
  nlohmann_json::nlohmann_json
)

if(osqp_FOUND)
  if(TARGET osqp::osqp)
    target_link_libraries(deploy_core osqp::osqp)
  elseif(TARGET osqp::osqpstatic)
    target_link_libraries(deploy_core osqp::osqpstatic)
  endif()
  target_compile_definitions(deploy_core PUBLIC ROBO_ORCHARD_HAVE_OSQP=1)
  message(STATUS "OSQP found: trajectory stitching enabled.")
else()
  find_path(OSQP_INCLUDE_DIR NAMES osqp/osqp.h osqp.h PATH_SUFFIXES osqp)
  find_library(OSQP_LIBRARY NAMES osqp osqpstatic)
  if(OSQP_INCLUDE_DIR AND OSQP_LIBRARY)
    target_include_directories(deploy_core PRIVATE ${OSQP_INCLUDE_DIR})
    target_link_libraries(deploy_core ${OSQP_LIBRARY})
    target_compile_definitions(deploy_core PUBLIC ROBO_ORCHARD_HAVE_OSQP=1)
    message(STATUS "OSQP library found at ${OSQP_LIBRARY}: trajectory stitching enabled.")
  else()
    message(STATUS "OSQP not found: building without trajectory stitching support.")
  endif()
endif()

add_executable(sync_node src/sync_node.cpp)
target_link_libraries(sync_node deploy_core)

add_executable(async_node src/async_node.cpp)
target_link_libraries(async_node deploy_core)

install(TARGETS sync_node async_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_deploy_core_cpp
    tests/test_deploy_core_cpp.cpp
  )
  target_link_libraries(test_deploy_core_cpp deploy_core)

  ament_add_pytest_test(test_deploy_python
    tests
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

ament_package()
