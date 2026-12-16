cmake_minimum_required(VERSION 3.8)
project(hull_footprint_ros)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(hull_footprint REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_library(hull_footprint_node_core STATIC src/node_config.cpp src/hull_footprint_node.cpp src/ownership.cpp)
target_compile_features(hull_footprint_node_core PUBLIC cxx_std_17)
target_compile_options(hull_footprint_node_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(hull_footprint_node_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(hull_footprint_node_core PUBLIC hull_footprint::hull_footprint rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ament_index_cpp::ament_index_cpp)

add_executable(hull_footprint_node src/main.cpp)
target_compile_options(hull_footprint_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(hull_footprint_node hull_footprint_node_core)

add_executable(check_footprint_ownership src/check_footprint_ownership.cpp)
target_compile_options(check_footprint_ownership PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(check_footprint_ownership hull_footprint_node_core)

install(TARGETS hull_footprint_node check_footprint_ownership DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(nlohmann_json REQUIRED)
  # Each test runs in its own ROS domain: no crosstalk with a running stack or between tests.
  foreach(name node_config node ownership)
    ament_add_ros_isolated_gtest(test_${name} test/test_${name}.cpp TIMEOUT 90)
    target_link_libraries(test_${name} hull_footprint_node_core nlohmann_json::nlohmann_json)
    target_compile_definitions(test_${name} PRIVATE
      HULL_FOOTPRINT_ROS_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  endforeach()
endif()

ament_package()
