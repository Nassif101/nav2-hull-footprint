cmake_minimum_required(VERSION 3.8)
project(hull_footprint)

# Eigen-heavy code: optimize unless the caller chose a build type.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(urdfdom REQUIRED)
find_package(nlohmann_json REQUIRED)

# Ground projection, convex hull, padding and the publish rule of a configuration-dependent
# footprint. No ROS graph: the node lives in hull_footprint_ros.
add_library(hull_footprint
  src/polygon.cpp
  src/polygon_ops.cpp
  src/robot_model.cpp
  src/stl.cpp
  src/projection.cpp
  src/footprint_model.cpp
  src/dynamic_footprint.cpp)
target_compile_features(hull_footprint PUBLIC cxx_std_17)
target_compile_options(hull_footprint PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(hull_footprint PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(hull_footprint PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(hull_footprint PUBLIC Eigen3::Eigen urdfdom::urdfdom_model)

# The update-cost benchmark (JSON in and out); not part of the exported library.
add_library(hull_footprint_benchmark_core STATIC src/benchmark.cpp)
target_compile_options(hull_footprint_benchmark_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(hull_footprint_benchmark_core PUBLIC hull_footprint nlohmann_json::nlohmann_json)
add_executable(hull_footprint_benchmark src/benchmark_main.cpp)
target_compile_options(hull_footprint_benchmark PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(hull_footprint_benchmark hull_footprint_benchmark_core)
install(TARGETS hull_footprint_benchmark DESTINATION lib/${PROJECT_NAME})

install(TARGETS hull_footprint EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include PATTERN "benchmark.hpp" EXCLUDE)
install(DIRECTORY example/ DESTINATION share/${PROJECT_NAME}/example)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 urdfdom)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name polygon_ops robot_model projection footprint_models dynamic_footprint benchmark)
    ament_add_gtest(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} hull_footprint_benchmark_core)
    target_compile_definitions(test_${name} PRIVATE HULL_FOOTPRINT_EXAMPLE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/example")
  endforeach()
endif()

ament_package()
