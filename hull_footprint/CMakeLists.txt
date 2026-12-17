cmake_minimum_required(VERSION 3.20)
# The version is package.xml's: one place to bump it.
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/package.xml hull_footprint_version REGEX "<version>")
string(REGEX REPLACE ".*<version>([0-9.]+)</version>.*" "\\1" hull_footprint_version "${hull_footprint_version}")
project(hull_footprint VERSION ${hull_footprint_version} LANGUAGES CXX)

# Built at the top level: an ament package when ament is found (colcon, or a sourced shell), else a plain CMake package
# with its own package config. Pulled into another CMake project (FetchContent, add_subdirectory): the library only,
# installed with that plain package config, whatever the shell has sourced.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(hull_footprint_top_level ON)
  find_package(ament_cmake QUIET)
else()
  set(hull_footprint_top_level OFF)
endif()
if(hull_footprint_top_level AND NOT ament_cmake_FOUND)
  include(CTest)
endif()

# Eigen-heavy code: optimize unless the caller chose a build type.
if(hull_footprint_top_level AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Eigen3 REQUIRED)
find_package(urdfdom REQUIRED)
# The benchmark and the tests: built at the top level only.
option(HULL_FOOTPRINT_BUILD_TESTS "Build the tests" ${hull_footprint_top_level})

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
add_library(hull_footprint::hull_footprint ALIAS hull_footprint)
target_compile_features(hull_footprint PUBLIC cxx_std_17)
target_compile_options(hull_footprint PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(hull_footprint PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(hull_footprint PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(hull_footprint PUBLIC Eigen3::Eigen urdfdom::urdfdom_model)

install(TARGETS hull_footprint EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include PATTERN "benchmark.hpp" EXCLUDE)
install(DIRECTORY example/ DESTINATION share/${PROJECT_NAME}/example)

# The update-cost benchmark (JSON in and out); not part of the exported library.
if(hull_footprint_top_level OR HULL_FOOTPRINT_BUILD_TESTS)
  find_package(nlohmann_json REQUIRED)
  add_library(hull_footprint_benchmark_core STATIC src/benchmark.cpp)
  target_compile_options(hull_footprint_benchmark_core PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(hull_footprint_benchmark_core PUBLIC hull_footprint nlohmann_json::nlohmann_json)
  add_executable(hull_footprint_benchmark src/benchmark_main.cpp)
  target_compile_options(hull_footprint_benchmark PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(hull_footprint_benchmark hull_footprint_benchmark_core)
  install(TARGETS hull_footprint_benchmark DESTINATION lib/${PROJECT_NAME})
endif()

set(test_names polygon_ops robot_model projection footprint_models dynamic_footprint benchmark)
if(ament_cmake_FOUND)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 urdfdom)
  if(BUILD_TESTING AND HULL_FOOTPRINT_BUILD_TESTS)
    find_package(ament_cmake_gtest REQUIRED)
    foreach(name ${test_names})
      ament_add_gtest(test_${name} test/test_${name}.cpp)
      target_link_libraries(test_${name} hull_footprint_benchmark_core)
      target_compile_definitions(test_${name} PRIVATE HULL_FOOTPRINT_EXAMPLE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/example")
    endforeach()
  endif()
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  set(config_dir share/${PROJECT_NAME}/cmake)
  install(EXPORT export_${PROJECT_NAME} NAMESPACE hull_footprint:: FILE ${PROJECT_NAME}Targets.cmake
    DESTINATION ${config_dir})
  configure_package_config_file(cmake/${PROJECT_NAME}Config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake INSTALL_DESTINATION ${config_dir})
  write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
    COMPATIBILITY SameMinorVersion)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake DESTINATION ${config_dir})
  if(BUILD_TESTING AND HULL_FOOTPRINT_BUILD_TESTS)
    find_package(GTest REQUIRED)
    foreach(name ${test_names})
      add_executable(test_${name} test/test_${name}.cpp)
      target_link_libraries(test_${name} PRIVATE hull_footprint_benchmark_core GTest::gtest_main)
      target_compile_definitions(test_${name} PRIVATE HULL_FOOTPRINT_EXAMPLE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/example")
      add_test(NAME test_${name} COMMAND test_${name})
    endforeach()
  endif()
endif()
