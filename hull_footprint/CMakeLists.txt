cmake_minimum_required(VERSION 3.8)
project(hull_footprint)

find_package(ament_cmake REQUIRED)

# Ground projection, convex hull, padding and the publish rule of a configuration-dependent
# footprint. No ROS graph: the node lives in hull_footprint_ros.
add_library(hull_footprint
  src/polygon.cpp
  src/polygon_ops.cpp)
target_compile_features(hull_footprint PUBLIC cxx_std_17)
target_compile_options(hull_footprint PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(hull_footprint PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(hull_footprint PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

install(TARGETS hull_footprint EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_polygon_ops test/test_polygon_ops.cpp)
  target_link_libraries(test_polygon_ops hull_footprint)
endif()

ament_package()
