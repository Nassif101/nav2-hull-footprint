# Uses an installed hull_footprint without ament: cmake -S test/consumer -B build -DCMAKE_PREFIX_PATH=<prefix>
cmake_minimum_required(VERSION 3.16)
project(hull_footprint_consumer LANGUAGES CXX)
find_package(hull_footprint CONFIG REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE hull_footprint::hull_footprint)
