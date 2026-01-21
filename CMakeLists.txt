cmake_minimum_required(VERSION 3.16)
project(geomlib_reorg LANGUAGES CXX)

add_library(geomlib INTERFACE)
target_include_directories(geomlib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(geomlib INTERFACE cxx_std_14)

add_executable(geom_demo examples/demo.cpp)
target_link_libraries(geom_demo PRIVATE geomlib)
