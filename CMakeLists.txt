cmake_minimum_required(VERSION 3.20)
project(pothole_detection CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

add_executable(pothole_detection main.cpp image.cpp plane.cpp
        sandbox.cpp)
target_link_libraries(pothole_detection PRIVATE Eigen3::Eigen)
target_compile_options(pothole_detection PRIVATE -Wall -Wextra)


target_compile_options(pothole_detection PRIVATE $<$<CONFIG:Debug>:-fsanitize=address,undefined>)
target_link_options(pothole_detection PRIVATE $<$<CONFIG:Debug>:-fsanitize=address,undefined>)
add_executable(sandbox Testing/sandbox.cpp)