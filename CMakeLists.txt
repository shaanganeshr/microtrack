cmake_minimum_required(VERSION 3.14)

project(microtrack CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(microtrack src/kalman_filter.cpp)
target_include_directories(microtrack PUBLIC include)

if(MSVC)
    target_compile_options(microtrack PRIVATE /W4)
else()
    target_compile_options(microtrack PRIVATE -Wall -Wextra -Wpedantic)
endif()