cmake_minimum_required(VERSION 3.14)

project(microtrack CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(microtrack src/kalman_filter.cpp src/track.cpp src/hungarian.cpp src/tracker.cpp)
target_include_directories(microtrack PUBLIC include)

if(MSVC)
    target_compile_options(microtrack PRIVATE /W4)
else()
    target_compile_options(microtrack PRIVATE -Wall -Wextra -Wpedantic)
endif()

enable_testing()
add_executable(test_kalman tests/test_kalman.cpp)
target_link_libraries(test_kalman PRIVATE microtrack)
add_test(NAME KalmanLinearTest COMMAND test_kalman)

add_executable(test_hungarian tests/test_hungarian.cpp)
target_link_libraries(test_hungarian PRIVATE microtrack)
add_test(NAME HungarianTest COMMAND test_hungarian)

add_executable(test_tracker tests/test_tracker.cpp)
target_link_libraries(test_tracker PRIVATE microtrack)
add_test(NAME TrackerTest COMMAND test_tracker)

option(MICROTRACK_BUILD_BENCHMARKS "Build benchmarks against OpenCV" OFF)

if(MICROTRACK_BUILD_BENCHMARKS)
    find_package(OpenCV REQUIRED COMPONENTS core video)
    add_executable(benchmark_tracker benchmarks/benchmark_tracker.cpp)
    target_link_libraries(benchmark_tracker PRIVATE microtrack ${OpenCV_LIBS})
    target_include_directories(benchmark_tracker PRIVATE ${OpenCV_INCLUDE_DIRS})
endif()