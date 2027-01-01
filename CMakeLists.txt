cmake_minimum_required(VERSION 3.20)
project(visual-inertial-odometry LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


find_package(Eigen3 REQUIRED)

add_library(math INTERFACE)
target_include_directories(math INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(math INTERFACE Eigen3::Eigen)

add_library(core INTERFACE)
target_include_directories(core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(core INTERFACE math)

add_executable(app src/main.cpp)
target_link_libraries(app PRIVATE core)

include(FetchContent)

FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
)
FetchContent_MakeAvailable(googletest)

enable_testing()
add_executable(test_math tests/test_math.cpp)
target_link_libraries(test_math PRIVATE math GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(test_math)