cmake_minimum_required(VERSION 3.10)
project(truckscenes-devkit-cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Include directories
include_directories(include ../include)

# Find Dependencies
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

# Source files for Devkit Core
set(DEVKIT_SOURCES
    src/TruckScenes.cpp
    src/lzf.cpp
)

# Standalone Dashboard Utility
add_executable(test-sdk test_sdk.cpp ${DEVKIT_SOURCES})
target_link_libraries(test-sdk PRIVATE Threads::Threads Eigen3::Eigen ${OpenCV_LIBS})
