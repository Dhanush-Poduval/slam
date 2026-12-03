cmake_minimum_required(VERSION 3.31.6)

cmake_policy(SET CMP0144 NEW)

project(Mario VERSION 0.1 LANGUAGES CXX)

# --------------------------------------------------
# Compiler settings
# --------------------------------------------------

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_BUILD_TYPE Debug)

# --------------------------------------------------
# Prefer Nix's FLANN installation
# --------------------------------------------------

set(FLANN_ROOT
    "/nix/store/zc10ra4j97rh37k9q7ijm59na1r51nri-flann-1.9.1"
    CACHE PATH "Nix FLANN installation"
    FORCE
)

set(ENV{PKG_CONFIG_PATH}
    "/nix/store/zc10ra4j97rh37k9q7ijm59na1r51nri-flann-1.9.1/lib/pkgconfig:$ENV{PKG_CONFIG_PATH}"
)

# PCL's FindFLANN.cmake first tries:
# find_package(flann NO_MODULE ...)
# Disable that optional config lookup so PCL can fall back to pkg-config.
set(CMAKE_DISABLE_FIND_PACKAGE_flann TRUE)

find_path(FLANN_INCLUDE_DIR
    NAMES flann/flann.hpp
    HINTS
        "/nix/store/zc10ra4j97rh37k9q7ijm59na1r51nri-flann-1.9.1/include"
    NO_DEFAULT_PATH
    REQUIRED
)

find_library(FLANN_LIBRARY
    NAMES flann_cpp
    HINTS
        "/nix/store/zc10ra4j97rh37k9q7ijm59na1r51nri-flann-1.9.1/lib"
    NO_DEFAULT_PATH
    REQUIRED
)

# --------------------------------------------------
# Dependencies
# --------------------------------------------------

find_package(yasmin REQUIRED)
find_package(realsense2 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(onnxruntime REQUIRED)

find_package(
    Boost 1.87.0
    COMPONENTS program_options
    REQUIRED
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

find_package(rerun_sdk REQUIRED)
find_package(GLEW REQUIRED)
find_package(stella_vslam REQUIRED)
find_package(cppzmq 4.11.0 REQUIRED)

find_package(fmt CONFIG REQUIRED)
find_package(spdlog REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ompl 1.7.0 REQUIRED)

find_package(PkgConfig REQUIRED)

# Prefer Nix's fmt headers.
include_directories(
    BEFORE SYSTEM
    "${fmt_DIR}/../../../include"
)

pkg_check_modules(Asio asio)
pkg_check_modules(Cobs cobs)

# --------------------------------------------------
# Utils
# --------------------------------------------------

add_library(utils src/utils.cpp)

target_include_directories(utils PUBLIC
    include
    ${realsense2_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${spdlog_DIR}
)

target_link_libraries(utils PUBLIC
    realsense2
    ${OpenCV_LIBS}
    cppzmq
    Eigen3::Eigen
    spdlog::spdlog
    slam
)

# --------------------------------------------------
# Serial
# --------------------------------------------------

add_library(serial src/serial.cpp)

target_include_directories(serial PUBLIC
    include
    ${Cobs_INCLUDE_DIRS}
    ${Asio_INCLUDE_DIRS}
)

target_link_libraries(serial PUBLIC
    ${Cobs_LDFLAGS}
)

# --------------------------------------------------
# SLAM
# --------------------------------------------------

add_library(slam src/slam.cpp)

target_include_directories(slam PUBLIC
    include
    ${rerun_sdk_INCLUDE_DIRS}
    ${GLEW_INCLUDE_DIRS}
    ${Pangolin_INCLUDE_DIRS}
)

target_link_libraries(slam PUBLIC
    utils
    rerun_sdk
    Eigen3::Eigen
    stella_vslam::stella_vslam
    ${GLEW_LIBS}
    ${Pangolin_LIBS}
)

# --------------------------------------------------
# Navigation
# --------------------------------------------------

add_library(nav src/nav.cpp)

target_include_directories(nav PUBLIC
    include
    ${PCL_INCLUDE_DIRS}
    ${rerun_sdk_INCLUDE_DIRS}
    "${FLANN_INCLUDE_DIR}"
)

target_link_libraries(nav PUBLIC
    ${PCL_LIBRARIES}
    "${FLANN_LIBRARY}"
    Eigen3::Eigen
    grid_map_core
    yaml-cpp
    ompl::ompl
    rerun_sdk
    realsense2
    fmt::fmt
)

# --------------------------------------------------
# PID
# --------------------------------------------------

add_library(pid src/pid.cpp)

target_include_directories(pid PUBLIC
    include
)

# --------------------------------------------------
# Tests
# --------------------------------------------------

option(BUILD_TESTS "Build Test Scripts" ON)

if(BUILD_TESTS)

    # Serial test
    add_executable(serial_test src/serial.cpp)

    target_compile_definitions(serial_test PRIVATE
        SERIAL_TEST_CPP=1
    )

    target_link_libraries(serial_test PRIVATE
        serial
    )

    # SLAM test
    add_executable(slam_test src/slam.cpp)

    target_compile_definitions(slam_test PRIVATE
        SLAM_TEST_CPP=1
    )

    target_include_directories(slam_test PRIVATE
        slam
    )

    target_link_libraries(slam_test PRIVATE
        slam
    )

    # Utils test
    add_executable(utils_test src/utils.cpp)

    target_compile_definitions(utils_test PRIVATE
        UTILS_TEST_CPP=1
    )

    target_include_directories(utils_test PRIVATE
        utils
    )

    target_link_libraries(utils_test PRIVATE
        utils
    )

    # PID test
    add_executable(pid_test src/pid.cpp)

    target_compile_definitions(pid_test PRIVATE
        PID_TEST_CPP=1
    )

    target_include_directories(pid_test PRIVATE
        pid
        slam
        serial
    )

    target_link_libraries(pid_test PRIVATE
        pid
        slam
        serial
    )

    # Navigation test
    add_executable(nav_test src/nav.cpp)

    target_compile_definitions(nav_test PRIVATE
        NAV_TEST=1
    )

    target_include_directories(nav_test PRIVATE
        nav
    )

    target_link_libraries(nav_test PRIVATE
        nav
    )

endif()

# --------------------------------------------------
# Main executable
# --------------------------------------------------

add_executable(mario src/mario.cpp)

target_include_directories(mario PRIVATE
    yasmin
    slam
    serial
    utils
    nav
    pid
)

target_link_libraries(mario PRIVATE
    yasmin
    Boost::program_options
    slam
    utils
    serial
    nav
    pid
)
