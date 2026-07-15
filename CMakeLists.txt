# iKalibr: Unified Targetless Spatiotemporal Calibration Framework
# Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
# https://github.com/Unsigned-Long/iKalibr.git
#
# Author: Shuolong Chen (shlchen@whu.edu.cn)
# GitHub: https://github.com/Unsigned-Long
#  ORCID: 0000-0002-5283-9057
#
# Purpose: See .h/.hpp file.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * The names of its contributors can not be
#   used to endorse or promote products derived from this software without
#   specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

cmake_minimum_required(VERSION 3.10)
project(ikalibr)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(USE_CMAKE_UNITY_BUILD ON CACHE BOOL "whether use 'CMAKE_UNITY_BUILD' in building")
set(IKALIBR_THIRDPARTY_PREFIX "" CACHE PATH "Prefix containing prebuilt iKalibr dependencies")
option(IKALIBR_ENABLE_NATIVE_ARCH "Enable -march=native in release builds" ON)
option(IKALIBR_WITH_ROS "Build legacy ROS1 rosbag adapters and tools" OFF)
set(_IKALIBR_ENGINE_DEFAULT OFF)
if (IKALIBR_THIRDPARTY_PREFIX OR
    (DEFINED ENV{IKALIBR_THIRDPARTY_PREFIX} AND
     NOT "$ENV{IKALIBR_THIRDPARTY_PREFIX}" STREQUAL ""))
    set(_IKALIBR_ENGINE_DEFAULT ON)
endif ()
option(IKALIBR_BUILD_CALIBRATION_ENGINE
       "Build the full calibration engine for the ROS-free CLI" ${_IKALIBR_ENGINE_DEFAULT})
set(IKALIBR_EXTERNAL_DATASET_ROOT "" CACHE PATH "Optional AIV5 extraction used by external CTest")
add_definitions(-DIKALIBR_SHARE_DIR="${CMAKE_INSTALL_FULL_DATADIR}/ikalibr")

if (${CMAKE_VERSION} VERSION_GREATER_EQUAL "3.16" AND USE_CMAKE_UNITY_BUILD)
    set(CMAKE_UNITY_BUILD ON)
    message(STATUS "use 'CMAKE_UNITY_BUILD' in building!")
else ()
    message(STATUS "do not use 'CMAKE_UNITY_BUILD' in building!")
endif ()

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++17)
set(CMAKE_BUILD_TYPE "RELEASE")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}  -Wall   -O3")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall   -O3")
if (IKALIBR_ENABLE_NATIVE_ARCH)
    set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -march=native")
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -march=native")
endif ()

if (NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
    set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif ()

if (NOT IKALIBR_WITH_ROS)
    include(CTest)

    find_package(Eigen3 REQUIRED)
    find_package(OpenCV REQUIRED)
    find_package(PCL REQUIRED COMPONENTS common io)
    find_package(yaml-cpp REQUIRED)

    add_definitions(-DPCL_NO_PRECOMPILE)

    add_library(ikalibr_dataset SHARED
            src/dataset/directory_dataset_source.cpp
            src/dataset/preflight_validator.cpp
            src/dataset/standalone_cli.cpp
            src/sensor/camera.cpp
            src/sensor/imu.cpp
            src/sensor/lidar.cpp)
    target_include_directories(ikalibr_dataset PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ikalibr>
            ${PCL_INCLUDE_DIRS})
    target_link_libraries(ikalibr_dataset PUBLIC
            Eigen3::Eigen
            ${OpenCV_LIBS}
            ${PCL_LIBRARIES}
            yaml-cpp)
    target_compile_features(ikalibr_dataset PUBLIC cxx_std_17)

    add_executable(ikalibr_prog exe/standalone/dataset_main.cpp)
    target_link_libraries(ikalibr_prog PRIVATE ikalibr_dataset)
    add_executable(ikalibr_imu_intri_calib exe/standalone/dataset_main.cpp)
    target_compile_definitions(ikalibr_imu_intri_calib PRIVATE IKALIBR_IMU_INTRINSIC_CLI=1)
    target_link_libraries(ikalibr_imu_intri_calib PRIVATE ikalibr_dataset)
    set_target_properties(ikalibr_prog ikalibr_imu_intri_calib PROPERTIES
            INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")

    set(IKALIBR_DATASET_WITH_CEREAL OFF)

    if (BUILD_TESTING)
        add_executable(ikalibr_dataset_tests tests/test_dataset_source.cpp)
        target_link_libraries(ikalibr_dataset_tests PRIVATE ikalibr_dataset)
        add_test(NAME dataset_source COMMAND ikalibr_dataset_tests)
        if (UNIX AND NOT APPLE)
            add_test(NAME standalone_no_ros_linkage
                     COMMAND ${CMAKE_COMMAND}
                             -DBINARIES=$<TARGET_FILE:ikalibr_prog>\;$<TARGET_FILE:ikalibr_imu_intri_calib>
                             -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_no_ros_linkage.cmake)
        endif ()
        if (IKALIBR_EXTERNAL_DATASET_ROOT)
            add_executable(ikalibr_external_dataset_tests tests/test_external_dataset.cpp)
            target_link_libraries(ikalibr_external_dataset_tests PRIVATE ikalibr_dataset)
            add_test(NAME external_dataset
                     COMMAND ikalibr_external_dataset_tests
                             ${IKALIBR_EXTERNAL_DATASET_ROOT}
                             ${CMAKE_CURRENT_SOURCE_DIR}/config/datasets/aiv5-uturn)
        endif ()
    endif ()

    if (IKALIBR_BUILD_CALIBRATION_ENGINE)
        if (NOT IKALIBR_THIRDPARTY_PREFIX AND
            DEFINED ENV{IKALIBR_THIRDPARTY_PREFIX} AND
            NOT "$ENV{IKALIBR_THIRDPARTY_PREFIX}" STREQUAL "")
            set(IKALIBR_THIRDPARTY_PREFIX "$ENV{IKALIBR_THIRDPARTY_PREFIX}")
        endif ()
        if (IKALIBR_THIRDPARTY_PREFIX)
            list(INSERT CMAKE_PREFIX_PATH 0 "${IKALIBR_THIRDPARTY_PREFIX}")
            set(tiny-viewer_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/tiny-viewer)
            set(ctraj_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/ctraj)
            set(ufomap_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/ufomap)
            set(ufomap_INCLUDE_DIR ${IKALIBR_THIRDPARTY_PREFIX}/include)
            set(veta_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/veta)
            set(opengv_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/opengv-1.0)
        endif ()
        find_package(tiny-viewer REQUIRED)
        find_package(ctraj REQUIRED)
        find_package(ufomap REQUIRED)
        find_package(veta REQUIRED)
        find_package(opengv REQUIRED)
        find_package(magic_enum REQUIRED)
        find_path(IKALIBR_CEREAL_INCLUDE_DIR cereal/cereal.hpp)
        if (NOT IKALIBR_CEREAL_INCLUDE_DIR)
            message(FATAL_ERROR
                    "IKALIBR_BUILD_CALIBRATION_ENGINE requires cereal/cereal.hpp")
        endif ()
        if (NOT TARGET cereal::cereal)
            add_library(cereal::cereal INTERFACE IMPORTED)
            set_target_properties(cereal::cereal PROPERTIES
                    INTERFACE_INCLUDE_DIRECTORIES "${IKALIBR_CEREAL_INCLUDE_DIR}")
        endif ()
        find_package(OpenMP)
        find_package(PCL REQUIRED)

        set(IKALIBR_DATASET_WITH_CEREAL ON)
        target_compile_definitions(ikalibr_dataset PUBLIC IKALIBR_WITH_CEREAL=1)
        target_link_libraries(ikalibr_dataset PUBLIC cereal::cereal)

        file(GLOB IKALIBR_ENGINE_UTIL_SRC src/util/*.cpp)
        file(GLOB IKALIBR_ENGINE_CONFIG_SRC src/config/*.cpp)
        file(GLOB IKALIBR_ENGINE_FACTOR_SRC src/factor/*.cpp)
        file(GLOB IKALIBR_ENGINE_VIEWER_SRC src/viewer/*.cpp)
        file(GLOB IKALIBR_ENGINE_CORE_SRC src/core/*.cpp)
        file(GLOB IKALIBR_ENGINE_CALIB_SRC src/calib/*.cpp)
        file(GLOB IKALIBR_ENGINE_SOLVER_SRC src/solver/*.cpp)
        set(IKALIBR_ENGINE_SENSOR_SRC
                src/sensor/event.cpp
                src/sensor/radar.cpp
                src/sensor/rgbd.cpp
                src/sensor/sensor_model.cpp)

        add_library(ikalibr_engine STATIC
                ${IKALIBR_ENGINE_UTIL_SRC}
                ${IKALIBR_ENGINE_SENSOR_SRC}
                ${IKALIBR_ENGINE_CONFIG_SRC}
                ${IKALIBR_ENGINE_FACTOR_SRC}
                ${IKALIBR_ENGINE_VIEWER_SRC}
                ${IKALIBR_ENGINE_CORE_SRC}
                ${IKALIBR_ENGINE_CALIB_SRC}
                ${IKALIBR_ENGINE_SOLVER_SRC})
        set_target_properties(ikalibr_engine PROPERTIES UNITY_BUILD OFF)
        target_compile_definitions(ikalibr_engine PUBLIC
                MAGIC_ENUM_RANGE_MIN=0
                MAGIC_ENUM_RANGE_MAX=1023)
        target_include_directories(ikalibr_engine PUBLIC
                ${CMAKE_CURRENT_SOURCE_DIR}/include
                ${ufomap_INCLUDE_DIR}
                ${PCL_INCLUDE_DIRS})
        target_compile_features(ikalibr_engine PUBLIC cxx_std_17)
        target_link_libraries(ikalibr_engine PUBLIC
                ikalibr_dataset
                ctraj
                veta
                UFO::Map
                opengv
                ${OpenCV_LIBS}
                ${PCL_LIBRARIES}
                ${YAML_CPP_LIBRARIES})
        if (OpenMP_CXX_FOUND)
            target_link_libraries(ikalibr_engine PUBLIC OpenMP::OpenMP_CXX)
        endif ()

        foreach (target ikalibr_prog ikalibr_imu_intri_calib)
            target_sources(${target} PRIVATE
                    src/dataset/calibration_runner.cpp
                    src/nofree/imu_intri_calib.cpp)
            target_compile_definitions(${target} PRIVATE IKALIBR_CALIBRATION_ENGINE=1)
            target_link_libraries(${target} PRIVATE
                    ikalibr_engine
                    ${YAML_CPP_LIBRARIES})
        endforeach ()
        if (BUILD_TESTING)
            add_test(NAME calibration_engine_help COMMAND ikalibr_prog --help)
        endif ()
    endif ()

    install(TARGETS ikalibr_dataset
            EXPORT iKalibrDatasetTargets
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
    install(TARGETS ikalibr_prog ikalibr_imu_intri_calib
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
            )
    configure_package_config_file(
            cmake/ikalibr-config.cmake.in
            ${CMAKE_CURRENT_BINARY_DIR}/ikalibr-config.cmake
            INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ikalibr)
    write_basic_package_version_file(
            ${CMAKE_CURRENT_BINARY_DIR}/ikalibr-config-version.cmake
            VERSION 1.0.0
            COMPATIBILITY SameMajorVersion)
    install(EXPORT iKalibrDatasetTargets
            FILE iKalibrDatasetTargets.cmake
            NAMESPACE iKalibr::
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ikalibr)
    install(FILES
            ${CMAKE_CURRENT_BINARY_DIR}/ikalibr-config.cmake
            ${CMAKE_CURRENT_BINARY_DIR}/ikalibr-config-version.cmake
            DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ikalibr)
    install(FILES
            include/dataset/dataset_source.h
            include/dataset/directory_dataset_source.h
            include/dataset/preflight_validator.h
            include/dataset/standalone_cli.h
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ikalibr/dataset)
    install(FILES
            include/sensor/camera.h
            include/sensor/imu.h
            include/sensor/lidar.h
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ikalibr/sensor)
    install(FILES include/util/cloud_define.hpp
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ikalibr/util)
    install(DIRECTORY config/datasets/
            DESTINATION ${CMAKE_INSTALL_DATADIR}/ikalibr/datasets
            FILES_MATCHING PATTERN "*.yaml" PATTERN "*.yml")
    install(FILES
            config/imu-intri.yaml
            config/cam-intri-pinhole-brown.yaml
            config/cam-intri-pinhole-fisheye.yaml
            config/spat-temp-priori.yaml
            DESTINATION ${CMAKE_INSTALL_DATADIR}/ikalibr)
    install(FILES model/ikalibr.obj
            DESTINATION ${CMAKE_INSTALL_DATADIR}/ikalibr/model)

    return()
endif ()

add_definitions(-DIKALIBR_WITH_ROS=1)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
        roscpp
        rospy
        std_msgs
        geometry_msgs
        sensor_msgs
        rosbag
        cv_bridge
        message_generation
        velodyne_msgs
        velodyne_pointcloud
)

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
add_message_files(
        FILES

        AinsteinRadarTarget.msg
        AinsteinRadarTargetArray.msg

        SbgImuStatus.msg
        SbgImuData.msg

        LivoxCustomPoint.msg
        LivoxCustomMsg.msg

        AWR1843RadarScan.msg
        AWR1843RadarScanCustom.msg

        PropheseeEvent.msg
        PropheseeEventArray.msg

        DVSEvent.msg
        DVSEventArray.msg
)

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
# add_action_files(
#   FILES
#   Action1.action
#   Action2.action
# )

## Generate added messages and services with any dependencies listed here
generate_messages(
        DEPENDENCIES
        std_msgs
        geometry_msgs
)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###########
## Build ##
###########

if (IKALIBR_THIRDPARTY_PREFIX)
    list(INSERT CMAKE_PREFIX_PATH 0 "${IKALIBR_THIRDPARTY_PREFIX}")
    set(tiny-viewer_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/tiny-viewer)
    set(ctraj_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/ctraj)
    set(ufomap_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/ufomap)
    set(ufomap_INCLUDE_DIR ${IKALIBR_THIRDPARTY_PREFIX}/include)
    set(veta_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/veta)
    set(opengv_DIR ${IKALIBR_THIRDPARTY_PREFIX}/lib/cmake/opengv-1.0)
else ()
    set(tiny-viewer_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj/thirdparty/tiny-viewer-install/lib/cmake/tiny-viewer)
    set(ctraj_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj-install/lib/cmake/ctraj)
    set(ufomap_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ufomap-install/lib/cmake/ufomap)
    set(ufomap_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ufomap-install/include)
    set(veta_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/veta-install/lib/cmake/veta)
    set(opengv_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/opengv-install/lib/cmake/opengv-1.0)
endif ()
find_package(tiny-viewer)
find_package(ctraj)
find_package(ufomap)
include_directories(${ufomap_INCLUDE_DIR})
find_package(veta)
find_package(opengv)

find_package(OpenMP)
if (OPENMP_FOUND)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif ()

find_package(magic_enum)
# magic_enum works in range of [MAGIC_ENUM_RANGE_MIN, MAGIC_ENUM_RANGE_MAX]
add_definitions(-DMAGIC_ENUM_RANGE_MIN=0)
# 1024 = 2^10
add_definitions(-DMAGIC_ENUM_RANGE_MAX=1023)
find_package(yaml-cpp)
find_package(PCL REQUIRED)

#define PCL_NO_PRECOMPILE [it's very important for Custom pcl Point type]
add_definitions(-DPCL_NO_PRECOMPILE)

aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/calib CALIB_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/solver SOLVER_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/core CORE_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/sensor SENSOR_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/config CONFIG_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/viewer VIEWER_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/util UTIL_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/factor FACTOR_SRC_FILES)
aux_source_directory(${CMAKE_CURRENT_SOURCE_DIR}/src/dataset DATASET_SRC_FILES)
list(REMOVE_ITEM DATASET_SRC_FILES
        ${CMAKE_CURRENT_SOURCE_DIR}/src/dataset/calibration_runner.cpp)


## Specify additional locations of header files
## Your package locations should be listed before other locations
###################
# libikalibr_util #
###################
add_library(
        ${PROJECT_NAME}_util SHARED
        # source files
        ${UTIL_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_util PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_util PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
)

#####################
# libikalibr_sensor #
#####################
add_library(
        ${PROJECT_NAME}_sensor SHARED
        # source files
        ${SENSOR_SRC_FILES}
        ${DATASET_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_sensor PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_sensor PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
        ${OpenCV_LIBS}
        ${PCL_LIBRARIES}
        ${YAML_CPP_LIBRARIES}
)
add_dependencies(
        ${PROJECT_NAME}_sensor
        ${${PROJECT_NAME}_EXPORTED_TARGETS}
        ${catkin_EXPORTED_TARGETS}
)

#####################
# libikalibr_config #
#####################
add_library(
        ${PROJECT_NAME}_config SHARED
        # source files
        ${CONFIG_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_config PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_config PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
)

#####################
# libikalibr_factor #
#####################
add_library(
        ${PROJECT_NAME}_factor SHARED
        # source files
        ${FACTOR_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_factor PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_factor PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
        UFO::Map
        opengv
)
######################
# precompile headers #
######################
#file(GLOB FACTOR_HEADER_FILES "${CMAKE_CURRENT_SOURCE_DIR}/include/factor/*.h"
#        "${CMAKE_CURRENT_SOURCE_DIR}/include/factor/*.hpp")
#target_precompile_headers(
#        ${PROJECT_NAME}_factor PUBLIC
#        ${FACTOR_HEADER_FILES}
#)

#####################
# libikalibr_viewer #
#####################
add_library(
        ${PROJECT_NAME}_viewer SHARED
        # source files
        ${VIEWER_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_viewer PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_viewer PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
        UFO::Map
        opengv
)
#target_precompile_headers(
#        ${PROJECT_NAME}_viewer REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
###################
# libikalibr_core #
###################
add_library(
        ${PROJECT_NAME}_core SHARED
        # source files
        ${CORE_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_core PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_core PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
        opengv
        UFO::Map
)
#target_precompile_headers(
#        ${PROJECT_NAME}_core REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
####################
# libikalibr_calib #
####################
add_library(
        ${PROJECT_NAME}_calib SHARED
        # source files
        ${CALIB_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_calib PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_calib PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty
        ctraj
        veta
        opengv
)
#target_precompile_headers(
#        ${PROJECT_NAME}_calib REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
#####################
# libikalibr_solver #
#####################
add_library(
        ${PROJECT_NAME}_solver SHARED
        # source files
        ${SOLVER_SRC_FILES}
)

target_include_directories(
        ${PROJECT_NAME}_solver PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(
        ${PROJECT_NAME}_solver PUBLIC
        ${catkin_LIBRARIES}
        # thirdparty

        veta
        ctraj
        opengv
)
#target_precompile_headers(
#        ${PROJECT_NAME}_solver REUSE_FROM
#        ${PROJECT_NAME}_factor
#)
###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
        # INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
        #        LIBRARIES ${PROJECT_NAME}
        CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs message_runtime
        #  DEPENDS system_lib
)

## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/ikalibr.cpp
# )

## Add cmake target dependencies of the library
## as an example, code may need to be generated before libraries
## either from message generation or dynamic reconfigure
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Declare a C++ executable
## With catkin_make all packages are built within a single CMake context
## The recommended prefix ensures that target names across packages don't collide
# add_executable(${PROJECT_NAME}_node src/ikalibr_node.cpp)

add_executable(
        ${PROJECT_NAME}_prog
        exe/solver/main.cpp
)
add_executable(
        ${PROJECT_NAME}_learn
        exe/nofree/learn.cpp
        src/nofree/logo_svg.cpp
        src/nofree/data_collect_demo.cpp
)
add_executable(
        ${PROJECT_NAME}_lidar_map_viewer
        exe/tool/lidar_map_viewer.cpp
)
add_executable(
        ${PROJECT_NAME}_data_format_transformer
        exe/tool/data_format_transformer.cpp
)
add_executable(
        ${PROJECT_NAME}_bag_merge
        exe/tool/bag_merge.cpp
        src/nofree/bag_merge.cpp
)
add_executable(
        ${PROJECT_NAME}_bag_topic_downsample
        exe/tool/bag_topic_downsample.cpp
)
add_executable(
        ${PROJECT_NAME}_imgs_to_bag
        exe/tool/imgs_to_bag.cpp
)
add_executable(
        ${PROJECT_NAME}_imu_intri_calib
        exe/tool/imu_intri_calib.cpp
        src/nofree/imu_intri_calib.cpp
)
add_executable(
        ${PROJECT_NAME}_raw_inertial_to_bag
        exe/tool/raw_inertial_to_bag.cpp
)

## Rename C++ executable without prefix
## The above recommended prefix causes long target names, the following renames the
## target back to the shorter version for ease of user use
## e.g. "rosrun someones_pkg node" instead of "rosrun someones_pkg someones_pkg_node"
# set_target_properties(${PROJECT_NAME}_node PROPERTIES OUTPUT_NAME node PREFIX "")

## Add cmake target dependencies of the executable
## same as for the library above
# add_dependencies(${PROJECT_NAME}_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
# target_link_libraries(${PROJECT_NAME}_node
#   ${catkin_LIBRARIES}
# )
###################
# libikalibr_prog #
###################
target_include_directories(
        ${PROJECT_NAME}_prog PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_prog PRIVATE

        # the dependent library is placed after the library that depends on it.
        ${PROJECT_NAME}_solver
        ${PROJECT_NAME}_calib
        ${PROJECT_NAME}_factor
        ${PROJECT_NAME}_core
        ${PROJECT_NAME}_viewer
        ${PROJECT_NAME}_sensor
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_util

        # thirdparty
        ${YAML_CPP_LIBRARIES}
)
####################
# libikalibr_learn #
####################
target_include_directories(
        ${PROJECT_NAME}_learn PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_learn PRIVATE

        # iKalibr libraries
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_util

        # thirdparty
        ${YAML_CPP_LIBRARIES}
)
###############################
# libikalibr_lidar_map_viewer #
###############################
target_include_directories(
        ${PROJECT_NAME}_lidar_map_viewer PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_lidar_map_viewer PRIVATE

        # thirdparty
        ${PROJECT_NAME}_util
)
######################################
# libikalibr_data_format_transformer #
######################################
target_include_directories(
        ${PROJECT_NAME}_data_format_transformer PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_data_format_transformer PRIVATE

        # the dependent library is placed after the library that depends on it.
        ${PROJECT_NAME}_calib
        ${PROJECT_NAME}_factor
        ${PROJECT_NAME}_core
        ${PROJECT_NAME}_viewer
        ${PROJECT_NAME}_sensor
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_util

        # thirdparty
        ${YAML_CPP_LIBRARIES}
)
########################
# libikalibr_bag_merge #
########################
target_include_directories(
        ${PROJECT_NAME}_bag_merge PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_bag_merge PRIVATE

        # thirdparty
        ${PROJECT_NAME}_util
        ${YAML_CPP_LIBRARIES}
)
###################################
# libikalibr_bag_topic_downsample #
###################################
target_include_directories(
        ${PROJECT_NAME}_bag_topic_downsample PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_bag_topic_downsample PRIVATE

        # thirdparty
        ${PROJECT_NAME}_util
        ${YAML_CPP_LIBRARIES}
)
##########################
# libikalibr_imgs_to_bag #
##########################
target_include_directories(
        ${PROJECT_NAME}_imgs_to_bag PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_imgs_to_bag PRIVATE

        # thirdparty
        ${PROJECT_NAME}_util
)
##############################
# libikalibr_imu_intri_calib #
##############################
target_include_directories(
        ${PROJECT_NAME}_imu_intri_calib PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_imu_intri_calib PRIVATE

        # the dependent library is placed after the library that depends on it.
        ${PROJECT_NAME}_calib
        ${PROJECT_NAME}_factor
        ${PROJECT_NAME}_core
        ${PROJECT_NAME}_viewer
        ${PROJECT_NAME}_sensor
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_util

        # thirdparty
        ${YAML_CPP_LIBRARIES}
)
##################################
# libikalibr_raw_inertial_to_bag #
##################################
target_include_directories(
        ${PROJECT_NAME}_raw_inertial_to_bag PUBLIC
        # include
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
        ${PROJECT_NAME}_raw_inertial_to_bag PRIVATE

        # thirdparty
        ${PROJECT_NAME}_util
)

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_executables.html
install(TARGETS
        ${PROJECT_NAME}_prog
        ${PROJECT_NAME}_learn
        ${PROJECT_NAME}_lidar_map_viewer
        ${PROJECT_NAME}_data_format_transformer
        ${PROJECT_NAME}_bag_merge
        ${PROJECT_NAME}_bag_topic_downsample
        ${PROJECT_NAME}_imgs_to_bag
        ${PROJECT_NAME}_imu_intri_calib
        ${PROJECT_NAME}_raw_inertial_to_bag
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Set RPATH for executables to find installed libraries
set_target_properties(${PROJECT_NAME}_prog PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_learn PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_lidar_map_viewer PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_data_format_transformer PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_bag_merge PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_bag_topic_downsample PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_imgs_to_bag PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_imu_intri_calib PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")
set_target_properties(${PROJECT_NAME}_raw_inertial_to_bag PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_LIB_DESTINATION}")

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
install(TARGETS
        ${PROJECT_NAME}_util
        ${PROJECT_NAME}_sensor
        ${PROJECT_NAME}_config
        ${PROJECT_NAME}_factor
        ${PROJECT_NAME}_viewer
        ${PROJECT_NAME}_core
        ${PROJECT_NAME}_calib
        ${PROJECT_NAME}_solver
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

## Mark cpp header files for installation
install(DIRECTORY include/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.h"
        PATTERN "*.hpp"
        PATTERN ".svn" EXCLUDE
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY launch/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
        FILES_MATCHING PATTERN "*.launch"
)

## Mark Python scripts for installation
install(DIRECTORY script/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/script
        FILES_MATCHING PATTERN "*.py"
        PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY model/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/model
        FILES_MATCHING PATTERN "*.obj"
)

## Install third-party libraries
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj/thirdparty/tiny-viewer-install/lib/
        DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ctraj-install/lib/
        DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/veta-install/lib/
        DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/opengv-install/lib/
        DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        FILES_MATCHING PATTERN "*.so*"
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ufomap-install/lib/
        DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        FILES_MATCHING PATTERN "*.so*"
)

## Install config files
install(DIRECTORY config/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
        FILES_MATCHING
        PATTERN "*.yaml"
        PATTERN "*.yml"
        PATTERN "*.json"
)

#############
## Testing ##
#############

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_ikalibr.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
