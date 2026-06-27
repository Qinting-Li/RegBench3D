cmake_minimum_required(VERSION 3.16)
project(RobustICPRegistrationLab VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_TESTS "Build unit tests" ON)
option(ENABLE_CUDA_BACKEND "Enable optional CUDA backend hooks" OFF)
option(ENABLE_PCL_BASELINE "Enable optional PCL baseline checks" OFF)

find_package(Eigen3 CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(PCL CONFIG QUIET COMPONENTS common io kdtree features filters registration)

add_library(registration_lab
    src/registration/icp_point_to_point.cpp
    src/registration/icp_point_to_plane.cpp
    src/registration/gicp.cpp
    src/registration/ndt.cpp
    src/registration/colored_icp.cpp
    src/metrics/registration_metrics.cpp
    src/metrics/degeneracy_metrics.cpp
    src/utils/pointcloud_io.cpp
    src/utils/transform_utils.cpp
)

target_include_directories(registration_lab PUBLIC include)
if(TARGET yaml-cpp::yaml-cpp)
    set(REGISTRATION_LAB_YAML_TARGET yaml-cpp::yaml-cpp)
else()
    set(REGISTRATION_LAB_YAML_TARGET yaml-cpp)
endif()

target_link_libraries(registration_lab PUBLIC Eigen3::Eigen ${REGISTRATION_LAB_YAML_TARGET})

if(PCL_FOUND)
    target_compile_definitions(registration_lab PUBLIC REGISTRATION_LAB_WITH_PCL=1)
    target_include_directories(registration_lab PUBLIC ${PCL_INCLUDE_DIRS})
    target_link_libraries(registration_lab PUBLIC ${PCL_LIBRARIES})
else()
    message(STATUS "PCL was not found. Built-in ASCII PCD/PLY and KITTI .bin IO will be used.")
endif()

if(ENABLE_CUDA_BACKEND)
    target_compile_definitions(registration_lab PUBLIC REGISTRATION_LAB_ENABLE_CUDA=1)
endif()

if(ENABLE_PCL_BASELINE)
    target_compile_definitions(registration_lab PUBLIC REGISTRATION_LAB_ENABLE_PCL_BASELINE=1)
endif()

function(add_lab_app name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE registration_lab)
endfunction()

add_lab_app(generate_synthetic_cases src/apps/generate_synthetic_cases.cpp)
add_lab_app(run_registration src/apps/run_registration.cpp)
add_lab_app(run_benchmark src/apps/run_benchmark.cpp)

if(BUILD_TESTS)
    include(CTest)
    find_package(GTest CONFIG REQUIRED)
    add_executable(registration_lab_tests
        tests/test_transform_estimation.cpp
        tests/test_icp_convergence.cpp
        tests/test_metrics.cpp
        tests/test_degeneracy_metrics.cpp
        tests/test_pointcloud_io.cpp
    )
    target_link_libraries(registration_lab_tests PRIVATE registration_lab GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(registration_lab_tests)
endif()
