# Standalone build of the CBF core as a shared library for the local 2D simulation.
# Not part of the catkin package: build with
#   cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release && cmake --build sim/build
cmake_minimum_required(VERSION 3.18)
project(composite_cbf_sim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Eigen: use an installed one if available, otherwise fetch the headers (no build, no install)
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(TARGET Eigen3::Eigen)
    message(STATUS "Using installed Eigen ${Eigen3_VERSION}")
    set(EIGEN_TARGET Eigen3::Eigen)
else()
    message(STATUS "Eigen not found, fetching Eigen 3.4.0 headers")
    include(FetchContent)
    FetchContent_Declare(eigen
        URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SOURCE_SUBDIR do_not_configure  # headers only, skip Eigen's own CMake project
    )
    FetchContent_MakeAvailable(eigen)
    add_library(eigen_headers INTERFACE)
    target_include_directories(eigen_headers SYSTEM INTERFACE ${eigen_SOURCE_DIR})
    set(EIGEN_TARGET eigen_headers)
endif()

set(PKG_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

add_library(cbf_capi SHARED
    cbf_capi.cpp
    ${PKG_ROOT}/src/CbfSafetyFilter.cpp
)
target_include_directories(cbf_capi PRIVATE ${PKG_ROOT}/include)
target_link_libraries(cbf_capi PRIVATE ${EIGEN_TARGET})
target_compile_options(cbf_capi PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(cbf_capi PROPERTIES CXX_VISIBILITY_PRESET hidden)
