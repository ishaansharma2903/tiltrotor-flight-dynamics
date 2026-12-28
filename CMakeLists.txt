# SPDX-FileCopyrightText: 2026 Ishaan Sharma
#
# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.21)
project(fdyn VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FDYN_BUILD_TESTS "Build unit tests" ON)
option(FDYN_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(FDYN_SANITIZE "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

# One place that applies the project's compiler settings to a target.
function(fdyn_configure_target target)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
        if(FDYN_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
        if(FDYN_SANITIZE)
            target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target} PRIVATE -fsanitize=address,undefined)
        endif()
    elseif(MSVC)
        target_compile_options(${target} PRIVATE /W4)
        if(FDYN_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE /WX)
        endif()
        if(FDYN_SANITIZE)
            target_compile_options(${target} PRIVATE /fsanitize=address)
        endif()
    endif()
endfunction()

include(FetchContent)

# Disable Eigen's extra build targets before populating
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    Eigen3
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG        3.4.0 # Or 5.0.1 for newer releases
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(Eigen3)

# Treat Eigen's headers as system headers so its own warnings don't hit -Werror.
get_target_property(_eigen_inc eigen INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(eigen PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_eigen_inc}")

# The library: everything reusable lives here.
add_library(fdyn
  src/core/quaternion.cpp
  src/core/state.cpp
  src/core/mass_properties.cpp
  src/core/rigid_body.cpp
  src/core/propagator.cpp
  src/vehicle/aircraft.cpp
)

add_library(fdyn::fdyn ALIAS fdyn)
target_include_directories(fdyn PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
fdyn_configure_target(fdyn)
target_link_libraries(fdyn PUBLIC Eigen3::Eigen)

# Executables are thin; they only call the library.
# add_subdirectory(apps/demo)

if(FDYN_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
