# SPDX-FileCopyrightText: 2026 Ishaan Sharma
#
# SPDX-License-Identifier: MIT

include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
  URL_HASH SHA256=1f357c27ca988c3f7c6b4bf68a9395005ac6761f034046e9dde0896e3aba00e4
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
include(GoogleTest)

add_library(fdyn_test_utils INTERFACE)
target_include_directories(fdyn_test_utils INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/common)
target_link_libraries(fdyn_test_utils INTERFACE fdyn::fdyn)

# Unit tests
add_executable(fdyn_unit_tests
  unit/core/quaternion_test.cpp
  unit/core/state_test.cpp
  unit/core/mass_properties_test.cpp
  unit/core/rigid_body_test.cpp
  unit/core/integrator_test.cpp
  unit/core/propagator_test.cpp
  unit/vehicle/aircraft_test.cpp
)
target_link_libraries(fdyn_unit_tests PRIVATE fdyn_test_utils GTest::gtest_main)
fdyn_configure_target(fdyn_unit_tests)
gtest_discover_tests(fdyn_unit_tests PROPERTIES LABELS unit)

# Integration tests
add_executable(fdyn_integration_tests
  integration/core/rigid_body_rk4_test.cpp
  integration/vehicle/aircraft_free_fall_test.cpp
)
target_link_libraries(fdyn_integration_tests PRIVATE fdyn_test_utils fdyn::fdyn GTest::gtest_main)
fdyn_configure_target(fdyn_integration_tests)
gtest_discover_tests(fdyn_integration_tests PROPERTIES LABELS integration)
