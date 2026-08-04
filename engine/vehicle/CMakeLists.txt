cmake_minimum_required(VERSION 3.16)
project(kv_vehicle LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(KV_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)

# The core: pure C++17 with no dependency on any host engine. This is the library
# that gets compiled into the forked engine as a module; nothing in it knows what
# a scene tree is.
add_library(kv_vehicle STATIC
  src/tire.cpp
  src/aero.cpp
  src/ground.cpp
  src/powertrain.cpp
  src/vehicle.cpp
  src/config.cpp
)
target_include_directories(kv_vehicle PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(MSVC)
  target_compile_options(kv_vehicle PRIVATE /W4)
  if(KV_WARNINGS_AS_ERRORS)
    target_compile_options(kv_vehicle PRIVATE /WX)
  endif()
else()
  target_compile_options(kv_vehicle PRIVATE -Wall -Wextra -Wpedantic)
  if(KV_WARNINGS_AS_ERRORS)
    target_compile_options(kv_vehicle PRIVATE -Werror)
  endif()
endif()

# Headless tuning bench.
add_executable(kv-harness
  harness/main.cpp
  harness/scenarios.cpp
)
target_link_libraries(kv-harness PRIVATE kv_vehicle)
target_include_directories(kv-harness PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/harness)

# Assertion suite.
enable_testing()
add_executable(kv-tests
  tests/test_main.cpp
)
target_link_libraries(kv-tests PRIVATE kv_vehicle)
add_test(NAME kv-tests COMMAND kv-tests)

# The harness scenarios double as integration tests: each one asserts something
# about the car, so a bad change fails the build rather than the lap time.
foreach(scenario setup tirecurve accel braking skidpad stepsteer hillhold soak determinism)
  add_test(NAME scenario-${scenario} COMMAND kv-harness ${scenario} --quiet)
endforeach()
