cmake_minimum_required(VERSION 3.23)
project(gorilla-physics LANGUAGES CXX)

include(FetchContent)
set(OVERRIDE_CXX_FLAGS OFF)
set(INTERPROCEDURAL_OPTIMIZATION OFF)
set(ENABLE_ALL_WARNINGS OFF)
set(ENABLE_INSTALL OFF)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF)
set(JPH_ENABLE_VULKAN OFF)
FetchContent_Declare(jolt
    URL https://codeload.github.com/jrouwe/JoltPhysics/tar.gz/0373ec0dd762e4bc2f6acdb08371ee84fa23c6db
    SOURCE_SUBDIR Build
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(jolt)

add_library(gorilla-physics src/physics_world.cpp)
target_compile_features(gorilla-physics PUBLIC cxx_std_20)
target_include_directories(gorilla-physics PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(gorilla-physics PRIVATE Jolt)

if(PROJECT_IS_TOP_LEVEL)
    enable_testing()
    set(TEST_TARGET unit-tests)
else()
    set(TEST_TARGET gorilla-physics-unit-tests)
endif()
add_executable(${TEST_TARGET} EXCLUDE_FROM_ALL tests/unit_tests.cpp)
target_link_libraries(${TEST_TARGET} PRIVATE gorilla-physics)
add_test(NAME physics.falling_body COMMAND ${TEST_TARGET} falling-body)
