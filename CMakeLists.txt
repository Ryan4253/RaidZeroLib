# Host build: platform-independent library code (api + impl/Simulation) + unit tests.
# The V5 build uses the PROS Makefile instead.
cmake_minimum_required(VERSION 3.22)
project(RaidZeroLib CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RZ_COVERAGE "Build with coverage instrumentation" ON)

include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.15.2
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

file(GLOB_RECURSE RZ_API_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/src/RaidZeroLib/api/*.cpp
    ${CMAKE_SOURCE_DIR}/src/RaidZeroLib/impl/Simulation/*.cpp)
add_library(rz_api STATIC ${RZ_API_SOURCES})
target_include_directories(rz_api PUBLIC ${CMAKE_SOURCE_DIR}/include)
target_compile_options(rz_api PUBLIC
    -Wall -Wextra -Werror -Wshadow=local -Wnull-dereference -Wno-psabi -g -O0)
# Every test run checks memory errors, leaks and undefined behaviour, and stops at the first one.
set(RZ_SANITIZERS -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
target_compile_options(rz_api PUBLIC ${RZ_SANITIZERS})
target_link_options(rz_api PUBLIC ${RZ_SANITIZERS})
if(RZ_COVERAGE)
    target_compile_options(rz_api PUBLIC -fprofile-arcs -ftest-coverage)
    target_link_options(rz_api PUBLIC -fprofile-arcs -ftest-coverage)
endif()

file(GLOB_RECURSE RZ_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/test/*.cpp)
add_executable(rz_tests ${RZ_TEST_SOURCES})
target_link_libraries(rz_tests PRIVATE rz_api GTest::gtest_main)
