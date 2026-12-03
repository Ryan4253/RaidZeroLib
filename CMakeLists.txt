# Host build and tests. The V5 build uses the PROS Makefile.
cmake_minimum_required(VERSION 3.22)
project(RaidZeroLib CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(GTest REQUIRED)

set(WARNING_FLAGS -Wall -Wextra -Werror -Wshadow=local -Wnull-dereference)
set(SANITIZER_FLAGS -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
set(COVERAGE_FLAGS --coverage)

file(GLOB_RECURSE RZ_SOURCES CONFIGURE_DEPENDS src/RaidZeroLib/api/*.cpp src/RaidZeroLib/impl/Simulation/*.cpp)
add_library(rz_api STATIC ${RZ_SOURCES})
target_include_directories(rz_api PUBLIC include)
target_compile_options(rz_api PUBLIC ${WARNING_FLAGS} -g -O0 ${SANITIZER_FLAGS} ${COVERAGE_FLAGS})
target_link_options(rz_api PUBLIC ${SANITIZER_FLAGS} ${COVERAGE_FLAGS})

file(GLOB_RECURSE RZ_TEST_SOURCES CONFIGURE_DEPENDS test/*.cpp)
add_executable(rz_tests ${RZ_TEST_SOURCES})
target_link_libraries(rz_tests PRIVATE rz_api GTest::gtest_main)
