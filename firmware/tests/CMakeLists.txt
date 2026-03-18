cmake_minimum_required(VERSION 3.16)
project(firmware_unit_tests LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

string(APPEND CMAKE_C_FLAGS_RELWITHDEBINFO " -O3")
string(APPEND CMAKE_CXX_FLAGS_RELWITHDEBINFO " -O3")

enable_testing()

find_package(GTest REQUIRED)

add_executable(unit_tests
    unit/core_tests.cpp
    ../src/gpio.cpp
    ../src/pwm_time.cpp
    ../src/pwm_gpio.cpp
    ../src/motor_pwm.cpp
    ../src/controller_programming.cpp
    ../src/nvm_persistence.cpp
    ../src/carrera_protocol.cpp
)

target_include_directories(unit_tests PRIVATE
    ../include
)

target_link_libraries(unit_tests PRIVATE
    GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(unit_tests)
