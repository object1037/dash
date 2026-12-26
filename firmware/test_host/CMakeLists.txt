# Host tests for the hardware independent code. No ESP-IDF needed:
#   cmake -S firmware/test_host -B firmware/test_host/build
#   cmake --build firmware/test_host/build
#   ctest --test-dir firmware/test_host/build --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(dash_host_tests C)

set(CMAKE_C_STANDARD 11)
add_compile_options(-Wall -Wextra -Werror)
enable_testing()

add_executable(test_air_quality test_air_quality.c ../main/air_quality.c)
target_include_directories(test_air_quality PRIVATE ../main)
add_test(NAME air_quality COMMAND test_air_quality)

add_executable(test_button test_button.c ../main/button.c)
target_include_directories(test_button PRIVATE ../main)
add_test(NAME button COMMAND test_button)

add_executable(test_orientation test_orientation.c ../main/orientation.c)
target_include_directories(test_orientation PRIVATE ../main)
add_test(NAME orientation COMMAND test_orientation)
