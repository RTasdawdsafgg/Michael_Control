# 独立构建 UDP 发送模块与验证工具。
# 不修改根 CMakeLists.txt，避免与正在修改主程序的同事冲突。
#
#   cmake -S tools -B build-udp
#   cmake --build build-udp
#   ctest --test-dir build-udp --output-on-failure

cmake_minimum_required(VERSION 4.4)
project(michael_udp_servo_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_library(udp_servo STATIC ${CMAKE_CURRENT_SOURCE_DIR}/../src/udp_servo.cpp)
target_include_directories(udp_servo PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(udp_servo PUBLIC Threads::Threads)

add_executable(udp_servo_sender udp_servo_sender.cpp)
target_link_libraries(udp_servo_sender PRIVATE udp_servo)

enable_testing()

add_executable(udp_servo_test
  ${CMAKE_CURRENT_SOURCE_DIR}/../tests/udp_servo_test.cpp)
target_include_directories(udp_servo_test PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../src
  ${CMAKE_CURRENT_SOURCE_DIR}/../tests)
target_link_libraries(udp_servo_test PRIVATE udp_servo)
add_test(NAME udp_servo COMMAND udp_servo_test)
