cmake_minimum_required(VERSION 4.4)
project(Michael LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ftxui CONFIG REQUIRED)
find_package(Threads REQUIRED)

add_executable(Michael main.cpp)

enable_testing()

add_executable(protocol_test tests/protocol_test.cpp src/protocol.cpp)
target_include_directories(protocol_test PRIVATE src/include)
add_test(NAME protocol COMMAND protocol_test)

add_executable(cli_test tests/cli_test.cpp src/cli.cpp)
target_include_directories(cli_test PRIVATE src/include)
add_test(NAME cli COMMAND cli_test)

add_executable(monitor_test tests/monitor_test.cpp src/monitor.cpp)
target_include_directories(monitor_test PRIVATE src/include)
add_test(NAME monitor COMMAND monitor_test)

add_executable(can_bus_test tests/can_bus_test.cpp src/can_bus.cpp)
target_include_directories(can_bus_test PRIVATE src/include)
add_test(NAME can_bus COMMAND can_bus_test)

add_executable(poller_test tests/poller_test.cpp src/poller.cpp src/monitor.cpp
               src/protocol.cpp src/can_bus.cpp)
target_include_directories(poller_test PRIVATE src/include)
target_link_libraries(poller_test PRIVATE Threads::Threads)
add_test(NAME poller COMMAND poller_test)

add_executable(format_test tests/format_test.cpp src/format.cpp)
target_include_directories(format_test PRIVATE src/include)
add_test(NAME format COMMAND format_test)

add_executable(homing_test tests/homing_test.cpp src/homing.cpp src/protocol.cpp)
target_include_directories(homing_test PRIVATE src/include)
add_test(NAME homing COMMAND homing_test)

add_executable(udp_servo_test tests/udp_servo_test.cpp src/udp_servo.cpp)
target_include_directories(udp_servo_test PRIVATE src/include)
target_link_libraries(udp_servo_test PRIVATE Threads::Threads)
add_test(NAME udp_servo COMMAND udp_servo_test)

add_executable(ui_test tests/ui_test.cpp src/ui.cpp src/format.cpp
               src/monitor.cpp src/cli.cpp)
target_include_directories(ui_test PRIVATE src/include)
target_link_libraries(ui_test PRIVATE ftxui::screen ftxui::dom
                      ftxui::component)
add_test(NAME ui COMMAND ui_test)

add_executable(motor_monitor
  src/main.cpp src/protocol.cpp src/cli.cpp src/can_bus.cpp
  src/monitor.cpp src/poller.cpp src/format.cpp src/ui.cpp src/self_test.cpp
  src/homing.cpp src/udp_servo.cpp)
target_include_directories(motor_monitor PRIVATE src/include)
target_link_libraries(motor_monitor PRIVATE
  ftxui::screen ftxui::dom ftxui::component Threads::Threads)
