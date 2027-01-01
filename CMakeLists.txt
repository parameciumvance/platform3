cmake_minimum_required(VERSION 3.16)
project(platform3 CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(MSVC)
  add_compile_options(/utf-8 /W4 /D_CRT_SECURE_NO_WARNINGS /DNOMINMAX)
else()
  add_compile_options(-Wall -Wextra -Wshadow)
endif()

# 控制程式：ARM 和 PC 編的是同一個目標
add_library(control STATIC
  control/controller.cpp control/kinematics.cpp control/params.cpp control/scurve.cpp)

find_package(Threads REQUIRED)

# 控制程式和模擬器分成兩個行程時的通道，只支援 Linux
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_library(simlink STATIC link/mailbox.cpp link/sim_link.cpp)
  target_link_libraries(simlink PUBLIC control)
  # 板子上的主程式。在 PC 上編出來的，用 --sim 連到模擬器
  add_executable(platform3_arm target_de10/main.cpp)
  target_link_libraries(platform3_arm simlink Threads::Threads)
endif()

option(TARGET_DE10 "只編 DE10-Nano 上的執行檔" OFF)
if(TARGET_DE10)
  return()
endif()

add_library(sim STATIC
  sim/signals.cpp sim/fpga_model.cpp sim/servo_drive.cpp sim/plant.cpp
  sim/world.cpp sim/session.cpp sim/split_control.cpp sim/scenario.cpp sim/web_ui.cpp)
target_link_libraries(sim PUBLIC control Threads::Threads)
if(WIN32)
  target_link_libraries(sim PUBLIC ws2_32)
endif()

if(TARGET simlink)
  target_link_libraries(sim PUBLIC simlink)
  add_executable(platform3_ctl target_pc/main.cpp)  # 鎖步模式的控制行程
  target_link_libraries(platform3_ctl simlink)
endif()

add_executable(platform3_sim sim/main.cpp)
target_link_libraries(platform3_sim sim)
target_compile_definitions(platform3_sim PRIVATE PROJECT_DIR="${CMAKE_SOURCE_DIR}")

enable_testing()
add_executable(unit_tests tests/unit_tests.cpp)
target_link_libraries(unit_tests sim)
target_compile_definitions(unit_tests PRIVATE PROJECT_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME unit COMMAND unit_tests)
add_test(NAME scenarios COMMAND platform3_sim test)
if(TARGET simlink)
  add_dependencies(unit_tests platform3_ctl)
  add_dependencies(platform3_sim platform3_ctl)
  add_test(NAME scenarios_split COMMAND platform3_sim test --split)
endif()
