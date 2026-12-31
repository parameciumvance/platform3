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

option(TARGET_DE10 "只編 DE10-Nano 上的執行檔" OFF)
if(TARGET_DE10)
  add_executable(platform3_arm target_de10/main.cpp)
  target_link_libraries(platform3_arm control pthread)
  return()
endif()

add_library(sim STATIC
  sim/signals.cpp sim/fpga_model.cpp sim/servo_drive.cpp sim/plant.cpp
  sim/world.cpp sim/session.cpp sim/scenario.cpp sim/web_ui.cpp)
target_link_libraries(sim PUBLIC control)
find_package(Threads REQUIRED)
target_link_libraries(sim PUBLIC Threads::Threads)
if(WIN32)
  target_link_libraries(sim PUBLIC ws2_32)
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
