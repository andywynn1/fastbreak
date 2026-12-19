cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2 CACHE STRING "Board type")
include(pico_sdk_import.cmake)

project(fastbreak_fw C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

add_executable(fastbreak_fw
  src/main.cpp
  src/imu/imu.cpp
  src/est/yaw_kalman.cpp
  src/servo/servo.cpp
  src/ctrl/motion_profile.cpp
  src/app/state_machine.cpp
  src/link/usb_link.cpp
)
target_include_directories(fastbreak_fw PRIVATE src ${CMAKE_CURRENT_SOURCE_DIR}/../shared)
target_compile_options(fastbreak_fw PRIVATE -Wall -Wextra)

target_link_libraries(fastbreak_fw
  pico_stdlib
  pico_multicore
  pico_util
  hardware_i2c
  hardware_pwm
)

# USB serial on, UART serial off.
pico_enable_stdio_usb(fastbreak_fw 1)
pico_enable_stdio_uart(fastbreak_fw 0)

pico_add_extra_outputs(fastbreak_fw)  # makes fastbreak_fw.uf2
