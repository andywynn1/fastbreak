cmake_minimum_required(VERSION 3.20)
project(fastbreak_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio dnn video features geometry)
find_package(Threads REQUIRED)

set(SHARED_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../shared)

# Everything except main(), so tests can link it later.
add_library(fastbreak_core STATIC
  src/core/clock.cpp
  src/settings.cpp
  src/capture/capture.cpp
  src/detect/detector.cpp
  src/detect/dnn_detector.cpp
  src/detect/reid.cpp
  src/filter/filters.cpp
  src/track/box_kalman.cpp
  src/track/camera_motion.cpp
  src/track/tracker.cpp
  src/track/roster.cpp
  src/aim/aim.cpp
  src/link/serial_port.cpp
  src/link/pose_history.cpp
  src/link/link_thread.cpp
  src/debug/view.cpp
  src/ui/controls.cpp
)
target_include_directories(fastbreak_core PUBLIC src ${SHARED_DIR})
target_link_libraries(fastbreak_core PUBLIC ${OpenCV_LIBS} Threads::Threads)
target_compile_options(fastbreak_core PRIVATE -Wall -Wextra)

# ONNX Runtime + CoreML backend, only if installed (brew install onnxruntime).
find_package(onnxruntime CONFIG QUIET)
if(onnxruntime_FOUND)
  target_sources(fastbreak_core PRIVATE src/detect/ort_detector.cpp)
  target_compile_definitions(fastbreak_core PUBLIC FASTBREAK_HAVE_ORT)
  target_link_libraries(fastbreak_core PUBLIC onnxruntime::onnxruntime)
endif()

add_executable(fastbreak src/main.cpp)
target_link_libraries(fastbreak PRIVATE fastbreak_core)
target_compile_options(fastbreak PRIVATE -Wall -Wextra)

# Hand test for the Pico link. Needs no OpenCV.
add_executable(serial_cli tools/serial_cli.cpp src/link/serial_port.cpp)
target_include_directories(serial_cli PRIVATE src ${SHARED_DIR})
target_compile_options(serial_cli PRIVATE -Wall -Wextra)

# Scores the tracker's IDs against hand labels. See tools/id_score.cpp.
add_executable(id_score tools/id_score.cpp)
target_link_libraries(id_score PRIVATE fastbreak_core)
target_compile_options(id_score PRIVATE -Wall -Wextra)

# Scores who the aim follows: refs and background people out, players in.
add_executable(filter_score tools/filter_score.cpp)
target_link_libraries(filter_score PRIVATE fastbreak_core)
target_compile_options(filter_score PRIVATE -Wall -Wextra)

enable_testing()
add_executable(test_protocol tests/test_protocol.cpp)
target_include_directories(test_protocol PRIVATE ${SHARED_DIR})
add_test(NAME protocol COMMAND test_protocol)

# Firmware state machine, built for the laptop. It uses no Pico SDK headers.
set(FIRMWARE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../firmware/src)
add_executable(test_state_machine
  tests/test_state_machine.cpp
  ${FIRMWARE_SRC}/app/state_machine.cpp
  ${FIRMWARE_SRC}/ctrl/motion_profile.cpp
)
target_include_directories(test_state_machine PRIVATE ${FIRMWARE_SRC} ${SHARED_DIR})
target_compile_options(test_state_machine PRIVATE -Wall -Wextra)
add_test(NAME state_machine COMMAND test_state_machine)

# Firmware yaw Kalman filter against a simulated servo and gyro.
add_executable(test_yaw_kalman
  tests/test_yaw_kalman.cpp
  ${FIRMWARE_SRC}/est/yaw_kalman.cpp
)
target_include_directories(test_yaw_kalman PRIVATE ${FIRMWARE_SRC})
target_compile_options(test_yaw_kalman PRIVATE -Wall -Wextra)
add_test(NAME yaw_kalman COMMAND test_yaw_kalman)

# Firmware motion profile and gyro damping against a simulated servo.
add_executable(test_motion_profile
  tests/test_motion_profile.cpp
  ${FIRMWARE_SRC}/ctrl/motion_profile.cpp
)
target_include_directories(test_motion_profile PRIVATE ${FIRMWARE_SRC})
target_compile_options(test_motion_profile PRIVATE -Wall -Wextra)
add_test(NAME motion_profile COMMAND test_motion_profile)

# Box filters and the saved floor line.
add_executable(test_filters tests/test_filters.cpp)
target_link_libraries(test_filters PRIVATE fastbreak_core)
target_compile_options(test_filters PRIVATE -Wall -Wextra)
add_test(NAME filters COMMAND test_filters)

# Tracker and camera motion on made-up boxes and images.
add_executable(test_tracker tests/test_tracker.cpp)
target_link_libraries(test_tracker PRIVATE fastbreak_core)
target_compile_options(test_tracker PRIVATE -Wall -Wextra)
add_test(NAME tracker COMMAND test_tracker)

# Aim point on made-up tracks.
add_executable(test_aim tests/test_aim.cpp)
target_link_libraries(test_aim PRIVATE fastbreak_core)
target_compile_options(test_aim PRIVATE -Wall -Wextra)
add_test(NAME aim COMMAND test_aim)

# Serial thread against a pretend Pico, and the newest-value mailbox.
add_executable(test_threads tests/test_threads.cpp)
target_link_libraries(test_threads PRIVATE fastbreak_core)
target_compile_options(test_threads PRIVATE -Wall -Wextra)
add_test(NAME threads COMMAND test_threads)

# A pretend Pico: the firmware's state machine behind a pretend serial port.
add_library(sim_pico_core STATIC
  tools/sim_pico.cpp
  ${FIRMWARE_SRC}/app/state_machine.cpp
  ${FIRMWARE_SRC}/ctrl/motion_profile.cpp
)
target_include_directories(sim_pico_core PRIVATE ${SHARED_DIR} ${FIRMWARE_SRC})
target_include_directories(sim_pico_core INTERFACE tools)
target_compile_options(sim_pico_core PRIVATE -Wall -Wextra)

# Runs next to the app in place of the real one. See README.md.
add_executable(sim_pico tools/sim_pico_main.cpp)
target_link_libraries(sim_pico PRIVATE sim_pico_core)
target_compile_options(sim_pico PRIVATE -Wall -Wextra)

# The start and stop bar against the pretend Pico.
add_executable(test_controls tests/test_controls.cpp)
target_link_libraries(test_controls PRIVATE fastbreak_core sim_pico_core)
target_compile_options(test_controls PRIVATE -Wall -Wextra)
add_test(NAME controls COMMAND test_controls)
