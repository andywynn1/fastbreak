cmake_minimum_required(VERSION 3.20)
project(fastbreak_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio dnn)

add_executable(fastbreak src/main.cpp)
target_link_libraries(fastbreak PRIVATE ${OpenCV_LIBS})
target_compile_options(fastbreak PRIVATE -Wall -Wextra)
