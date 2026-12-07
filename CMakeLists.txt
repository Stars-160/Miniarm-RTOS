
cmake_minimum_required(VERSION 3.16)

project(MiniarmRTOS VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

# Select serial communication implementation by platform
if(WIN32)
    set(SERIAL_SOURCE host/robot_comm.cpp)
else()
    set(SERIAL_SOURCE host/robot_comm_stub.cpp)
endif()

add_executable(miniarm_host
    host/main.cpp
    host/scheduler.cpp
    host/kinematics.cpp
    host/calibration.cpp
    host/serial_worker.cpp
    ${SERIAL_SOURCE}
)

target_include_directories(miniarm_host PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host
)

find_path(NLOHMANN_JSON_INCLUDE_DIR
    nlohmann/json.hpp
    PATHS
        ${CMAKE_CURRENT_SOURCE_DIR}/host/third_party
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)

if(NOT NLOHMANN_JSON_INCLUDE_DIR)
    message(FATAL_ERROR "Could not find nlohmann/json.hpp")
endif()

target_include_directories(miniarm_host PRIVATE
    ${NLOHMANN_JSON_INCLUDE_DIR}
)

target_link_libraries(miniarm_host PRIVATE Threads::Threads)

if(MSVC)
    target_compile_options(miniarm_host PRIVATE /W4)
else()
    target_compile_options(miniarm_host PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(miniarm_tests
    host/tests.cpp
    host/scheduler.cpp
    host/kinematics.cpp
    host/calibration.cpp
)

target_include_directories(miniarm_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/host
    ${NLOHMANN_JSON_INCLUDE_DIR}
)

target_link_libraries(miniarm_tests PRIVATE Threads::Threads)

enable_testing()
add_test(NAME miniarm_tests COMMAND miniarm_tests)