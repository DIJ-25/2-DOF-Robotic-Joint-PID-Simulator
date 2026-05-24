cmake_minimum_required(VERSION 3.14)
project(RobotPIDSimulator VERSION 1.0.0 LANGUAGES CXX)

# ============================================================
# Compiler & Standard Configuration
# ============================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Enable strict warnings for professional-grade code quality
add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wconversion
    -O2
)

# ============================================================
# Include Directories
# ============================================================
include_directories(${PROJECT_SOURCE_DIR}/include)

# ============================================================
# Source Files
# ============================================================
set(SOURCES
    src/PIDController.cpp
    src/RobotArm2DOF.cpp
    src/CSVLogger.cpp
    src/main.cpp
)

# ============================================================
# Executable Target
# ============================================================
add_executable(robot_pid_sim ${SOURCES})

# Link pthread for std::chrono high-resolution clock on Linux
find_package(Threads REQUIRED)
target_link_libraries(robot_pid_sim PRIVATE Threads::Threads)

# ============================================================
# Install Rules (optional, for packaging)
# ============================================================
install(TARGETS robot_pid_sim DESTINATION bin)

message(STATUS "----------------------------------------------")
message(STATUS "  2-DOF Robotic Joint PID Simulator")
message(STATUS "  Build Type : ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "----------------------------------------------")
