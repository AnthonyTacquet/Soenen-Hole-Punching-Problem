
cmake_minimum_required(VERSION 3.28)

project(Soenen_Hole_Punching_Problem LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Include directories
include_directories(
        .
        code
        code/src
)

# Find custom Gurobi module
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}")

find_package(GUROBI REQUIRED)

# JSON dependency
include(FetchContent)

FetchContent_Declare(
        json
        URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
)

FetchContent_MakeAvailable(json)

# Executable
add_executable(Soenen_Hole_Punching_Problem
        code/src/main.cpp
        code/src/ip_solver.cpp
        code/src/ip_solver.h
        code/src/punch.cpp
        code/src/punch.h
        code/src/hole.cpp
        code/src/hole.h
        code/src/instance.cpp
        code/src/instance.h
        code/src/placement.cpp
        code/src/placement.h
        code/src/pattern.cpp
        code/src/pattern.h
        code/src/schedule.cpp
        code/src/schedule.h
        code/src/layout.cpp
        code/src/layout.h
)

target_compile_definitions(Soenen_Hole_Punching_Problem PRIVATE USE_GUROBI)

# Link dependencies
target_link_libraries(Soenen_Hole_Punching_Problem PRIVATE
        nlohmann_json::nlohmann_json
        ${GUROBI_CXX_LIBRARY}
        ${GUROBI_LIBRARY}
)

target_include_directories(Soenen_Hole_Punching_Problem PRIVATE
        ${GUROBI_INCLUDE_DIRS}
)

# Graph-colouring layout + network-flow scheduling solver (new approach).
add_executable(GraphColoringSolver
        code/src/gc_main.cpp
        code/src/gc_solver.cpp
        code/src/gc_solver.h
        code/src/instance.cpp
        code/src/instance.h
        code/src/layout.cpp
        code/src/layout.h
        code/src/schedule.cpp
        code/src/schedule.h
        code/src/ip_solver.cpp
        code/src/ip_solver.h
        code/src/placement.cpp
        code/src/placement.h
)

set_target_properties(GraphColoringSolver PROPERTIES CXX_STANDARD 17)

# The exact Gurobi MILP (scheduleIP) is reused to refine the flow/heuristic schedules.
target_compile_definitions(GraphColoringSolver PRIVATE USE_GUROBI)

target_link_libraries(GraphColoringSolver PRIVATE
        nlohmann_json::nlohmann_json
        ${GUROBI_CXX_LIBRARY}
        ${GUROBI_LIBRARY}
)

target_include_directories(GraphColoringSolver PRIVATE ${GUROBI_INCLUDE_DIRS})
