cmake_minimum_required(VERSION 3.28)

project(Soenen_Hole_Punching_Problem LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Custom Gurobi module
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
        code/src/instance.cpp
        code/src/layout.cpp
        code/src/pattern.cpp
        code/src/placement.cpp
        code/src/schedule.cpp
        code/src/ip_solver.cpp
        code/src/column_generation.cpp
)

target_compile_definitions(Soenen_Hole_Punching_Problem PRIVATE USE_GUROBI)

target_include_directories(Soenen_Hole_Punching_Problem PRIVATE
        code/src
        ${GUROBI_INCLUDE_DIRS}
)

# Link dependencies
target_link_libraries(Soenen_Hole_Punching_Problem PRIVATE
        nlohmann_json::nlohmann_json
        ${GUROBI_CXX_LIBRARY}
        ${GUROBI_LIBRARY}
)
