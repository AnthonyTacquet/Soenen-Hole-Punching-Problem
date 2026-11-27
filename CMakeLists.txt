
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
        code/src/classes/punch.cpp
        code/src/classes/punch.h
        code/src/classes/hole.cpp
        code/src/classes/hole.h
        code/src/local_search.cpp
        code/src/local_search.h
        code/src/utils/JsonParser.cpp
        code/src/utils/JsonParser.h
        code/src/classes/press.h
        code/src/classes/beam.h
        code/src/classes/instance.h
)

# Link dependencies
target_link_libraries(Soenen_Hole_Punching_Problem PRIVATE
        nlohmann_json::nlohmann_json
        ${GUROBI_CXX_LIBRARY}
        ${GUROBI_LIBRARY}
)

target_include_directories(Soenen_Hole_Punching_Problem PRIVATE
        ${GUROBI_INCLUDE_DIRS}
)
