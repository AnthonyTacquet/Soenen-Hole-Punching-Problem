
cmake_minimum_required(VERSION 3.28)

project(Soenen_Hole_Punching_Problem LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The solver spends its life in tight loops: even "Debug" builds should be optimised,
# otherwise the same code runs ~10x slower. -march=native is safe here (binaries are
# built and run on the same machine).
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(CMAKE_CXX_FLAGS_DEBUG "-g -O2 -march=native")
    set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG -march=native")
endif()

# Include directories
include_directories(
        .
        code
        code/src
)

# The Gurobi MILP phase is optional: with it disabled the solver spends its
# whole budget on the heuristic layout search (used for ablation experiments).
option(HPP_USE_GUROBI "Build the Gurobi MILP scheduling phase" ON)

if(HPP_USE_GUROBI)
    # Find custom Gurobi module
    list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}")
    find_package(GUROBI REQUIRED)
endif()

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
        code/src/model/instance.cpp
        code/src/model/instance.h
        code/src/model/layout.cpp
        code/src/model/layout.h
        code/src/pattern/pattern.cpp
        code/src/pattern/pattern.h
        code/src/placement/placement.cpp
        code/src/placement/placement.h
        code/src/schedule/schedule.cpp
        code/src/schedule/schedule.h
        code/src/schedule/ip_schedule.cpp
)

if(HPP_USE_GUROBI)
    target_compile_definitions(Soenen_Hole_Punching_Problem PRIVATE USE_GUROBI)

    # Link dependencies
    target_link_libraries(Soenen_Hole_Punching_Problem PRIVATE
            ${GUROBI_CXX_LIBRARY}
            ${GUROBI_LIBRARY}
    )

    target_include_directories(Soenen_Hole_Punching_Problem PRIVATE
            ${GUROBI_INCLUDE_DIRS}
    )
endif()

target_link_libraries(Soenen_Hole_Punching_Problem PRIVATE
        nlohmann_json::nlohmann_json
)
