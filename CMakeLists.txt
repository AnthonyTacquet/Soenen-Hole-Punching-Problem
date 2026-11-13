cmake_minimum_required(VERSION 3.28)
project(Soenen_Hole_Punching_Problem)

set(CMAKE_CXX_STANDARD 14)

include_directories(.)
include_directories(code)
include_directories(code/src)

include(FetchContent)
FetchContent_Declare(
        json
        URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
)
FetchContent_MakeAvailable(json)

# 1. Maak eerst de executable aan zodat CMake het target kent
add_executable(Soenen_Hole_Punching_Problem code/src/main.cpp)

# 2. Koppel de json-library daarna pas aan je executable
target_link_libraries(Soenen_Hole_Punching_Problem PRIVATE nlohmann_json::nlohmann_json)