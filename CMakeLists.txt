cmake_minimum_required(VERSION 3.28)
project(Soenen_Hole_Punching_Problem)

set(CMAKE_CXX_STANDARD 14)

include_directories(.)
include_directories(code)
include_directories(code/src)

add_executable(Soenen_Hole_Punching_Problem
        code/CMakeLists.txt)
