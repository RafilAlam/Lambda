cmake_minimum_required(VERSION 4.1.0)
project(Lambda LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

find_package(OpenGL REQUIRED)

add_subdirectory(engine)
add_subdirectory(sandbox)