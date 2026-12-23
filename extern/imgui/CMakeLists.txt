cmake_minimum_required(VERSION 3.25)
project(glad_wrapper LANGUAGES C CXX)

add_library(imgui STATIC imgui.cpp imgui_impl_glfw.cpp)
target_link_libraries(imgui PRIVATE glfw)
target_include_directories(imgui PUBLIC .)
add_library(imgui::imgui ALIAS imgui)