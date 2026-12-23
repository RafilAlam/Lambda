add_executable(Demo demo.cpp)
target_include_directories(Demo PRIVATE .)
target_link_options(Demo PRIVATE
    -static
    -static-libgcc
    -static-libstdc++
)
target_link_libraries(Demo PRIVATE Renderer)