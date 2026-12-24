FetchContent_Declare(
    Iris
    GIT_REPOSITORY https://github.com/RafilAlam/Iris.git
    GIT_TAG        main
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(Iris)

add_executable(PhysicsDemo demo.cpp)
target_include_directories(PhysicsDemo PRIVATE .)
target_link_options(PhysicsDemo PRIVATE
    -static
    -static-libgcc
    -static-libstdc++
)
target_link_libraries(PhysicsDemo PRIVATE Iris Lambda)