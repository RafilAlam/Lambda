add_library(Lambda STATIC
 src/world.cpp src/components2D.cpp
)
target_include_directories(Lambda PUBLIC include)
target_link_libraries(Lambda PUBLIC OpenGL::GL stb_image glfw glad glm::glm assimp imgui)