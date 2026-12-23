#include <renderer.hpp>

#define SHADER_DIR "C:/dev/Lambda/sandbox/shaders/"

int main() {
    GLFWwindow* window = create_window(800, 600, "Demo");

    Mesh triangle({
        glm::vec3(0.5f, 0.5f, 0.0f),
        glm::vec3(0.5f, -0.5f, 0.0f),
        glm::vec3(-0.5f, -0.5f, 0.0f),
        glm::vec3(-0.5f, 0.5f, 0.0f)
    },
    {
        0, 1, 3,
        1, 2, 3
    });
    
    ShaderProgram program(SHADER_DIR "vertex.shader", SHADER_DIR "fragment.shader");

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    while (!glfwWindowShouldClose(window)) {
        render(window, triangle, program);
    }
}