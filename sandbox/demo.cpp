#include <renderer.hpp>
#include <simulation.hpp>
#include "objects.hpp"

GLFWwindow* window = create_window(800, 800, "Demo");
ShaderProgram shaderprogram(ASSET_DIR "shaders/base.vertex", ASSET_DIR "shaders/base.fragment");
Renderer renderer(shaderprogram);
Scene scene;

PhysicsSimulation physics;
float updaterate = 1.0f/120.0f;

int main() {
    scene.add_camera({});
    Box box(scene, physics.world);
    Ground ground(scene, physics.world);
    ground.body.transform->position = {0, -4};

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    while (!glfwWindowShouldClose(window)) {
        physics.simulate(updaterate);
        box.UpdateTransform();
        ground.UpdateTransform();
        renderer.render(window, scene);
    }
}