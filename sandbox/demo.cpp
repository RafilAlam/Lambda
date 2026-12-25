#include <renderer.hpp>
#include <simulation.hpp>
#include "objects.hpp"

GLFWwindow* window = create_window(800, 800, "Demo");
ShaderProgram shaderprogram(ASSET_DIR "shaders/base.vertex", ASSET_DIR "shaders/base.fragment");
Renderer renderer(shaderprogram);
Scene scene;

PhysicsSimulation physics;

// TODO: staticbox rigidbody does not update, reformat physics engine, make a tower toppling game
int main() {
    scene.add_camera({});
    Box box(scene, physics.world);

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    while (!glfwWindowShouldClose(window)) {
        physics.simulate(1.0f/60.0f);
        box.UpdateTransform();
        renderer.render(window, scene);
    }
}