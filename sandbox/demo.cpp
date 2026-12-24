#include <renderer.hpp>
#include <world.hpp>

#define SHADER_DIR "C:/dev/Lambda/shaders/"
#define TEXTURE_DIR "C:/dev/Lambda/textures/"
#define MESH_DIR "C:/dev/Lambda/meshes/"

GLFWwindow* window = create_window(800, 800, "Demo");
Scene scene;

lambda::World world;

struct Box {
    Box() {
        scene.load_model(MESH_DIR "rectangle.obj");
        scene.load_texture(TEXTURE_DIR "container.jpg");
        scene.load_program(SHADER_DIR "vertex.shader", SHADER_DIR "fragment.shader");
    }
    Transform& transform{scene.load_transform(transform)};
    lambda::RigidBody2D& rigidbody{world.rigidbodies.emplace_back(glm::vec2{transform.position.x, transform.position.y}, lambda::PhysicalProperties(1.0f, {transform.scale.x, transform.scale.y}, 0.6, 0.75))};
    lambda::Collider2D& collider{world.colliders.emplace_back(lambda::PhysicsHandle{0}, scene.meshes[0].vertexpositions, glm::vec2{transform.scale.x, transform.scale.y})};
};

int main() {
    scene.load_camera({});
    Box box;

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    while (!glfwWindowShouldClose(window)) {
        world.simulate(1.0f/60.0f);
        box.transform.position = glm::vec3(box.rigidbody.position, 1.0f);
        box.transform.rotation = glm::angleAxis(box.rigidbody.rotation, glm::vec3(0, 0, 1));
        render(window, scene);
    }
}