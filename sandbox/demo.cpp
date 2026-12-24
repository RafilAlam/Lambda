#include <renderer.hpp>
#include <world.hpp>
#include <objects.hpp>

GLFWwindow* window = create_window(800, 800, "Demo");
ShaderProgram shaderprogram(ASSET_DIR "shaders/base.vertex", ASSET_DIR "shaders/base.fragment");
Renderer renderer(shaderprogram);
Scene scene;

World world;

struct Box {
    Box(Scene& scene) {
        std::vector<RenderableObject*> box = scene.load_obj(ASSET_DIR "meshes/rectangle.obj");
        box[0]->texture = scene.assetmanager.load_texture(ASSET_DIR "textures/container.jpg");
        transform = &box[0]->transform;
        rigidbody = &world.rigidbodies.emplace_back(box[0]->transform.position, PhysicalProperties(1.0f, box[0]->transform.scale, 0.6,  0.75));
        collider = &world.colliders.emplace_back(PhysicsHandle{0}, box[0]->meshes[0].vertexpositions, box[0]->transform.scale);
    }
    Transform* transform;
    RigidBody2D* rigidbody;
    Collider2D* collider;
};

int main() {
    scene.add_camera({});
    Box box(scene);

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    while (!glfwWindowShouldClose(window)) {
        world.simulate(1.0f/60.0f);
        box.transform->position = glm::vec3(box.rigidbody->position, 1.0f);
        box.transform->rotation = glm::angleAxis(box.rigidbody->rotation, glm::vec3(0, 0, 1));
        renderer.render(window, scene);
    }
}