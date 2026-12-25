#pragma once

#include <scene.hpp>
#include <simulation.hpp>

#define ASSET_DIR "C:/dev/Iris/assets/"

struct Box {
    Box(Scene& scene, World& world) {
        std::vector<RenderableObject*> box = scene.load_obj(ASSET_DIR "meshes/rectangle.obj");
        box[0]->texture = scene.assetmanager.load_texture(ASSET_DIR "textures/container.jpg");
        transform = &box[0]->transform;
        rigidbody = world.create_rigidbody(box[0]->meshes[0].vertexpositions, box[0]->transform.scale, 1.0f, 0.6f, 0.75f);
    }
    Transform* transform;
    RigidBody2D rigidbody;
    void UpdateTransform() {
        transform->position = glm::vec3(rigidbody.transform->position, 1.0f);
        transform->rotation = glm::angleAxis(rigidbody.transform->rotation, glm::vec3(0, 0, 1));
    }
};

struct StaticBox {
    StaticBox(Scene& scene, World& world) {
        std::vector<RenderableObject*> box = scene.load_obj(ASSET_DIR "meshes/rectangle.obj");
        box[0]->texture = scene.assetmanager.load_texture(ASSET_DIR "textures/container.jpg");
        transform = &box[0]->transform;
        
    }
    Transform* transform;
    Collider2D* collider;
};