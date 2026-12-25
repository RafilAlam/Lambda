#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
// Defines components that make up an entity

class World;

using PhysicsID = unsigned int;

struct PhysicalProperties {
    PhysicalProperties(PhysicsID id, glm::vec2 half_extents, float mass, float friction, float restitution);
    PhysicalProperties(PhysicsID id, glm::vec3 half_extents, float mass, float friction, float restitution);
    PhysicsID id;
    float mass{1.0f};
    float inversemass{1.0f};
    float inertia{1.0f};
    float inverseinertia{1.0f};
    float friction{1.0f};
    float restitution{1.0f};

};

struct Transform2D {
    PhysicsID id;
    glm::vec2 position{0};
    float rotation{0};
};

struct Velocity2D {
    PhysicsID id;
    glm::vec2 linear{0};
    float angular{0};
};

struct Collider2D {
    Collider2D(PhysicsID id, std::vector<glm::vec3>& vertices, glm::vec2 half_extents);
    Collider2D(PhysicsID id, std::vector<glm::vec3>& vertices, glm::vec3 half_extents);
    void update_transform(Transform2D& transform);
    PhysicsID id;
    glm::vec2 half_extents{1.0f};
    glm::vec2 transform_point(glm::vec2 point, glm::vec2 position, float rotation) const;
    std::vector<glm::vec2> localpoints;
    std::vector<glm::vec2> points;
};

struct RigidBody2D {
    PhysicalProperties* properties;
    Transform2D* transform;
    Velocity2D* velocity;
private:
    glm::vec2 force_accumulator{0.0f};
};

struct StaticBody2D {
    PhysicalProperties* properties;
    Transform2D* transform;
};