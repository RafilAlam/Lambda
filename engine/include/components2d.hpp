#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
// Defines components that make up an entity

class World;

struct PhysicsHandle {
    size_t id;
};

struct PhysicalProperties {
    PhysicalProperties(float mass, glm::vec2 half_extents, float friction, float restitution);
    PhysicalProperties(float mass, glm::vec3 half_extents, float friction, float restitution);
    float mass{1.0f};
    float inversemass{1.0f};
    float inertia{1.0f};
    float inverseinertia{1.0f};
    float friction{1.0f};
    float restitution{1.0f};
};

struct RigidBody2D {
    friend class World;

    RigidBody2D(glm::vec2 position, PhysicalProperties properties);
    RigidBody2D(glm::vec3 position, PhysicalProperties properties);
    PhysicalProperties properties;

    glm::vec2 position{0.0f};
    float rotation{0.0f};
    glm::vec2 linearvelocity{0.0f};
    float angularvelocity{0.0f};

    void ApplyForce(const glm::vec2& force);
    void ApplyImpulse(const glm::vec2& impulse);
    void ApplyImpulseAtPosition(const glm::vec2& impulseposition, const glm::vec2& impulse);
private:
    glm::vec2 m_forceaccumulator{0.0f};
};

struct Collider2D {
    Collider2D(PhysicsHandle id, std::vector<glm::vec3>& vertices, glm::vec2 half_extents);
    Collider2D(PhysicsHandle id, std::vector<glm::vec3>& vertices, glm::vec3 half_extents);
    void UpdateTransform(glm::vec2 position, float rotation);
    PhysicsHandle handle;
    glm::vec2 half_extents{1.0f};
    glm::vec2 transformpoint(glm::vec2 point, glm::vec2 position, float rotation) const;
    std::vector<glm::vec2> localpoints;
    std::vector<glm::vec2> points;
};