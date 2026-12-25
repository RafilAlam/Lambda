#pragma once

#include <components2d.hpp>
#include <sparseset.hpp>
#include <iostream>
#include <vector>

// Defines a world/scene where components are processed

struct Contact {
    glm::vec2 position;
    float penetrationdepth;
    float accumulatednormalImpulse;
    float accumulatedtangentImpulse;
    float velocityBias;
};

struct CollisionManifold {
    CollisionManifold();
    glm::vec2 normal;
    bool colliding{false};
    std::vector<Contact> contacts;
    PhysicsID reference;
    PhysicsID incident;
};

struct WorldSettings {
    float gravity{9.81f};
};

struct World {
    World();
    WorldSettings settings;
    sparseset<PhysicalProperties> properties;
    sparseset<Transform2D> transforms;
    sparseset<Velocity2D> velocities;
    sparseset<Collider2D> colliders;
    
    RigidBody2D create_rigidbody(std::vector<glm::vec3> mesh, glm::vec2 half_extents, float mass, float friction, float restitution);
    StaticBody2D create_staticbody(std::vector<glm::vec3> mesh, glm::vec2 half_extents, float friction, float restitution);

    void ApplyImpulse(PhysicsID id, const glm::vec2& impulse);
    void ApplyImpulseAtPosition(PhysicsID id, const glm::vec2& impulseposition, const glm::vec2& impulse);
};

class PhysicsSimulation {
    std::vector<CollisionManifold> manifolds;
    void integrate_transform(Transform2D& transform, Velocity2D& velocity, float dt);
    bool test_aabb(const Collider2D& cA, const Collider2D& cB) const;
    CollisionManifold test_sat(const Transform2D& tA, const Collider2D& cA, const Transform2D& tB, const Collider2D& cB) const;
    float combine_friction(float a, float b);
    float combine_restitution(float a, float b);
    void solve_collision(CollisionManifold& manifold);
public:
    World world;

    void find_collisions();
    void solve_collisions();
    void simulate(float dt);
};