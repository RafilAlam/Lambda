#include <components2d.hpp>

PhysicalProperties::PhysicalProperties(float mass, glm::vec2 half_extents, float friction, float restitution): mass(mass), inversemass(mass == 0.0f ? 0.0f : 1.0f/mass), inertia(1.0f/3.0f * mass * (std::pow(half_extents.x, 2) + std::pow(half_extents.y, 2))), inverseinertia(inertia == 0.0f ? 0.0f : 1.0f/inertia), friction(friction), restitution(restitution) {}
PhysicalProperties::PhysicalProperties(float mass, glm::vec3 half_extents, float friction, float restitution): PhysicalProperties(mass, glm::vec2(half_extents.x, half_extents.y), friction, restitution) {}

RigidBody2D::RigidBody2D(glm::vec2 position, PhysicalProperties properties): position(position), properties(properties) {}
RigidBody2D::RigidBody2D(glm::vec3 position, PhysicalProperties properties): RigidBody2D(glm::vec2(position.x, position.y), properties) {}

void RigidBody2D::ApplyForce(const glm::vec2& force) {
    if (properties.mass <= 0)
        return;

    m_forceaccumulator += force;
}

void RigidBody2D::ApplyImpulse(const glm::vec2& impulse) {
    if (properties.mass <= 0)
        return;

    linearvelocity += impulse * properties.inversemass;
}

void RigidBody2D::ApplyImpulseAtPosition(const glm::vec2& impulseposition, const glm::vec2& impulse) {
    if (properties.mass <= 0)
        return;
    auto cross2D = [](const glm::vec2& a,  const glm::vec2& b) {
        return (a.x * b.y) - (a.y * b.x);
    };
    
    linearvelocity += impulse * properties.inversemass;
    angularvelocity += cross2D(impulseposition - position, impulse) * properties.inverseinertia;
}

Collider2D::Collider2D(PhysicsHandle id, std::vector<glm::vec3>& vertices, glm::vec3 half_extents): Collider2D(id, vertices, glm::vec2(half_extents.x, half_extents.y)) {};
Collider2D::Collider2D(PhysicsHandle id, std::vector<glm::vec3>& vertices, glm::vec2 half_extents): handle(id), half_extents(half_extents) {
    for (auto& position : vertices) {
        localpoints.emplace_back(position);
        points.emplace_back(position);
    }
};

void Collider2D::UpdateTransform(glm::vec2 position, float rotation) {
    for (size_t i = 0; i<points.size(); ++i) {
        points[i] = transformpoint(localpoints[i], position, rotation);
    }
}

glm::vec2 Collider2D::transformpoint(glm::vec2 point, glm::vec2 position, float rotation) const {
    glm::mat4 rot = glm::rotate(glm::mat4(1.0f), rotation, glm::vec3(0.0f, 0.0f, 1.0f));
    return glm::vec2(rot * glm::vec4(point * half_extents, 0.0f, 1.0f)) + position;
}