#include <include/components2d.hpp>

namespace lambda {
    PhysicalProperties::PhysicalProperties(float mass, glm::vec2 half_extents, float friction, float restitution): mass(mass), inversemass(mass == 0.0f ? 0.0f : 1.0f/mass), inertia(1.0f/3.0f * mass * (std::pow(half_extents.x, 2) + std::pow(half_extents.y, 2))), inverseinertia(inertia == 0.0f ? 0.0f : 1.0f/inertia), friction(friction), restitution(restitution) {}

    RigidBody2D::RigidBody2D(size_t id, glm::vec2 position, PhysicalProperties properties): properties(properties), position(position), handle{id} {}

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

    Collider2D::Collider2D(size_t id, std::vector<glm::vec3>& vertices, glm::vec2 half_extents): handle{id}, half_extents(half_extents) {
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
}