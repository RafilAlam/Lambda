#include <components2d.hpp>

PhysicalProperties::PhysicalProperties(PhysicsID id, glm::vec2 half_extents, float mass, float friction, float restitution): id(id), mass(mass), inversemass(mass == 0.0f ? 0.0f : 1.0f/mass), inertia(1.0f/3.0f * mass * (std::pow(half_extents.x, 2) + std::pow(half_extents.y, 2))), inverseinertia(inertia == 0.0f ? 0.0f : 1.0f/inertia), friction(friction), restitution(restitution) {}
PhysicalProperties::PhysicalProperties(PhysicsID id, glm::vec3 half_extents, float mass, float friction, float restitution): PhysicalProperties(id, glm::vec2(half_extents.x, half_extents.y), mass, friction, restitution) {}

Collider2D::Collider2D(PhysicsID id, std::vector<glm::vec3>& vertices, glm::vec3 half_extents): Collider2D(id, vertices, glm::vec2(half_extents.x, half_extents.y)) {};
Collider2D::Collider2D(PhysicsID id, std::vector<glm::vec3>& vertices, glm::vec2 half_extents): id(id), half_extents(half_extents) {
    for (auto& position : vertices) {
        localpoints.emplace_back(position);
        points.emplace_back(position);
    }
};

void Collider2D::update_transform(Transform2D& transform) {
    for (size_t i = 0; i<points.size(); ++i) {
        points[i] = transform_point(localpoints[i], transform.position, transform.rotation);
    }
}

glm::vec2 Collider2D::transform_point(glm::vec2 point, glm::vec2 position, float rotation) const {
    glm::mat4 rot = glm::rotate(glm::mat4(1.0f), rotation, glm::vec3(0.0f, 0.0f, 1.0f));
    return glm::vec2(rot * glm::vec4(point * half_extents, 0.0f, 1.0f)) + position;
}