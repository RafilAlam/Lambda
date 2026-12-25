#include <simulation.hpp>

World::World() {
    properties.reserve(1000);
    transforms.reserve(1000);
    velocities.reserve(1000);
    colliders.reserve(1000);
}

RigidBody2D World::create_rigidbody(std::vector<glm::vec3> mesh, glm::vec2 half_extents, float mass, float friction, float restitution) {
    RigidBody2D body;
    PhysicsID id = properties.dense.size();
    body.properties = &properties.emplace_back(id, id, half_extents, mass, friction, restitution);
    body.transform = &transforms.emplace_back(id, id);
    body.velocity = &velocities.emplace_back(id, id);
    colliders.emplace_back(id, id, mesh, half_extents);

    return body;
}

StaticBody2D World::create_staticbody(std::vector<glm::vec3> mesh, glm::vec2 half_extents, float friction, float restitution) {
    StaticBody2D body;
    PhysicsID id = properties.dense.size();
    body.properties = &properties.emplace_back(id, id, half_extents, 0.0f, friction, restitution);
    body.transform = &transforms.emplace_back(id, id);
    velocities.emplace_back(id, id);
    colliders.emplace_back(id, id, mesh, half_extents);

    return body;
}

void World::ApplyImpulse(PhysicsID id, const glm::vec2& impulse) {
    if (properties[id].mass == 0)
        return;
    velocities[id].linear += impulse * properties[id].inversemass;
}

void World::ApplyImpulseAtPosition(PhysicsID id, const glm::vec2& impulseposition, const glm::vec2& impulse) {
    if (properties[id].mass == 0)
        return;
    auto cross2D = [](const glm::vec2& a,  const glm::vec2& b) {
        return (a.x * b.y) - (a.y * b.x);
    };
    
    velocities[id].linear += impulse * properties[id].inversemass;
    velocities[id].angular += cross2D(impulseposition - transforms[id].position, impulse) * properties[id].inverseinertia;
}

bool PhysicsSimulation::test_aabb(const Collider2D& cA, const Collider2D& cB) const {
    struct projection {
        glm::vec2 min;
        glm::vec2 max;
        bool overlap(projection other) const {
            return (min.x <= other.max.x && max.x >= other.min.x) && 
                (min.y <= other.max.y && max.y >= other.min.y); 
        }
    };
    auto getminpoint = [](const Collider2D& c) {
        float minx{FLT_MAX};
        float miny{FLT_MAX};
        for (const auto& point : c.points) {
            if (point.x < minx)
                minx = point.x;
            if (point.y < miny)
                miny = point.y;
        }
        return glm::vec2(minx, miny);
    };
    auto getmaxpoint = [](const Collider2D& c) {
        float maxx{-FLT_MAX};
        float maxy{-FLT_MAX};
        for (const auto& point : c.points) {
            if (point.x > maxx)
                maxx = point.x;
            if (point.y > maxy)
                maxy = point.y;
        }
        return glm::vec2(maxx, maxy);
    };

    projection pA{
        .min = getminpoint(cA),
        .max = getmaxpoint(cA)
    };

    projection pB{
        .min = getminpoint(cB),
        .max = getmaxpoint(cB)
    };

    return pA.overlap(pB);
}

CollisionManifold::CollisionManifold() {
    contacts.reserve(2);
}

CollisionManifold PhysicsSimulation::test_sat(const Transform2D& tA, const Collider2D& cA, const Transform2D& tB, const Collider2D& cB) const {
    using edge = std::array<glm::vec2, 2>;
    struct clippededge {
        std::array<glm::vec2, 2> points;
        size_t count{0};
        const bool empty() {
            return count == 0;
        }
    };
    struct projection {
        projection(const Collider2D& c, glm::vec2 normal) {
            for (glm::vec2 point : c.points) {
                float dot = glm::dot(point, normal);
                if (dot < min)
                    min = dot;
                if (dot > max)
                    max = dot;
            }
        }
        const float overlap(projection other) {
            return std::min(max - other.min, other.max - min);
        }
        float min{std::numeric_limits<float>::max()};
        float max{std::numeric_limits<float>::lowest()};
    };
    auto getClosestAlignedEdge = [](const Collider2D& c, glm::vec2 referenceNormal) {
        edge incident;
        float maxalign{-FLT_MAX};
        size_t prev_idx = c.points.size() - 1;
        for (size_t current_idx=0; current_idx<c.points.size(); ++current_idx) {
            glm::vec2 p0 = c.points[current_idx];
            glm::vec2 p1 = c.points[prev_idx];
            glm::vec2 normal = glm::normalize(p0 - p1);
            normal = {normal.y, -normal.x};
            
            float align = glm::dot(normal, referenceNormal);
            if (align > maxalign) {
                incident = {p0, p1};
                maxalign = align;
            }

            prev_idx = current_idx;
        }

        return incident;
    };
    auto clip = [](glm::vec2 clippingedge, glm::vec2 referencepoint, clippededge input) {
        if (input.empty())
            return input;

        if (input.count == 1) {
            float s = glm::dot(clippingedge, input.points[0]) - glm::dot(clippingedge, referencepoint);

            if (s <= 0.0f) {
                return clippededge{{input.points[0]}, 1};
            }

            return clippededge{};
        }

        float s1 = glm::dot(clippingedge, input.points[0]) - glm::dot(clippingedge, referencepoint);
        float s2 = glm::dot(clippingedge, input.points[1]) - glm::dot(clippingedge, referencepoint);
        
        bool inside0 = s1 <= 0;
        bool inside1 = s2 <= 0;

        if (inside0 && inside1)
            return input;
        if (!inside0 && !inside1) {
            return clippededge{};
        }

        float t = s1 / (s1 - s2);
        glm::vec2 intersection = input.points[0] + t * (input.points[1] - input.points[0]);
        
        return inside0
        ? clippededge{{input.points[0], intersection}, 2}
        : clippededge{{intersection, input.points[1]}, 2};
    };

    CollisionManifold manifold;
    float minoverlap{std::numeric_limits<float>::max()};
    bool sAincident{false};
    edge reference;
    edge incident;

    size_t prev_idx = cA.points.size() - 1;

    // Find Reference Edge in A
    for (size_t current_idx=0; current_idx<cA.points.size(); ++current_idx) {
        glm::vec2 p0 = cA.points[current_idx];
        glm::vec2 p1 = cA.points[prev_idx];
        glm::vec2 normal = glm::normalize(p0 - p1);
        normal = {normal.y, -normal.x};
        
        projection pA(cA, normal);
        projection pB(cB, normal);
        float overlap = pA.overlap(pB);
        if (overlap <= 0.0f)
            return manifold;
        glm::vec2 collisiondir = glm::normalize(tB.position - tA.position);
        if (overlap < minoverlap && glm::dot(normal, collisiondir) >= 0) {
            reference = {p0, p1};
            manifold.normal = normal;
            minoverlap = overlap;
        }

        prev_idx = current_idx;
    }

    prev_idx = cB.points.size() - 1;

    // Find Reference Edge in B
    for (size_t current_idx=0; current_idx<cB.points.size(); ++current_idx) {
        glm::vec2 p0 = cB.points[current_idx];
        glm::vec2 p1 = cB.points[prev_idx];
        glm::vec2 normal = glm::normalize(p0 - p1);
        normal = {normal.y, -normal.x};

        projection pA(cA, normal);
        projection pB(cB, normal);
        float overlap = pA.overlap(pB);
        if (overlap <= 0.0f)
            return manifold;
        glm::vec2 collisiondir = glm::normalize(tA.position - tB.position);
        if (overlap < minoverlap && glm::dot(normal, collisiondir) >= 0) {
            reference = {p0, p1};
            manifold.normal = normal;
            minoverlap = overlap;
            sAincident = true;
        }

        prev_idx = current_idx;
    }



    if (sAincident) {
        incident = getClosestAlignedEdge(cA, -manifold.normal);
        manifold.reference = cB.id;
        manifold.incident = cA.id;
    }
    else {
        incident = getClosestAlignedEdge(cB, -manifold.normal);
        manifold.reference = cA.id;
        manifold.incident = cB.id;
    }

    glm::vec2 refdirection = glm::normalize(reference[0] - reference[1]);
    
    // detected reference and incident points
    //DebugDrawBuffer::AddLine(reference[0], reference[1], color::red);
    //DebugDrawBuffer::AddLine(incident[0], incident[1], color::blue);

    // Clipping
    clippededge clipped = {incident, 2};
    clipped = clip(refdirection, reference[0], clipped);
    clipped = clip(-refdirection, reference[1], clipped);
    if (clipped.empty())
        return manifold;
    
    float clippingedge2 = glm::dot(manifold.normal, reference[0]);
    for (size_t i=0; i<clipped.count; ++i) {
        float depth = glm::dot(manifold.normal, clipped.points[i]) - clippingedge2;
        if (depth < 0)
            manifold.contacts.emplace_back(clipped.points[i], depth);
    }

    manifold.colliding = !manifold.contacts.empty();
    return manifold;
}

float PhysicsSimulation::combine_friction(float a, float b) {
    return a * b;
}

float PhysicsSimulation::combine_restitution(float a, float b) {
    return std::max(a, b);
}

// Applies collision impulses based on collision manifold
void PhysicsSimulation::solve_collision(CollisionManifold& manifold) {
    auto crossfv2 = [](float a, const glm::vec2& b) {
        return glm::vec2(-a * b.y, a * b.x);
    };
    auto cross2D = [](const glm::vec2& a,  const glm::vec2& b) {
        return (a.x * b.y) - (a.y * b.x);
    };

    PhysicsID A = manifold.reference;
    PhysicsID B = manifold.incident;

    glm::vec2 t = {-manifold.normal.y, manifold.normal.x};
    float friction = combine_friction(world.properties[A].friction, world.properties[B].friction);

    for (Contact& point : manifold.contacts) {
        glm::vec2 rA = point.position - world.transforms[manifold.reference].position;
        glm::vec2 rB = point.position - world.transforms[manifold.incident].position;
        glm::vec2 n = manifold.normal;

        float beta = 1.0f;
        float gamma = 1.0f;

        glm::vec2 vApoint = world.velocities[A].linear + crossfv2(world.velocities[A].angular, rA);
        glm::vec2 vBpoint = world.velocities[B].linear + crossfv2(world.velocities[B].angular, rB);
        float vRelAlongNormal = glm::dot(vBpoint - vApoint, n);
        float normalK = world.properties[A].inversemass + world.properties[B].inversemass + pow(cross2D(rA, n), 2) * world.properties[A].inverseinertia + pow(cross2D(rB, n), 2) * world.properties[B].inverseinertia;

        if (normalK == 0.0f)
            continue;

        float deltaNormalImpulse = (-vRelAlongNormal + point.velocityBias) / normalK;
        float oldNormalImpulse = point.accumulatednormalImpulse;
        point.accumulatednormalImpulse = std::max(0.0f, oldNormalImpulse + deltaNormalImpulse);
        deltaNormalImpulse = point.accumulatednormalImpulse - oldNormalImpulse;

        float vRelAlongTangent = glm::dot(vBpoint - vApoint, t);
        float tangentK = world.properties[A].inversemass + world.properties[B].inversemass +  pow(cross2D(rA, t), 2) * world.properties[A].inverseinertia + pow(cross2D(rB, t), 2) * world.properties[B].inverseinertia;
        float deltaTangentImpulse = -vRelAlongTangent / tangentK;
        float oldTangentImpulse = point.accumulatedtangentImpulse;
        point.accumulatedtangentImpulse = std::max(-friction*point.accumulatednormalImpulse, std::min(friction*point.accumulatednormalImpulse, oldTangentImpulse + deltaTangentImpulse));
        deltaTangentImpulse = point.accumulatedtangentImpulse - oldTangentImpulse;

        world.ApplyImpulseAtPosition(A, point.position, deltaNormalImpulse * -n + deltaTangentImpulse * -t);
        world.ApplyImpulseAtPosition(B, point.position, deltaNormalImpulse * n + deltaTangentImpulse * t);
    }
}

void PhysicsSimulation::find_collisions() {
    manifolds.clear();
    for (size_t i=0; i<world.colliders.dense.size(); ++i) {
        for (size_t j=i+1; j<world.colliders.dense.size(); ++j) {
            PhysicsID A = world.colliders.dense[i].id;
            PhysicsID B = world.colliders.dense[j].id;
            if (!test_aabb(world.colliders[A], world.colliders[B])) // Broad-Phase Testing
                continue;
            CollisionManifold manifold = test_sat(world.transforms[A], world.colliders[A], world.transforms[B], world.colliders[B]); // Narrow-Phase Testing
            if (manifold.colliding) {
                manifolds.push_back(manifold);
            }
        }
        for (auto& manifold : manifolds) {
                PhysicsID A = manifold.reference;
                PhysicsID B = manifold.incident;
                glm::vec2 n = manifold.normal;
                float e = combine_restitution(world.properties[A].restitution, world.properties[B].restitution);

                for (Contact& point : manifold.contacts) {
                    glm::vec2 rA = point.position - world.transforms[A].position;
                    glm::vec2 rB = point.position - world.transforms[B].position;
                    float vrel = glm::dot(world.velocities[B].linear - world.velocities[A].linear, n)
                            + world.velocities[B].angular * (rB.x * n.y - rB.y * n.x)
                            - world.velocities[A].angular * (rA.x * n.y - rA.y * n.x);

                    //point.accumulatednormalImpulse = 0.0f;
                    //point.accumulatedtangentImpulse = 0.0f;
                    point.velocityBias = (vrel < -0.5f) ? (-e * vrel) : 0.0f;
                }

                manifolds.push_back(manifold);
            }
    }
}

void PhysicsSimulation::solve_collisions() {
    for (int i=0; i<8; ++i) {
        for (auto& manifold : manifolds) {
            solve_collision(manifold);
        }
    }
}

void PhysicsSimulation::integrate_transform(Transform2D& transform, Velocity2D& velocity, float dt) {
    transform.position += velocity.linear * dt;
    transform.rotation += velocity.angular * dt;
}

void PhysicsSimulation::simulate(float dt) {
    for (auto& velocity : world.velocities.dense) {
        if (world.properties[velocity.id].mass == 0)
            continue;
        velocity.linear -= glm::vec2{0.0f, world.settings.gravity} * dt; // Gravity
    }
    find_collisions();
    solve_collisions();
    for (auto& transform : world.transforms.dense) {
        integrate_transform(transform, world.velocities[transform.id], dt);
    }
    for (auto& collider : world.colliders.dense) {
        collider.update_transform(world.transforms[collider.id]);
    }
}