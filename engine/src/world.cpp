#include <include/world.hpp>

namespace lambda {
    ConstraintHandler2D::ConstraintHandler2D(World& world): world(world) {}

    bool ConstraintHandler2D::test_aabb(const Collider2D& cA, const Collider2D& cB) const {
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

        const RigidBody2D& rbB = world.rigidbodies[cB.handle.id];
        projection pB{
            .min = getminpoint(cB),
            .max = getmaxpoint(cB)
        };

        return pA.overlap(pB);
    }

    CollisionManifold::CollisionManifold() {
        contacts.reserve(2);
    }

    CollisionManifold ConstraintHandler2D::test_sat(const Collider2D& cA, const Collider2D& cB) const {
        using edge = std::array<glm::vec2, 2>;
        struct clippededge {
            std::array<glm::vec2, 2> points;
            size_t count{0};
            const bool empty() {
                return count == 0;
            }
        };
        struct projection {
            projection(const Collider2D& c, const RigidBody2D& b, glm::vec2 normal) {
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

        const RigidBody2D& rbA = world.rigidbodies[cA.handle.id];
        const RigidBody2D& rbB = world.rigidbodies[cB.handle.id];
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
            
            projection pA(cA, rbA, normal);
            projection pB(cB, rbB, normal);
            float overlap = pA.overlap(pB);
            if (overlap <= 0.0f)
                return manifold;
            glm::vec2 collisiondir = glm::normalize(rbB.position - rbA.position);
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

            projection pA(cA, rbA, normal);
            projection pB(cB, rbB, normal);
            float overlap = pA.overlap(pB);
            if (overlap <= 0.0f)
                return manifold;
            glm::vec2 collisiondir = glm::normalize(rbA.position - rbB.position);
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
            manifold.reference = cB.handle;
            manifold.incident = cA.handle;
        }
        else {
            incident = getClosestAlignedEdge(cB, -manifold.normal);
            manifold.reference = cA.handle;
            manifold.incident = cB.handle;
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

    float ConstraintHandler2D::combine_friction(float a, float b) {
        return a * b;
    }

    float ConstraintHandler2D::combine_restitution(float a, float b) {
        return std::max(a, b);
    }

    // Applies collision impulses based on collision manifold
    void ConstraintHandler2D::solve_collision(CollisionManifold& manifold) {
        auto crossfv2 = [](float a, const glm::vec2& b) {
            return glm::vec2(-a * b.y, a * b.x);
        };
        auto cross2D = [](const glm::vec2& a,  const glm::vec2& b) {
            return (a.x * b.y) - (a.y * b.x);
        };

        RigidBody2D& A = world.rigidbodies[manifold.reference.id];
        RigidBody2D& B = world.rigidbodies[manifold.incident.id];
        glm::vec2 t = {-manifold.normal.y, manifold.normal.x};
        float friction = combine_friction(A.properties.friction, B.properties.friction);

        for (Contact& point : manifold.contacts) {
            glm::vec2 rA = point.position - A.position;
            glm::vec2 rB = point.position - B.position;
            glm::vec2 n = manifold.normal;

            float beta = 1.0f;
            float gamma = 1.0f;

            glm::vec2 vApoint = A.linearvelocity + crossfv2(A.angularvelocity, rA);
            glm::vec2 vBpoint = B.linearvelocity + crossfv2(B.angularvelocity, rB);
            float vRelAlongNormal = glm::dot(vBpoint - vApoint, n);
            float normalK = A.properties.inversemass + B.properties.inversemass + pow(cross2D(rA, n), 2) * A.properties.inverseinertia + pow(cross2D(rB, n), 2) * B.properties.inverseinertia;

            if (normalK == 0.0f)
                continue;

            float deltaNormalImpulse = (-vRelAlongNormal + point.velocityBias) / normalK;
            float oldNormalImpulse = point.accumulatednormalImpulse;
            point.accumulatednormalImpulse = std::max(0.0f, oldNormalImpulse + deltaNormalImpulse);
            deltaNormalImpulse = point.accumulatednormalImpulse - oldNormalImpulse;

            float vRelAlongTangent = glm::dot(vBpoint - vApoint, t);
            float tangentK = A.properties.inversemass + B.properties.inversemass +  pow(cross2D(rA, t), 2) * A.properties.inverseinertia + pow(cross2D(rB, t), 2) * B.properties.inverseinertia;
            float deltaTangentImpulse = -vRelAlongTangent / tangentK;
            float oldTangentImpulse = point.accumulatedtangentImpulse;
            point.accumulatedtangentImpulse = std::max(-friction*point.accumulatednormalImpulse, std::min(friction*point.accumulatednormalImpulse, oldTangentImpulse + deltaTangentImpulse));
            deltaTangentImpulse = point.accumulatedtangentImpulse - oldTangentImpulse;

            A.ApplyImpulseAtPosition(point.position, deltaNormalImpulse * -n + deltaTangentImpulse * -t);
            B.ApplyImpulseAtPosition(point.position, deltaNormalImpulse * n + deltaTangentImpulse * t);
        }
    }

    void ConstraintHandler2D::FindCollisions() {
        manifolds.clear();
        for (size_t i=0; i<world.colliders.size(); ++i) {
            for (size_t j=i+1; j<world.colliders.size(); ++j) {
                if (!test_aabb(world.colliders[i], world.colliders[j]))
                    continue;
                CollisionManifold manifold = test_sat(world.colliders[i], world.colliders[j]);
                if (manifold.colliding) {
                    //for (const auto& point : manifold.contacts) {
                    //    DebugDrawBuffer::AddPoint(point.position, color::yellow);
                    //}
                    
                    RigidBody2D& A = world.rigidbodies[manifold.reference.id];
                    RigidBody2D& B = world.rigidbodies[manifold.incident.id];
                    glm::vec2 n = manifold.normal;
                    float e = combine_restitution(A.properties.restitution, B.properties.restitution);

                    for (Contact& point : manifold.contacts) {
                        glm::vec2 rA = point.position - A.position;
                        glm::vec2 rB = point.position - B.position;
                        float vrel = glm::dot(B.linearvelocity - A.linearvelocity, n)
                                + B.angularvelocity * (rB.x * n.y - rB.y * n.x)
                                - A.angularvelocity * (rA.x * n.y - rA.y * n.x);

                        //point.accumulatednormalImpulse = 0.0f;
                        //point.accumulatedtangentImpulse = 0.0f;
                        point.velocityBias = (vrel < -0.5f) ? (-e * vrel) : 0.0f;
                    }

                    manifolds.emplace_back(std::move(manifold));
                }
            }
        }
    }

    void ConstraintHandler2D::SolveCollisions() {
        for (int i=0; i<8; ++i) {
            for (auto& manifold : manifolds) {
                solve_collision(manifold);
            }
        }
    }

    World::World(): constrainthandler(*this) {}

    void World::integratevelocity(RigidBody2D& rigidbody, float dt) {
        if (rigidbody.properties.mass <= 0)
            return;

        rigidbody.linearvelocity += rigidbody.m_forceaccumulator * rigidbody.properties.inversemass * dt;
        rigidbody.m_forceaccumulator = glm::vec2(0.0f);
    }
    void World::integratetransform(RigidBody2D& rigidbody, float dt) {
        if (rigidbody.properties.mass <= 0)
            return;

        rigidbody.position += rigidbody.linearvelocity * dt;
        rigidbody.rotation += rigidbody.angularvelocity * dt;
    }

    void World::Simulate(float dt) {
        for (auto& rigidbody : rigidbodies) {
            if (rigidbody.properties.mass <= 0)
                continue;

            integratevelocity(rigidbody, dt);
            rigidbody.linearvelocity -= glm::vec2{0.0f, settings.gravity} * dt;
        }
        constrainthandler.FindCollisions();
        constrainthandler.SolveCollisions();
        for (auto& rigidbody : rigidbodies) {
            integratetransform(rigidbody, dt);
        }
    }
}