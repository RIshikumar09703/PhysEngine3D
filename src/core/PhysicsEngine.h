#pragma once
#include <vector>
#include <utility>
#include <algorithm>
#include "rigidbody.h"
#include "Broadphase.h"

struct ContactDebug {
    PhysMath::Vec3 point;
    PhysMath::Vec3 normal;
    float penetration;
};

struct RaycastHit {
    int bodyIndex = -1;
    float distance = 0.0f;
    PhysMath::Vec3 point;
    PhysMath::Vec3 normal;
};

class PhysicsEngine {
private:
    std::vector<RigidBody> bodies;
    std::vector<ContactDebug> debugContacts;
    SpatialHashGrid broadphase{2.0f};
    std::vector<std::pair<int, int>> candidatePairs;
    PhysMath::Vec3 gravity{0.0f, -9.81f, 0.0f};

public:
    RigidBody& addBody(const RigidBody& body) {
        bodies.push_back(body);
        return bodies.back();
    }

    void clearDynamicBodies() {
        bodies.erase(
            std::remove_if(bodies.begin(), bodies.end(),
                [](const RigidBody& b) { return b.invMass > 0.0f; }),
            bodies.end()
        );
    }

    const std::vector<RigidBody>& getBodies() const { return bodies; }
    RigidBody& getBody(int index) { return bodies[index]; }
    int getBodyCount() const { return static_cast<int>(bodies.size()); }
    const std::vector<ContactDebug>& getDebugContacts() const { return debugContacts; }
    int getLastCandidatePairCount() const { return static_cast<int>(candidatePairs.size()); }
    const std::vector<AABB>& getBroadphaseAABBs() const { return broadphase.getCachedAABBs(); }

    RaycastHit raycast(const PhysMath::Vec3& origin, const PhysMath::Vec3& dir, bool dynamicOnly = true) const;

    void step(float dt) {
        const float arenaHalfX = 6.0f;
        const float arenaHalfZ = 6.0f;
        debugContacts.clear();

        // 1. Integrate forces & resolve arena boundaries
        for (auto& body : bodies) {
            if (body.invMass <= 0.0f) continue;
            body.applyForce(gravity / body.invMass, dt);
            body.update(dt);

            if (body.shape == ShapeType::Sphere) {
                resolveSphereBounds(body, arenaHalfX, arenaHalfZ);
            } else {
                resolveBoxBounds(body, arenaHalfX, arenaHalfZ);
            }
        }

        // 2. Broadphase Spatial Hash Grid -> Narrowphase Impulse Resolution
        broadphase.computeCandidatePairs(bodies, candidatePairs);
        for (const auto& pair : candidatePairs) {
            resolveCollision(bodies[pair.first], bodies[pair.second]);
        }
    }

private:
    void applyContactImpulse(RigidBody& a, RigidBody& b, const PhysMath::Vec3& contactPoint, const PhysMath::Vec3& normal, float penetration);
    void resolvePlaneContact(RigidBody& body, const PhysMath::Vec3& worldPt, const PhysMath::Vec3& planeNormal, float penetration);
    bool collideSphereSphere(RigidBody& a, RigidBody& b);
    bool collideSphereBox(RigidBody& sphere, RigidBody& box);
    bool collideBoxBox(RigidBody& a, RigidBody& b);

    void resolveSphereBounds(RigidBody& body, float halfX, float halfZ);
    void resolveBoxBounds(RigidBody& body, float halfX, float halfZ);
    void resolveCollision(RigidBody& a, RigidBody& b);
};