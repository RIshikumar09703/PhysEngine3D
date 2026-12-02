#pragma once
#include "maths.hpp"
#include "PhysicsEngine.h"

class CharacterController {
public:
    PhysMath::Vec3 position{0.0f, 0.0f, 3.5f}; // Feet position on ground
    PhysMath::Vec3 velocity{0.0f, 0.0f, 0.0f};
    float radius = 0.35f;
    float height = 1.8f; // Total height from feet to top of head

    float moveSpeed = 5.5f;
    float jumpSpeed = 6.2f;
    float gravity = -18.0f;
    float pushStrength = 14.0f;
    bool isGrounded = false;
    float facingYaw = 0.0f;

    // Capsule internal segment endpoints (from bottom sphere center to top sphere center)
    PhysMath::Vec3 getSegmentBottom() const {
        return position + PhysMath::Vec3(0.0f, radius, 0.0f);
    }

    PhysMath::Vec3 getSegmentTop() const {
        return position + PhysMath::Vec3(0.0f, height - radius, 0.0f);
    }

    PhysMath::Vec3 getCenter() const {
        return position + PhysMath::Vec3(0.0f, height * 0.5f, 0.0f);
    }

    void update(float dt, const PhysMath::Vec3& wishDir, bool jumpPressed, PhysicsEngine& world);

private:
    void resolveEnvironment(PhysicsEngine& world);
    static PhysMath::Vec3 closestPointOnSegment(const PhysMath::Vec3& a, const PhysMath::Vec3& b, const PhysMath::Vec3& p);
};