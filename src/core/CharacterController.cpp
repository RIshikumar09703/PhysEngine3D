#include "CharacterController.h"
#include <cmath>
#include <algorithm>

using namespace PhysMath;

Vec3 CharacterController::closestPointOnSegment(const Vec3& a, const Vec3& b, const Vec3& p) {
    Vec3 ab = b - a;
    float abLenSq = dot(ab, ab);
    if (abLenSq <= EPSILON) return a;
    float t = std::max(0.0f, std::min(1.0f, dot(p - a, ab) / abLenSq));
    return a + ab * t;
}

void CharacterController::update(float dt, const Vec3& wishDir, bool jumpPressed, PhysicsEngine& world) {
    // 1. Horizontal movement & facing yaw
    Vec3 targetVel = wishDir * moveSpeed;
    float accel = isGrounded ? 18.0f : 6.0f;
    velocity.x += (targetVel.x - velocity.x) * std::min(1.0f, accel * dt);
    velocity.z += (targetVel.z - velocity.z) * std::min(1.0f, accel * dt);

    if (wishDir.lengthSq() > 0.01f) {
        facingYaw = std::atan2(wishDir.x, wishDir.z);
    }

    // 2. Jump & Gravity
    if (jumpPressed && isGrounded) {
        velocity.y = jumpSpeed;
        isGrounded = false;
    }
    velocity.y += gravity * dt;

    // 3. Integrate & run 3 solver iterations for smooth corner/wall sliding
    position += velocity * dt;
    isGrounded = false;

    for (int iter = 0; iter < 3; ++iter) {
        resolveEnvironment(world);
    }
}

void CharacterController::resolveEnvironment(PhysicsEngine& world) {
    const float arenaHalfX = 6.0f;
    const float arenaHalfZ = 6.0f;

    // Ground plane (Y = 0)
    if (position.y <= 0.0f) {
        position.y = 0.0f;
        if (velocity.y < 0.0f) velocity.y = 0.0f;
        isGrounded = true;
    }

    // Arena perimeter walls
    if (position.x - radius < -arenaHalfX) {
        position.x = -arenaHalfX + radius;
        if (velocity.x < 0.0f) velocity.x = 0.0f;
    } else if (position.x + radius > arenaHalfX) {
        position.x = arenaHalfX - radius;
        if (velocity.x > 0.0f) velocity.x = 0.0f;
    }
    if (position.z - radius < -arenaHalfZ) {
        position.z = -arenaHalfZ + radius;
        if (velocity.z < 0.0f) velocity.z = 0.0f;
    } else if (position.z + radius > arenaHalfZ) {
        position.z = arenaHalfZ - radius;
        if (velocity.z > 0.0f) velocity.z = 0.0f;
    }

    Vec3 segA = getSegmentBottom();
    Vec3 segB = getSegmentTop();

    // Collide against all rigid bodies in PhysicsEngine
    for (int i = 0; i < world.getBodyCount(); ++i) {
        RigidBody& b = world.getBody(i);

        Vec3 capsulePt{0.0f, 0.0f, 0.0f};
        Vec3 bodyPt{0.0f, 0.0f, 0.0f};

        if (b.shape == ShapeType::Sphere) {
            capsulePt = closestPointOnSegment(segA, segB, b.position);
            Vec3 diff = capsulePt - b.position;
            float distSq = dot(diff, diff);
            float minDist = radius + b.radius;
            if (distSq >= minDist * minDist) continue;

            float dist = std::sqrt(distSq);
            Vec3 normal = (dist > EPSILON) ? (diff / dist) : Vec3(0.0f, 1.0f, 0.0f);
            float penetration = minDist - dist;

            position += normal * penetration;
            segA = getSegmentBottom();
            segB = getSegmentTop();

            if (normal.y > 0.65f) isGrounded = true;
            float vn = dot(velocity, normal);
            if (vn < 0.0f) velocity -= normal * vn;

            // Push dynamic spheres
            if (b.invMass > 0.0f) {
                Vec3 pushDir = -normal;
                pushDir.y = 0.0f;
                b.applyImpulseAtPoint(pushDir * (pushStrength * 0.016f), capsulePt - b.position);
            }
        } else {
            // Capsule Segment vs. OBB: find closest point on OBB to capsule segment
            Mat3 R = Mat3::fromQuat(b.orientation);
            Mat3 RT = R.transposed();

            // Sample 3 key points along capsule segment (bottom, mid, top) to find deepest local clamp
            Vec3 samples[3] = {segA, (segA + segB) * 0.5f, segB};
            float bestDistSq = std::numeric_limits<float>::max();
            Vec3 bestCapsulePt = segA;
            Vec3 bestWorldBoxPt = b.position;

            for (const Vec3& s : samples) {
                Vec3 localS = RT * (s - b.position);
                Vec3 clampedLocal{
                    std::max(-b.halfExtents.x, std::min(b.halfExtents.x, localS.x)),
                    std::max(-b.halfExtents.y, std::min(b.halfExtents.y, localS.y)),
                    std::max(-b.halfExtents.z, std::min(b.halfExtents.z, localS.z))
                };
                Vec3 worldBoxPt = b.position + (R * clampedLocal);
                Vec3 capPt = closestPointOnSegment(segA, segB, worldBoxPt);
                float dSq = (capPt - worldBoxPt).lengthSq();
                if (dSq < bestDistSq) {
                    bestDistSq = dSq;
                    bestCapsulePt = capPt;
                    bestWorldBoxPt = worldBoxPt;
                }
            }

            if (bestDistSq >= radius * radius) continue;

            float dist = std::sqrt(bestDistSq);
            Vec3 normal = (dist > EPSILON) ? ((bestCapsulePt - bestWorldBoxPt) / dist) : Vec3(0.0f, 1.0f, 0.0f);
            float penetration = radius - dist;

            position += normal * penetration;
            segA = getSegmentBottom();
            segB = getSegmentTop();

            // Standing on top of a crate counts as grounded!
            if (normal.y > 0.65f) isGrounded = true;

            float vn = dot(velocity, normal);
            if (vn < 0.0f) velocity -= normal * vn;

            // Push dynamic crates
            if (b.invMass > 0.0f) {
                Vec3 pushDir = -normal;
                pushDir.y = 0.0f;
                b.applyImpulseAtPoint(pushDir * (pushStrength * 0.016f), bestWorldBoxPt - b.position);
            }
        }
    }
}