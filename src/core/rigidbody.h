#include "maths.hpp"
#ifndef RIGIDBODY_HPP
#define RIGIDBODY_HPP

enum class ShapeType {
    Sphere,
    Box
};

struct AABB {
    PhysMath::Vec3 min{0.0f, 0.0f, 0.0f};
    PhysMath::Vec3 max{0.0f, 0.0f, 0.0f};

    bool overlaps(const AABB& other) const {
        return (min.x <= other.max.x && max.x >= other.min.x) &&
               (min.y <= other.max.y && max.y >= other.min.y) &&
               (min.z <= other.max.z && max.z >= other.min.z);
    }
};

class RigidBody {
public:
    ShapeType shape = ShapeType::Sphere;

    PhysMath::Vec3 position{0.0f, 0.0f, 0.0f};
    PhysMath::Vec3 velocity{0.0f, 0.0f, 0.0f};
    PhysMath::Quat orientation{1.0f, 0.0f, 0.0f, 0.0f};
    PhysMath::Vec3 angularVelocity{0.0f, 0.0f, 0.0f};

    float radius = 0.5f;
    PhysMath::Vec3 halfExtents{0.5f, 0.5f, 0.5f};

    float invMass = 1.0f; // 0.0f = static immovable body
    PhysMath::Mat3 invInertiaLocal{};
    float restitution = 0.75f;
    float friction = 0.4f;
    PhysMath::Vec3 color{1.0f, 1.0f, 1.0f};

    RigidBody() = default;

    // Factory: 3D Sphere
    static RigidBody createSphere(PhysMath::Vec3 pos, PhysMath::Vec3 vel, float radius, float mass,
                                  float restitution = 0.85f, PhysMath::Vec3 color = {1.0f, 1.0f, 1.0f}) {
        RigidBody b;
        b.shape = ShapeType::Sphere;
        b.position = pos;
        b.velocity = vel;
        b.radius = radius;
        b.halfExtents = {radius, radius, radius};
        b.restitution = restitution;
        b.color = color;

        if (mass > 0.0f) {
            b.invMass = 1.0f / mass;
            // Solid sphere inertia: I = (2/5) * m * r^2
            float invI = 2.5f * b.invMass / (radius * radius);
            b.invInertiaLocal = PhysMath::Mat3::diagonal(invI, invI, invI);
        } else {
            b.invMass = 0.0f;
        }
        return b;
    }

    // Factory: 3D Oriented Box (OBB)
    static RigidBody createBox(PhysMath::Vec3 pos, PhysMath::Vec3 vel, PhysMath::Vec3 halfExtents, float mass,
                               float restitution = 0.5f, PhysMath::Vec3 color = {1.0f, 1.0f, 1.0f}) {
        RigidBody b;
        b.shape = ShapeType::Box;
        b.position = pos;
        b.velocity = vel;
        b.halfExtents = halfExtents;
        b.radius = halfExtents.length(); // Bounding radius
        b.restitution = restitution;
        b.color = color;

        if (mass > 0.0f) {
            b.invMass = 1.0f / mass;
            // Box dimensions w = 2*hx, h = 2*hy, d = 2*hz -> I_x = (1/12)*m*(h^2 + d^2) = (1/3)*m*(hy^2 + hz^2)
            float ix = (1.0f / 3.0f) * mass * (halfExtents.y * halfExtents.y + halfExtents.z * halfExtents.z);
            float iy = (1.0f / 3.0f) * mass * (halfExtents.x * halfExtents.x + halfExtents.z * halfExtents.z);
            float iz = (1.0f / 3.0f) * mass * (halfExtents.x * halfExtents.x + halfExtents.y * halfExtents.y);
            b.invInertiaLocal = PhysMath::Mat3::diagonal(1.0f / ix, 1.0f / iy, 1.0f / iz);
        } else {
            b.invMass = 0.0f;
        }
        return b;
    }

    PhysMath::Mat3 getWorldInvInertia() const {
        if (invMass <= 0.0f) return PhysMath::Mat3{};
        PhysMath::Mat3 R = PhysMath::Mat3::fromQuat(orientation);
        return R * invInertiaLocal * R.transposed();
    }
    AABB getWorldAABB() const {
        if (shape == ShapeType::Sphere) {
            PhysMath::Vec3 r{radius, radius, radius};
            return {position - r, position + r};
        }

        PhysMath::Mat3 R = PhysMath::Mat3::fromQuat(orientation);
        PhysMath::Vec3 c0 = R.col(0);
        PhysMath::Vec3 c1 = R.col(1);
        PhysMath::Vec3 c2 = R.col(2);

        PhysMath::Vec3 worldHalf{
            std::abs(c0.x) * halfExtents.x + std::abs(c1.x) * halfExtents.y + std::abs(c2.x) * halfExtents.z,
            std::abs(c0.y) * halfExtents.x + std::abs(c1.y) * halfExtents.y + std::abs(c2.y) * halfExtents.z,
            std::abs(c0.z) * halfExtents.x + std::abs(c1.z) * halfExtents.y + std::abs(c2.z) * halfExtents.z
        };
        return {position - worldHalf, position + worldHalf};
    }

    void applyImpulseAtPoint(const PhysMath::Vec3& impulse, const PhysMath::Vec3& r) {
        if (invMass <= 0.0f) return;
        velocity += impulse * invMass;
        angularVelocity += getWorldInvInertia() * PhysMath::cross(r, impulse);
    }

    void applyForce(const PhysMath::Vec3& force, float deltaTime) {
        if (invMass <= 0.0f) return;
        velocity += (force * invMass) * deltaTime;
    }

    void update(float deltaTime) {
        if (invMass <= 0.0f) return;
        position += velocity * deltaTime;

        // Slight angular damping prevents endless micro-jitter on stacked boxes
        angularVelocity *= (1.0f - 0.15f * deltaTime);

        PhysMath::Quat spin(0.0f, angularVelocity.x, angularVelocity.y, angularVelocity.z);
        orientation = (orientation + (spin * orientation) * (0.5f * deltaTime)).normalized();
    }
};

#endif // RIGIDBODY_HPP