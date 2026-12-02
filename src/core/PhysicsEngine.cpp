#include "PhysicsEngine.h"
#include <cmath>
#include <algorithm>
#include <limits>

using namespace PhysMath;

namespace {
float projectBox(const Vec3 axes[3], const Vec3& halfExtents, const Vec3& axis) {
    return halfExtents.x * std::abs(dot(axes[0], axis))
         + halfExtents.y * std::abs(dot(axes[1], axis))
         + halfExtents.z * std::abs(dot(axes[2], axis));
}
} // namespace

void PhysicsEngine::applyContactImpulse(RigidBody& a, RigidBody& b, const Vec3& contactPoint, const Vec3& normal, float penetration) {
    float totalInvMass = a.invMass + b.invMass;
    if (totalInvMass <= 0.0f) return;

    debugContacts.push_back({contactPoint, normal, penetration});

    // Positional correction (slop + Baumgarte bias)
    const float slop = 0.005f;
    const float percent = 0.65f;
    float corrMag = std::max(penetration - slop, 0.0f) / totalInvMass * percent;
    Vec3 correction = normal * corrMag;
    a.position -= correction * a.invMass;
    b.position += correction * b.invMass;

    Vec3 rA = contactPoint - a.position;
    Vec3 rB = contactPoint - b.position;

    Vec3 velA = a.velocity + cross(a.angularVelocity, rA);
    Vec3 velB = b.velocity + cross(b.angularVelocity, rB);
    Vec3 relVel = velB - velA;

    float velAlongNormal = dot(relVel, normal);
    if (velAlongNormal > 0.0f) return;

    Mat3 invIA = a.getWorldInvInertia();
    Mat3 invIB = b.getWorldInvInertia();

    Vec3 rnA = cross(rA, normal);
    Vec3 rnB = cross(rB, normal);
    float angularTerm = dot(normal, cross(invIA * rnA, rA) + cross(invIB * rnB, rB));
    float denom = totalInvMass + angularTerm;
    if (denom <= EPSILON) return;

    float e = (std::abs(velAlongNormal) < 1.0f) ? 0.0f : std::min(a.restitution, b.restitution);
    float j = -(1.0f + e) * velAlongNormal / denom;

    Vec3 impulse = normal * j;
    a.applyImpulseAtPoint(-impulse, rA);
    b.applyImpulseAtPoint(impulse, rB);

    // Tangential friction impulse
    velA = a.velocity + cross(a.angularVelocity, rA);
    velB = b.velocity + cross(b.angularVelocity, rB);
    relVel = velB - velA;

    Vec3 tangent = relVel - normal * dot(relVel, normal);
    float tLen = tangent.length();
    if (tLen > EPSILON) {
        tangent = tangent / tLen;
        Vec3 rtA = cross(rA, tangent);
        Vec3 rtB = cross(rB, tangent);
        float tDenom = totalInvMass + dot(tangent, cross(invIA * rtA, rA) + cross(invIB * rtB, rB));
        float jt = -dot(relVel, tangent) / tDenom;
        float mu = std::sqrt(a.friction * b.friction);
        jt = std::max(-j * mu, std::min(j * mu, jt));

        Vec3 fImpulse = tangent * jt;
        a.applyImpulseAtPoint(-fImpulse, rA);
        b.applyImpulseAtPoint(fImpulse, rB);
    }
}

void PhysicsEngine::resolvePlaneContact(RigidBody& body, const Vec3& worldPt, const Vec3& planeNormal, float penetration) {
    if (penetration <= 0.0f) return;
    debugContacts.push_back({worldPt, planeNormal, penetration});

    body.position += planeNormal * (penetration * 0.8f);

    Vec3 r = worldPt - body.position;
    Vec3 pointVel = body.velocity + cross(body.angularVelocity, r);
    float vn = dot(pointVel, planeNormal);
    if (vn >= 0.0f) return;

    Mat3 invI = body.getWorldInvInertia();
    Vec3 rn = cross(r, planeNormal);
    float denom = body.invMass + dot(planeNormal, cross(invI * rn, r));
    float e = (std::abs(vn) < 1.0f) ? 0.0f : body.restitution;
    float j = -(1.0f + e) * vn / denom;

    body.applyImpulseAtPoint(planeNormal * j, r);

    // Friction with floor/walls
    pointVel = body.velocity + cross(body.angularVelocity, r);
    Vec3 tangent = pointVel - planeNormal * dot(pointVel, planeNormal);
    float tLen = tangent.length();
    if (tLen > EPSILON) {
        tangent = tangent / tLen;
        Vec3 rt = cross(r, tangent);
        float tDenom = body.invMass + dot(tangent, cross(invI * rt, r));
        float jt = -dot(pointVel, tangent) / tDenom;
        jt = std::max(-j * body.friction, std::min(j * body.friction, jt));
        body.applyImpulseAtPoint(tangent * jt, r);
    }
}

bool PhysicsEngine::collideSphereSphere(RigidBody& a, RigidBody& b) {
    Vec3 diff = b.position - a.position;
    float distSq = dot(diff, diff);
    float minDist = a.radius + b.radius;
    if (distSq >= minDist * minDist) return false;

    float dist = std::sqrt(distSq);
    Vec3 normal = (dist > EPSILON) ? (diff / dist) : Vec3(0.0f, 1.0f, 0.0f);
    Vec3 contactPt = a.position + normal * (a.radius - 0.5f * (minDist - dist));
    applyContactImpulse(a, b, contactPt, normal, minDist - dist);
    return true;
}

bool PhysicsEngine::collideSphereBox(RigidBody& sphere, RigidBody& box) {
    Mat3 R = Mat3::fromQuat(box.orientation);
    Mat3 RT = R.transposed();

    Vec3 localCenter = RT * (sphere.position - box.position);
    Vec3 closestLocal{
        std::max(-box.halfExtents.x, std::min(box.halfExtents.x, localCenter.x)),
        std::max(-box.halfExtents.y, std::min(box.halfExtents.y, localCenter.y)),
        std::max(-box.halfExtents.z, std::min(box.halfExtents.z, localCenter.z))
    };

    Vec3 closestWorld = box.position + (R * closestLocal);
    Vec3 delta = closestWorld - sphere.position;
    float distSq = dot(delta, delta);
    if (distSq >= sphere.radius * sphere.radius) return false;

    float dist = std::sqrt(distSq);
    Vec3 normal = (dist > EPSILON) ? (delta / dist) : R.col(1);
    applyContactImpulse(sphere, box, closestWorld, normal, sphere.radius - dist);
    return true;
}

bool PhysicsEngine::collideBoxBox(RigidBody& a, RigidBody& b) {
    Mat3 RA = Mat3::fromQuat(a.orientation);
    Mat3 RB = Mat3::fromQuat(b.orientation);

    Vec3 axesA[3] = {RA.col(0), RA.col(1), RA.col(2)};
    Vec3 axesB[3] = {RB.col(0), RB.col(1), RB.col(2)};
    Vec3 toCenter = b.position - a.position;

    float minPenetration = std::numeric_limits<float>::max();
    Vec3 bestAxis{0.0f, 1.0f, 0.0f};

    auto testAxis = [&](Vec3 axis) -> bool {
        float lenSq = axis.lengthSq();
        if (lenSq < 1e-6f) return true;
        axis = axis / std::sqrt(lenSq);

        float rA = projectBox(axesA, a.halfExtents, axis);
        float rB = projectBox(axesB, b.halfExtents, axis);
        float dist = std::abs(dot(toCenter, axis));
        float overlap = (rA + rB) - dist;
        if (overlap <= 0.0f) return false;

        if (overlap < minPenetration) {
            minPenetration = overlap;
            bestAxis = (dot(toCenter, axis) < 0.0f) ? -axis : axis;
        }
        return true;
    };

    for (int i = 0; i < 3; ++i) if (!testAxis(axesA[i])) return false;
    for (int i = 0; i < 3; ++i) if (!testAxis(axesB[i])) return false;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!testAxis(cross(axesA[i], axesB[j]))) return false;
        }
    }

    Vec3 supportA = a.position;
    Vec3 supportB = b.position;
    for (int i = 0; i < 3; ++i) {
        supportA += axesA[i] * ((dot(axesA[i], bestAxis) >= 0.0f ? 1.0f : -1.0f) * a.halfExtents.x * (i == 0)
                              + (dot(axesA[i], bestAxis) >= 0.0f ? 1.0f : -1.0f) * a.halfExtents.y * (i == 1)
                              + (dot(axesA[i], bestAxis) >= 0.0f ? 1.0f : -1.0f) * a.halfExtents.z * (i == 2));
        supportB += axesB[i] * ((dot(axesB[i], -bestAxis) >= 0.0f ? 1.0f : -1.0f) * b.halfExtents.x * (i == 0)
                              + (dot(axesB[i], -bestAxis) >= 0.0f ? 1.0f : -1.0f) * b.halfExtents.y * (i == 1)
                              + (dot(axesB[i], -bestAxis) >= 0.0f ? 1.0f : -1.0f) * b.halfExtents.z * (i == 2));
    }
    Vec3 contactPt = (supportA + supportB) * 0.5f;
    applyContactImpulse(a, b, contactPt, bestAxis, minPenetration);
    return true;
}

void PhysicsEngine::resolveSphereBounds(RigidBody& body, float halfX, float halfZ) {
    if (body.position.y - body.radius < 0.0f) {
        body.position.y = body.radius;
        body.velocity.y = -body.velocity.y * body.restitution;
        body.angularVelocity = {
            body.velocity.z / body.radius,
            body.angularVelocity.y * 0.98f,
            -body.velocity.x / body.radius
        };
    }
    if (body.position.x - body.radius < -halfX) {
        body.position.x = -halfX + body.radius;
        body.velocity.x = -body.velocity.x * body.restitution;
    } else if (body.position.x + body.radius > halfX) {
        body.position.x = halfX - body.radius;
        body.velocity.x = -body.velocity.x * body.restitution;
    }
    if (body.position.z - body.radius < -halfZ) {
        body.position.z = -halfZ + body.radius;
        body.velocity.z = -body.velocity.z * body.restitution;
    } else if (body.position.z + body.radius > halfZ) {
        body.position.z = halfZ - body.radius;
        body.velocity.z = -body.velocity.z * body.restitution;
    }
}

void PhysicsEngine::resolveBoxBounds(RigidBody& body, float halfX, float halfZ) {
    Mat3 R = Mat3::fromQuat(body.orientation);
    const float signs[2] = {-1.0f, 1.0f};

    for (float sx : signs) {
        for (float sy : signs) {
            for (float sz : signs) {
                Vec3 localCorner{sx * body.halfExtents.x, sy * body.halfExtents.y, sz * body.halfExtents.z};
                Vec3 worldCorner = body.position + (R * localCorner);

                if (worldCorner.y < 0.0f)
                    resolvePlaneContact(body, worldCorner, {0.0f, 1.0f, 0.0f}, -worldCorner.y);
                if (worldCorner.x < -halfX)
                    resolvePlaneContact(body, worldCorner, {1.0f, 0.0f, 0.0f}, -halfX - worldCorner.x);
                if (worldCorner.x > halfX)
                    resolvePlaneContact(body, worldCorner, {-1.0f, 0.0f, 0.0f}, worldCorner.x - halfX);
                if (worldCorner.z < -halfZ)
                    resolvePlaneContact(body, worldCorner, {0.0f, 0.0f, 1.0f}, -halfZ - worldCorner.z);
                if (worldCorner.z > halfZ)
                    resolvePlaneContact(body, worldCorner, {0.0f, 0.0f, -1.0f}, worldCorner.z - halfZ);
            }
        }
    }
}

void PhysicsEngine::resolveCollision(RigidBody& a, RigidBody& b) {
    if (a.invMass + b.invMass <= 0.0f) return;

    if (a.shape == ShapeType::Sphere && b.shape == ShapeType::Sphere) {
        collideSphereSphere(a, b);
    } else if (a.shape == ShapeType::Sphere && b.shape == ShapeType::Box) {
        collideSphereBox(a, b);
    } else if (a.shape == ShapeType::Box && b.shape == ShapeType::Sphere) {
        collideSphereBox(b, a);
    } else {
        collideBoxBox(a, b);
    }
}

RaycastHit PhysicsEngine::raycast(const Vec3& origin, const Vec3& dir, bool dynamicOnly) const {
    RaycastHit closest;
    closest.distance = std::numeric_limits<float>::max();

    for (int i = 0; i < static_cast<int>(bodies.size()); ++i) {
        const RigidBody& b = bodies[i];
        if (dynamicOnly && b.invMass <= 0.0f) continue;

        if (b.shape == ShapeType::Sphere) {
            Vec3 oc = origin - b.position;
            float bProj = dot(oc, dir);
            float c = dot(oc, oc) - b.radius * b.radius;
            float disc = bProj * bProj - c;
            if (disc >= 0.0f) {
                float t = -bProj - std::sqrt(disc);
                if (t >= 0.0f && t < closest.distance) {
                    closest.bodyIndex = i;
                    closest.distance = t;
                    closest.point = origin + dir * t;
                    closest.normal = (closest.point - b.position).normalized();
                }
            }
        } else {
            Mat3 R = Mat3::fromQuat(b.orientation);
            Mat3 RT = R.transposed();
            Vec3 localOrig = RT * (origin - b.position);
            Vec3 localDir  = RT * dir;

            float tMin = 0.0f;
            float tMax = std::numeric_limits<float>::max();
            Vec3 hitNormalLocal{0.0f, 1.0f, 0.0f};

            float origArr[3] = {localOrig.x, localOrig.y, localOrig.z};
            float dirArr[3]  = {localDir.x,  localDir.y,  localDir.z};
            float extArr[3]  = {b.halfExtents.x, b.halfExtents.y, b.halfExtents.z};

            bool missed = false;
            for (int axis = 0; axis < 3; ++axis) {
                if (std::abs(dirArr[axis]) < EPSILON) {
                    if (origArr[axis] < -extArr[axis] || origArr[axis] > extArr[axis]) {
                        missed = true;
                        break;
                    }
                } else {
                    float invD = 1.0f / dirArr[axis];
                    float t1 = (-extArr[axis] - origArr[axis]) * invD;
                    float t2 = ( extArr[axis] - origArr[axis]) * invD;
                    float sign = -1.0f;
                    if (t1 > t2) { std::swap(t1, t2); sign = 1.0f; }

                    if (t1 > tMin) {
                        tMin = t1;
                        hitNormalLocal = {0.0f, 0.0f, 0.0f};
                        if (axis == 0) hitNormalLocal.x = sign;
                        if (axis == 1) hitNormalLocal.y = sign;
                        if (axis == 2) hitNormalLocal.z = sign;
                    }
                    tMax = std::min(tMax, t2);
                    if (tMin > tMax) { missed = true; break; }
                }
            }

            if (!missed && tMin >= 0.0f && tMin < closest.distance) {
                closest.bodyIndex = i;
                closest.distance = tMin;
                closest.point = origin + dir * tMin;
                closest.normal = R * hitNormalLocal;
            }
        }
    }
    return closest;
}