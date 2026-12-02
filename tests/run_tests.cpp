#include <iostream>
#include <cmath>
#include <string>
#include <vector>
#include "maths.hpp"
#include "rigidbody.h"
#include "Broadphase.h"
#include "PhysicsEngine.h"
#include "CharacterController.h"
#include "ecs.hpp"

using namespace PhysMath;

namespace {
int g_passed = 0;
int g_failed = 0;

void check(bool cond, const std::string& name, const char* file, int line) {
    if (cond) {
        ++g_passed;
    } else {
        ++g_failed;
        std::cerr << "[FAIL] " << name << " (" << file << ":" << line << ")\n";
    }
}

bool approx(float a, float b, float eps = 1e-3f) {
    return std::abs(a - b) <= eps;
}

bool approxVec3(const Vec3& a, const Vec3& b, float eps = 1e-3f) {
    return approx(a.x, b.x, eps) && approx(a.y, b.y, eps) && approx(a.z, b.z, eps);
}
} // namespace

#define EXPECT_TRUE(expr) check((expr), #expr, __FILE__, __LINE__)
#define EXPECT_APPROX(a, b, eps) check(approx((a), (b), (eps)), #a " ~= " #b, __FILE__, __LINE__)
#define EXPECT_VEC3(a, b, eps) check(approxVec3((a), (b), (eps)), #a " ~= " #b, __FILE__, __LINE__)

void testMath() {
    std::cout << "--- Running Math Tests ---\n";

    // Quaternion 90-deg rotation around Y: (1, 0, 0) -> (0, 0, -1)
    Quat qY = Quat::fromAxisAngle({0.0f, 1.0f, 0.0f}, PI * 0.5f);
    Vec3 rotated = qY.rotate({1.0f, 0.0f, 0.0f});
    EXPECT_VEC3(rotated, Vec3(0.0f, 0.0f, -1.0f), 1e-4f);

    // Mat3::fromQuat orthogonality: R * R^T == I
    Quat qArbitrary = Quat::fromAxisAngle({1.0f, 2.0f, -0.5f}, 1.1f);
    Mat3 R = Mat3::fromQuat(qArbitrary);
    Mat3 I3 = R * R.transposed();
    EXPECT_VEC3(I3.col(0), Vec3(1.0f, 0.0f, 0.0f), 1e-4f);
    EXPECT_VEC3(I3.col(1), Vec3(0.0f, 1.0f, 0.0f), 1e-4f);
    EXPECT_VEC3(I3.col(2), Vec3(0.0f, 0.0f, 1.0f), 1e-4f);

    // Mat4::inverse() verification: (P * V) * (P * V)^-1 * p == p
    Mat4 proj = Mat4::perspective(radians(60.0f), 16.0f / 9.0f, 0.1f, 100.0f);
    Mat4 view = Mat4::lookAt({3.0f, 5.0f, 10.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 0.0f});
    Mat4 vp = proj * view;
    Mat4 invVP = vp.inverse();

    Vec4 clip = vp * Vec4(1.5f, 2.0f, -1.25f, 1.0f);
    Vec4 unproj = invVP * clip;
    Vec3 recovered = unproj.xyz() / unproj.w;
    EXPECT_VEC3(recovered, Vec3(1.5f, 2.0f, -1.25f), 1e-3f);
}

void testPhysics() {
    std::cout << "--- Running Physics & Broadphase Tests ---\n";

    // Broadphase spatial hash culling: 3 distant bodies -> 0 candidate pairs
    {
        PhysicsEngine world;
        world.addBody(RigidBody::createSphere({-4.5f, 1.0f, -4.5f}, {0.0f, 0.0f, 0.0f}, 0.5f, 1.0f));
        world.addBody(RigidBody::createSphere({ 0.0f, 1.0f,  0.0f}, {0.0f, 0.0f, 0.0f}, 0.5f, 1.0f));
        world.addBody(RigidBody::createSphere({ 4.5f, 1.0f,  4.5f}, {0.0f, 0.0f, 0.0f}, 0.5f, 1.0f));
        world.step(1.0f / 120.0f);
        EXPECT_TRUE(world.getLastCandidatePairCount() == 0);
    }

    // Free-fall kinematics under g = -9.81 m/s^2 for 0.5s: dy = 0.5 * g * t^2
    {
        PhysicsEngine world;
        world.addBody(RigidBody::createSphere({0.0f, 10.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.5f, 1.0f));
        const float dt = 1.0f / 120.0f;
        for (int i = 0; i < 60; ++i) world.step(dt);
        float expectedY = 10.0f + 0.5f * (-9.81f) * (0.5f * 0.5f);
        EXPECT_APPROX(world.getBody(0).position.y, expectedY, 0.06f);
    }

    // Head-on elastic sphere collision momentum exchange
    {
        PhysicsEngine world;
        world.addBody(RigidBody::createSphere({-0.45f, 2.0f, 0.0f}, { 4.0f, 0.0f, 0.0f}, 0.5f, 1.0f, 1.0f));
        world.addBody(RigidBody::createSphere({ 0.45f, 2.0f, 0.0f}, {-4.0f, 0.0f, 0.0f}, 0.5f, 1.0f, 1.0f));
        world.step(1.0f / 120.0f);
        EXPECT_TRUE(world.getBody(0).velocity.x < 0.0f);
        EXPECT_TRUE(world.getBody(1).velocity.x > 0.0f);
    }

    // OBB-OBB SAT & Raycast picking
    {
        PhysicsEngine world;
        RigidBody box = RigidBody::createBox({0.0f, 0.5f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.5f, 0.5f, 0.5f}, 1.0f);
        box.orientation = Quat::fromAxisAngle({0.0f, 1.0f, 0.0f}, radians(45.0f));
        world.addBody(box);

        RaycastHit hit = world.raycast({0.0f, 0.5f, 5.0f}, {0.0f, 0.0f, -1.0f}, true);
        EXPECT_TRUE(hit.bodyIndex == 0);
        EXPECT_APPROX(hit.point.z, 0.7071f, 0.02f);

        RaycastHit miss = world.raycast({3.0f, 0.5f, 5.0f}, {0.0f, 0.0f, -1.0f}, true);
        EXPECT_TRUE(miss.bodyIndex == -1);
    }
}

void testCharacterController() {
    std::cout << "--- Running CharacterController Tests ---\n";

    // Ground landing, jump impulse, and wall sliding
    {
        PhysicsEngine world;
        //world.addBody(RigidBody::createBox({0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {2.0f, 1.0f, 0.5f}, 0.0f));
        world.addBody(RigidBody::createBox({0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {10.0f, 1.0f, 0.5f}, 0.0f));

        CharacterController player;
        player.position = {0.0f, 0.5f, 2.0f};

        const float dt = 1.0f / 120.0f;
        for (int i = 0; i < 60; ++i) {
            player.update(dt, {0.0f, 0.0f, 0.0f}, false, world);
        }
        EXPECT_APPROX(player.position.y, 0.0f, 1e-3f);
        EXPECT_TRUE(player.isGrounded);

        player.update(dt, {0.0f, 0.0f, 0.0f}, true, world);
        EXPECT_TRUE(!player.isGrounded);
        EXPECT_TRUE(player.position.y > 0.0f);

        for (int i = 0; i < 120; ++i) {
            player.update(dt, {0.0f, 0.0f, 0.0f}, false, world);
        }
        float startX = player.position.x;
        Vec3 diagWish = Vec3(1.0f, 0.0f, -1.0f).normalized();
        for (int i = 0; i < 90; ++i) {
            player.update(dt, diagWish, false, world);
        }
        EXPECT_TRUE(player.position.x > startX + 1.0f);
        EXPECT_TRUE(player.position.z >= 0.5f + player.radius - 0.02f);
    }

    // Dynamic crate pushing
    {
        PhysicsEngine world;
        world.addBody(RigidBody::createBox({0.0f, 0.4f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.4f, 0.4f, 0.4f}, 1.0f));

        CharacterController player;
        player.position = {0.0f, 0.0f, 1.0f};
        const float dt = 1.0f / 120.0f;
        for (int i = 0; i < 60; ++i) {
            player.update(dt, {0.0f, 0.0f, -1.0f}, false, world);
            world.step(dt);
        }
        EXPECT_TRUE(world.getBody(0).position.z < -0.1f);
    }
}

void testECS() {
    std::cout << "--- Running Sparse-Set ECS Tests ---\n";
    using namespace ECS;

    Registry reg;

    // 1. Entity creation & generational recycling
    EntityID e1 = reg.create();
    EntityID e2 = reg.create();
    EXPECT_TRUE(reg.isAlive(e1));
    EXPECT_TRUE(reg.isAlive(e2));
    EXPECT_TRUE(reg.aliveCount() == 2);

    reg.add<Transform>(e1, Transform{{1.0f, 2.0f, 3.0f}});
    reg.add<Health>(e1, Health{80.0f, 100.0f, 0.0f});
    reg.add<Transform>(e2, Transform{{4.0f, 5.0f, 6.0f}});

    // Destroy e1 -> stale handle must report dead, recycled slot gets bumped generation
    reg.destroy(e1);
    EXPECT_TRUE(!reg.isAlive(e1));
    EXPECT_TRUE(!reg.has<Transform>(e1));
    EXPECT_TRUE(reg.aliveCount() == 1);

    EntityID e3 = reg.create();
    EXPECT_TRUE(e3.index == e1.index);
    EXPECT_TRUE(e3.generation == e1.generation + 1u);
    EXPECT_TRUE(e3 != e1);
    EXPECT_TRUE(reg.isAlive(e3));
    EXPECT_TRUE(!reg.has<Transform>(e3)); // Old components were stripped on destroy

    // 2. Swap-and-pop dense packing & multi-component view iteration
    reg.add<Transform>(e3, Transform{{10.0f, 0.0f, 0.0f}});
    reg.add<Health>(e3, Health{50.0f, 100.0f, 0.0f});
    reg.add<CombatStats>(e3, CombatStats{30.0f, 8.0f, 1.5f, 0.5f, 0.0f});

    // e2 only has Transform (no Health), so each<Transform, Health> should visit only e3
    int visited = 0;
    reg.each<Transform, Health>([&](EntityID id, Transform& tr, Health& hp) {
        ++visited;
        EXPECT_TRUE(id == e3);
        tr.position.x += 5.0f;
        hp.current -= 10.0f;
    });

    EXPECT_TRUE(visited == 1);
    EXPECT_APPROX(reg.get<Transform>(e3).position.x, 15.0f, 1e-5f);
    EXPECT_APPROX(reg.get<Health>(e3).current, 40.0f, 1e-5f);

    // 3. Explicit component removal
    reg.remove<Health>(e3);
    EXPECT_TRUE(!reg.has<Health>(e3));
    EXPECT_TRUE(reg.count<Health>() == 0);
}

int main() {
    testMath();
    testPhysics();
    testCharacterController();
    testECS();

    std::cout << "\n========================================\n";
    std::cout << "Tests Passed: " << g_passed << " | Failed: " << g_failed << "\n";
    std::cout << "========================================\n";
    return (g_failed == 0) ? 0 : 1;
}
