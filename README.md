# PhysEngine3D — Custom C++17 3D Physics & RPG Engine Foundation

![C++17 Physics & Controller CI](https://github.com/RIshikumar09703/PhysEngine3D/actions/workflows/ci.yml/badge.svg)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)
![OpenGL](https://img.shields.io/badge/OpenGL-3.3%20Core-green.svg)
![Dependencies](https://img.shields.io/badge/Math%20Dependencies-Zero%20(No%20GLM)-orange.svg)

A custom, from-scratch 3D rigid-body physics engine, kinematic character controller, and OpenGL 3.3 debug sandbox written in C++17 with **zero external math or physics libraries**. Built to demonstrate low-level 3D linear algebra, collision detection, constraint solving, and gameplay locomotion architecture.

---

## Core Features

* **Custom 3D Math Library (`src/core/maths.hpp`):**
  * `Vec2`, `Vec3`, `Vec4` homogeneous coordinates, `Quat` (Hamilton product, axis-angle, vector rotation), column-major `Mat3` (transpose, basis extraction), and column-major `Mat4` (`perspective`, `lookAt`, `translate`, `scale`, `fromQuat`, and full $4 \times 4$ cofactor/adjugate `inverse()`).
* **Broadphase Spatial Partitioning (`src/core/Broadphase.h`):**
  * Tight world-space AABB projection for rotated OBBs ($\text{half}_i = \sum_j \vert{}R_{i,j}\vert{} h_j$) paired with a 3D Uniform Spatial Hash Grid (`SpatialHashGrid`) that deduplicates candidate pairs and culls non-overlapping checks prior to narrowphase.
* **3D Rigid Body Dynamics & Narrowphase (`src/core/PhysicsEngine.h`, `PhysicsEngine.cpp`):**
  * Fixed-timestep (`1/120s`) semi-implicit Euler integration with quaternion angular velocity updates.
  * World-space inertia tensor transformation ($I_{\text{world}}^{-1} = R \, I_{\text{local}}^{-1} \, R^T$) for realistic 3D off-center impact torque.
  * **Sphere–Sphere**, **Sphere–OBB** (local basis clamping), and **15-Axis OBB–OBB Separating Axis Theorem (SAT)** narrowphase solvers with Baumgarte positional stabilization and Coulomb tangential friction impulses.
  * 3D Raycasting (`PhysicsEngine::raycast`) supporting quadratic ray-sphere and Kay-Kajiya ray-OBB slab intersections.
* **Kinematic Capsule Character Controller (`src/core/CharacterController.h`, `CharacterController.cpp`):**
  * Upright capsule collider (`Segment AB + radius`) with camera-relative $XZ$ acceleration, jumping, iterative collide-and-slide wall depenetration, platform grounding, and dynamic crate pushing.
* **OpenGL 3.3 Sandbox & Debug Gizmos (`src/app/main.cpp`):**
  * Blinn-Phong directional lighting, procedural UV-spheres, world-space checkerboard shader with analytic contact shadows, and translucent perimeter walls.
  * Interactive 3D mouse raycast spring-damper grabbing (`Left Click + Drag`) that applies torque at the exact surface hit anchor, plus a toggleable `GL_LINES` debug batch renderer (`G`) for local XYZ basis axes, velocity vectors, and contact normals.

---

## Directory Structure

```text
PhysEngine3D/
├── .github/workflows/ci.yml       # Automated Linux & Windows unit test CI
├── src/
│   ├── core/                      # Headless C++17 math, physics & controller library
│   │   ├── maths.hpp
│   │   ├── rigidbody.h
│   │   ├── Broadphase.h
│   │   ├── PhysicsEngine.h
│   │   ├── PhysicsEngine.cpp
│   │   ├── CharacterController.h
│   │   └── CharacterController.cpp
│   └── app/                       # OpenGL 3.3 + GLFW 3.4 renderer & sandbox
│       └── main.cpp
└── tests/
    └── run_tests.cpp              # Unit tests for Math, Broadphase, Physics & Controller