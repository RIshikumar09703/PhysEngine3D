#pragma once
#include <cmath>
#include <cstring>

namespace PhysMath {
constexpr float PI = 3.14159265358979323846f;
constexpr float EPSILON = 1e-6f;

inline float radians(float deg) { return deg * (PI / 180.0f); }

// ============================================================================
// Vec2 (2D Physics)
// ============================================================================
struct Vec2 {
    float x = 0.0f, y = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(float x, float y) : x(x), y(y) {}

    Vec2 operator+(const Vec2& r) const { return {x + r.x, y + r.y}; }
    Vec2 operator-(const Vec2& r) const { return {x - r.x, y - r.y}; }
    Vec2 operator-() const { return {-x, -y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    Vec2 operator/(float s) const { return {x / s, y / s}; }

    Vec2& operator+=(const Vec2& r) { x += r.x; y += r.y; return *this; }
    Vec2& operator-=(const Vec2& r) { x -= r.x; y -= r.y; return *this; }
    Vec2& operator*=(float s) { x *= s; y *= s; return *this; }

    float lengthSq() const { return x * x + y * y; }
    float length() const { return std::sqrt(lengthSq()); }

    Vec2 normalized() const {
        float len = length();
        return (len > EPSILON) ? (*this / len) : Vec2{0.0f, 0.0f};
    }

    // 2D perpendicular (90 deg counter-clockwise) — essential for 2D torque/impulses
    Vec2 perp() const { return {-y, x}; }
};

inline Vec2 operator*(float s, const Vec2& v) { return v * s; }
inline float dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
// 2D scalar cross product (z-component of 3D cross product)
inline float cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }

// ============================================================================
// Vec3 (3D Physics)
// ============================================================================
struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float s) : x(s), y(s), z(s) {}
    constexpr Vec3(float x, float y, float z) : x(x), y(y), z(z) {}

    Vec3 operator+(const Vec3& r) const { return {x + r.x, y + r.y, z + r.z}; }
    Vec3 operator-(const Vec3& r) const { return {x - r.x, y - r.y, z - r.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }

    Vec3& operator+=(const Vec3& r) { x += r.x; y += r.y; z += r.z; return *this; }
    Vec3& operator-=(const Vec3& r) { x -= r.x; y -= r.y; z -= r.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }

    float lengthSq() const { return x * x + y * y + z * z; }
    float length() const { return std::sqrt(lengthSq()); }

    Vec3 normalized() const {
        float len = length();
        return (len > EPSILON) ? (*this / len) : Vec3{0.0f, 0.0f, 0.0f};
    }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;

    constexpr Vec4() = default;
    constexpr Vec4(float x, float y, float z, float w) : x(x), y(y), z(z), w(w) {}
    constexpr Vec4(const Vec3& v, float w) : x(v.x), y(v.y), z(v.z), w(w) {}

    Vec3 xyz() const { return {x, y, z}; }
};

// ============================================================================
// Quat (3D Orientation without Gimbal Lock)
// ============================================================================
struct Quat {
    float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f;

    constexpr Quat() = default;
    constexpr Quat(float w, float x, float y, float z) : w(w), x(x), y(y), z(z) {}

    // Hamilton product
    Quat operator*(const Quat& q) const {
        return {
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w
        };
    }

    Quat operator+(const Quat& q) const { return {w + q.w, x + q.x, y + q.y, z + q.z}; }
    Quat operator*(float s) const { return {w * s, x * s, y * s, z * s}; }

    Quat normalized() const {
        float len = std::sqrt(w * w + x * x + y * y + z * z);
        if (len <= EPSILON) return {1.0f, 0.0f, 0.0f, 0.0f};
        float inv = 1.0f / len;
        return {w * inv, x * inv, y * inv, z * inv};
    }

    // Rotate a 3D vector by this unit quaternion: v' = v + 2*w*(u x v) + 2*(u x (u x v))
    Vec3 rotate(const Vec3& v) const {
        Vec3 u{x, y, z};
        Vec3 uv = cross(u, v);
        Vec3 uuv = cross(u, uv);
        return v + ((uv * w) + uuv) * 2.0f;
    }

    static Quat fromAxisAngle(const Vec3& axis, float angleRad) {
        Vec3 a = axis.normalized();
        float half = angleRad * 0.5f;
        float s = std::sin(half);
        return {std::cos(half), a.x * s, a.y * s, a.z * s};
    }
};

 // ============================================================================
// Mat3 (3x3 Matrix for 3D Basis Rotations & Inertia Tensors)
// Column-major: m[col * 3 + row]
// ============================================================================
struct Mat3 {
    float m[9] = {0.0f};

    static Mat3 identity() {
        Mat3 res;
        res.m[0] = res.m[4] = res.m[8] = 1.0f;
        return res;
    }

    static Mat3 diagonal(float x, float y, float z) {
        Mat3 res;
        res.m[0] = x;
        res.m[4] = y;
        res.m[8] = z;
        return res;
    }

    static Mat3 fromQuat(const Quat& q) {
        Mat3 res;
        float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
        float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
        float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

        // Column 0 (Local X axis in world space)
        res.m[0] = 1.0f - 2.0f * (yy + zz);
        res.m[1] = 2.0f * (xy + wz);
        res.m[2] = 2.0f * (xz - wy);

        // Column 1 (Local Y axis in world space)
        res.m[3] = 2.0f * (xy - wz);
        res.m[4] = 1.0f - 2.0f * (xx + zz);
        res.m[5] = 2.0f * (yz + wx);

        // Column 2 (Local Z axis in world space)
        res.m[6] = 2.0f * (xz + wy);
        res.m[7] = 2.0f * (yz - wx);
        res.m[8] = 1.0f - 2.0f * (xx + yy);
        return res;
    }

    Vec3 col(int c) const {
        return {m[c * 3 + 0], m[c * 3 + 1], m[c * 3 + 2]};
    }

    Mat3 transposed() const {
        Mat3 res;
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r)
                res.m[c * 3 + r] = m[r * 3 + c];
        return res;
    }

    Vec3 operator*(const Vec3& v) const {
        return {
            m[0] * v.x + m[3] * v.y + m[6] * v.z,
            m[1] * v.x + m[4] * v.y + m[7] * v.z,
            m[2] * v.x + m[5] * v.y + m[8] * v.z
        };
    }

    Mat3 operator*(const Mat3& r) const {
        Mat3 res;
        for (int c = 0; c < 3; ++c) {
            for (int row = 0; row < 3; ++row) {
                res.m[c * 3 + row] =
                    m[0 * 3 + row] * r.m[c * 3 + 0] +
                    m[1 * 3 + row] * r.m[c * 3 + 1] +
                    m[2 * 3 + row] * r.m[c * 3 + 2];
            }
        }
        return res;
    }
};

// ============================================================================
// Mat4 (Column-Major 4x4 Matrix — matches OpenGL memory layout directly)
// Element access: m[col * 4 + row]
// ============================================================================
struct Mat4 {
    float m[16] = {0.0f};

    static Mat4 identity() {
        Mat4 res;
        res.m[0] = res.m[5] = res.m[10] = res.m[15] = 1.0f;
        return res;
    }

    const float* data() const { return m; }

    Mat4 operator*(const Mat4& r) const {
        Mat4 res;
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row < 4; ++row) {
                res.m[col * 4 + row] =
                    m[0 * 4 + row] * r.m[col * 4 + 0] +
                    m[1 * 4 + row] * r.m[col * 4 + 1] +
                    m[2 * 4 + row] * r.m[col * 4 + 2] +
                    m[3 * 4 + row] * r.m[col * 4 + 3];
            }
        }
        return res;
    }

    static Mat4 translate(const Vec3& t) {
        Mat4 res = identity();
        res.m[12] = t.x;
        res.m[13] = t.y;
        res.m[14] = t.z;
        return res;
    }

    static Mat4 scale(const Vec3& s) {
        Mat4 res;
        res.m[0]  = s.x;
        res.m[5]  = s.y;
        res.m[10] = s.z;
        res.m[15] = 1.0f;
        return res;
    }

    static Mat4 fromQuat(const Quat& q) {
        Mat4 res = identity();
        float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
        float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
        float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

        res.m[0] = 1.0f - 2.0f * (yy + zz);
        res.m[1] = 2.0f * (xy + wz);
        res.m[2] = 2.0f * (xz - wy);

        res.m[4] = 2.0f * (xy - wz);
        res.m[5] = 1.0f - 2.0f * (xx + zz);
        res.m[6] = 2.0f * (yz + wx);

        res.m[8]  = 2.0f * (xz + wy);
        res.m[9]  = 2.0f * (yz - wx);
        res.m[10] = 1.0f - 2.0f * (xx + yy);
        return res;
    }

    static Mat4 ortho(float left, float right, float bottom, float top, float nearZ, float farZ) {
        Mat4 res;
        res.m[0]  = 2.0f / (right - left);
        res.m[5]  = 2.0f / (top - bottom);
        res.m[10] = -2.0f / (farZ - nearZ);
        res.m[12] = -(right + left) / (right - left);
        res.m[13] = -(top + bottom) / (top - bottom);
        res.m[14] = -(farZ + nearZ) / (farZ - nearZ);
        res.m[15] = 1.0f;
        return res;
    }

    static Mat4 perspective(float fovRad, float aspect, float nearZ, float farZ) {
        Mat4 res;
        float tanHalf = std::tan(fovRad * 0.5f);
        res.m[0]  = 1.0f / (aspect * tanHalf);
        res.m[5]  = 1.0f / tanHalf;
        res.m[10] = -(farZ + nearZ) / (farZ - nearZ);
        res.m[11] = -1.0f;
        res.m[14] = -(2.0f * farZ * nearZ) / (farZ - nearZ);
        return res;
    }

    static Mat4 lookAt(const Vec3& eye, const Vec3& target, const Vec3& up) {
        Vec3 f = (target - eye).normalized();
        Vec3 r = cross(f, up).normalized();
        Vec3 u = cross(r, f);

        Mat4 res = identity();
        res.m[0] = r.x;  res.m[4] = r.y;  res.m[8]  = r.z;
        res.m[1] = u.x;  res.m[5] = u.y;  res.m[9]  = u.z;
        res.m[2] = -f.x; res.m[6] = -f.y; res.m[10] = -f.z;

        res.m[12] = -dot(r, eye);
        res.m[13] = -dot(u, eye);
        res.m[14] =  dot(f, eye);
        return res;
    }

    Vec4 operator*(const Vec4& v) const {
        return {
            m[0] * v.x + m[4] * v.y + m[8]  * v.z + m[12] * v.w,
            m[1] * v.x + m[5] * v.y + m[9]  * v.z + m[13] * v.w,
            m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14] * v.w,
            m[3] * v.x + m[7] * v.y + m[11] * v.z + m[15] * v.w
        };
    }

    Mat4 inverse() const {
        float inv[16];

        inv[0] = m[5]  * m[10] * m[15] - m[5]  * m[11] * m[14] - m[9]  * m[6]  * m[15] +
                 m[9]  * m[7]  * m[14] + m[13] * m[6]  * m[11] - m[13] * m[7]  * m[10];

        inv[4] = -m[4]  * m[10] * m[15] + m[4]  * m[11] * m[14] + m[8]  * m[6]  * m[15] -
                  m[8]  * m[7]  * m[14] - m[12] * m[6]  * m[11] + m[12] * m[7]  * m[10];

        inv[8] = m[4]  * m[9] * m[15] - m[4]  * m[11] * m[13] - m[8]  * m[5] * m[15] +
                 m[8]  * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];

        inv[12] = -m[4]  * m[9] * m[14] + m[4]  * m[10] * m[13] + m[8]  * m[5] * m[14] -
                   m[8]  * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];

        inv[1] = -m[1]  * m[10] * m[15] + m[1]  * m[11] * m[14] + m[9]  * m[2] * m[15] -
                  m[9]  * m[3]  * m[14] - m[13] * m[2]  * m[11] + m[13] * m[3] * m[10];

        inv[5] = m[0]  * m[10] * m[15] - m[0]  * m[11] * m[14] - m[8]  * m[2] * m[15] +
                 m[8]  * m[3]  * m[14] + m[12] * m[2]  * m[11] - m[12] * m[3] * m[10];

        inv[9] = -m[0]  * m[9] * m[15] + m[0]  * m[11] * m[13] + m[8]  * m[1] * m[15] -
                  m[8]  * m[3] * m[13] - m[12] * m[1]  * m[11] + m[12] * m[3] * m[9];

        inv[13] = m[0]  * m[9] * m[14] - m[0]  * m[10] * m[13] - m[8]  * m[1] * m[14] +
                  m[8]  * m[2] * m[13] + m[12] * m[1]  * m[10] - m[12] * m[2] * m[9];

        inv[2] = m[1]  * m[6] * m[15] - m[1]  * m[7] * m[14] - m[5]  * m[2] * m[15] +
                 m[5]  * m[3] * m[14] + m[13] * m[2] * m[7]  - m[13] * m[3] * m[6];

        inv[6] = -m[0]  * m[6] * m[15] + m[0]  * m[7] * m[14] + m[4]  * m[2] * m[15] -
                  m[4]  * m[3] * m[14] - m[12] * m[2] * m[7]  + m[12] * m[3] * m[6];

        inv[10] = m[0]  * m[5] * m[15] - m[0]  * m[7] * m[13] - m[4]  * m[1] * m[15] +
                  m[4]  * m[3] * m[13] + m[12] * m[1] * m[7]  - m[12] * m[3] * m[5];

        inv[14] = -m[0]  * m[5] * m[14] + m[0]  * m[6] * m[13] + m[4]  * m[1] * m[14] -
                   m[4]  * m[2] * m[13] - m[12] * m[1] * m[6]  + m[12] * m[2] * m[5];

        inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] -
                  m[5] * m[3] * m[10] - m[9] * m[2] * m[7]  + m[9] * m[3] * m[6];

        inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] +
                 m[4] * m[3] * m[10] + m[8] * m[2] * m[7]  - m[8] * m[3] * m[6];

        inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] -
                   m[4] * m[3] * m[9]  - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];

        inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] +
                  m[4] * m[2] * m[9]  + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];

        float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
        if (std::abs(det) <= EPSILON) return identity();

        float invDet = 1.0f / det;
        Mat4 res;
        for (int i = 0; i < 16; ++i) res.m[i] = inv[i] * invDet;
        return res;
    }
};

} // namespace PhysMath