// Small fixed-size vector and quaternion maths. Header-only, no heap, float only
// (the Cortex-M7 FPU is fast at single precision).
//
// Conventions: body frame FRD (x forward, y right, z down), world frame NED.
// Quat is Hamilton, stored w,x,y,z, and rotates body vectors into the world frame.
#pragma once

#include <cmath>
#include <cstdint>

namespace fc {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 9.80665f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kRadToDeg = 180.0f / kPi;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float sq(float v) { return v * v; }

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }

    float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    float norm() const { return std::sqrt(dot(*this)); }
    Vec3 normalized() const {
        const float n = norm();
        return n > 1e-12f ? *this / n : Vec3{};
    }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }

struct Euler {  // ZYX (yaw, pitch, roll) in radians
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
};

struct Quat {
    float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f;

    constexpr Quat() = default;
    constexpr Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    static Quat identity() { return {}; }

    static Quat from_axis_angle(const Vec3& axis, float angle) {
        const Vec3 a = axis.normalized();
        const float h = 0.5f * angle;
        const float s = std::sin(h);
        return {std::cos(h), a.x * s, a.y * s, a.z * s};
    }

    // Rotation vector (axis * angle) to quaternion; exact for any magnitude.
    static Quat from_rotation_vector(const Vec3& rv) {
        const float angle = rv.norm();
        if (angle < 1e-8f) {
            return Quat{1.0f, 0.5f * rv.x, 0.5f * rv.y, 0.5f * rv.z}.normalized();
        }
        return from_axis_angle(rv / angle, angle);
    }

    static Quat from_euler(const Euler& e) {
        const float cr = std::cos(0.5f * e.roll), sr = std::sin(0.5f * e.roll);
        const float cp = std::cos(0.5f * e.pitch), sp = std::sin(0.5f * e.pitch);
        const float cy = std::cos(0.5f * e.yaw), sy = std::sin(0.5f * e.yaw);
        return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
    }

    Euler to_euler() const {
        Euler e;
        e.roll = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
        e.pitch = std::asin(clampf(2.0f * (w * y - z * x), -1.0f, 1.0f));
        e.yaw = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
        return e;
    }

    Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z, w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x, w * o.z + x * o.y - y * o.x + z * o.w};
    }

    Quat conj() const { return {w, -x, -y, -z}; }
    float norm() const { return std::sqrt(w * w + x * x + y * y + z * z); }
    Quat normalized() const {
        const float n = norm();
        return n > 1e-12f ? Quat{w / n, x / n, y / n, z / n} : Quat{};
    }

    // Body -> world.
    Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = u.cross(v) * 2.0f;
        return v + t * w + u.cross(t);
    }
    // World -> body.
    Vec3 rotate_inv(const Vec3& v) const { return conj().rotate(v); }

    // Integrate body rate omega (rad/s) over dt, exactly for constant omega.
    Quat integrate(const Vec3& omega, float dt) const {
        return ((*this) * from_rotation_vector(omega * dt)).normalized();
    }

    // Smallest rotation angle between two attitudes, radians in [0, pi].
    float angle_to(const Quat& o) const {
        const Quat d = conj() * o;
        const float c = std::fabs(d.w) > 1.0f ? 1.0f : std::fabs(d.w);
        return 2.0f * std::acos(c);
    }
};

}  // namespace fc
