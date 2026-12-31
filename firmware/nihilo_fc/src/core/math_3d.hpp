#pragma once
// ==============================================================================
// NIHILO-1 — Embedded 3D Spatial Math & Biquad Digital Filters (Pure C++17)
// Zero dynamic allocation, NaN/Inf-safe, suitable for 200 Hz ESP32-S3 Core 1.
// ==============================================================================

#include "types.hpp"
#include <math.h>

namespace nihilo {

constexpr float kPi      = 3.14159265358979323846f;
constexpr float kDeg2Rad = 0.01745329251994329577f;
constexpr float kRad2Deg = 57.2957795130823208768f;
constexpr float kG0      = 9.80665f;

inline bool is_finite_f(float v) {
    return isfinite(v) != 0;
}

inline float clampf(float v, float lo, float hi) {
    if (!is_finite_f(v)) return 0.5f * (lo + hi);
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline Vec3 v_add(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 v_sub(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 v_scale(const Vec3& a, float s) {
    return {a.x * s, a.y * s, a.z * s};
}

inline float v_dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 v_cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline float v_norm(const Vec3& a) {
    return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
}

inline Quat q_norm(const Quat& q) {
    float n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!is_finite_f(n2) || n2 < 1e-12f) return {1.0f, 0.0f, 0.0f, 0.0f};
    float inv = 1.0f / sqrtf(n2);
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

inline Quat q_conj(const Quat& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

inline Quat q_mul(const Quat& a, const Quat& b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

inline Vec3 q_rot(const Quat& q, const Vec3& v) {
    float tx = 2.0f * (q.y * v.z - q.z * v.y);
    float ty = 2.0f * (q.z * v.x - q.x * v.z);
    float tz = 2.0f * (q.x * v.y - q.y * v.x);
    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx)
    };
}

inline Vec3 q_inv_rot(const Quat& q, const Vec3& v) {
    return q_rot(q_conj(q), v);
}

inline Quat q_from_axis_angle(const Vec3& axis, float ang_rad) {
    float n = v_norm(axis);
    if (n < 1e-8f) return {1.0f, 0.0f, 0.0f, 0.0f};
    float half = 0.5f * ang_rad;
    float s = sinf(half) / n;
    return q_norm({cosf(half), axis.x * s, axis.y * s, axis.z * s});
}

// ==============================================================================
// 2ND-ORDER DIRECT-FORM-II TRANSPOSED BIQUAD FILTER (LPF / NOTCH)
// Crucial for rejecting solid-motor structural vibration on gyro/accel signals.
// ==============================================================================
class BiquadFilter {
public:
    void configure_lpf(float sample_hz, float cutoff_hz, float q_factor = 0.70710678f) {
        if (cutoff_hz <= 0.0f || cutoff_hz >= 0.48f * sample_hz) {
            bypass_ = true;
            reset(0.0f);
            return;
        }
        bypass_ = false;
        float w0 = 2.0f * kPi * cutoff_hz / sample_hz;
        float cw = cosf(w0);
        float sw = sinf(w0);
        float alpha = sw / (2.0f * fmaxf(0.1f, q_factor));
        float a0 = 1.0f + alpha;
        b0_ = ((1.0f - cw) * 0.5f) / a0;
        b1_ = (1.0f - cw) / a0;
        b2_ = b0_;
        a1_ = (-2.0f * cw) / a0;
        a2_ = (1.0f - alpha) / a0;
        reset(0.0f);
    }

    void configure_notch(float sample_hz, float center_hz, float q_factor = 4.0f) {
        if (center_hz <= 0.0f || center_hz >= 0.48f * sample_hz) {
            bypass_ = true;
            reset(0.0f);
            return;
        }
        bypass_ = false;
        float w0 = 2.0f * kPi * center_hz / sample_hz;
        float cw = cosf(w0);
        float sw = sinf(w0);
        float alpha = sw / (2.0f * fmaxf(0.5f, q_factor));
        float a0 = 1.0f + alpha;
        b0_ = 1.0f / a0;
        b1_ = (-2.0f * cw) / a0;
        b2_ = 1.0f / a0;
        a1_ = (-2.0f * cw) / a0;
        a2_ = (1.0f - alpha) / a0;
        reset(0.0f);
    }

    void reset(float val = 0.0f) {
        z1_ = val * (1.0f - b0_);
        z2_ = val * (b2_ - a2_);
    }

    float step(float x) {
        if (!is_finite_f(x)) return 0.0f;
        if (bypass_) return x;
        float y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }

private:
    bool  bypass_ = true;
    float b0_ = 1.0f, b1_ = 0.0f, b2_ = 0.0f;
    float a1_ = 0.0f, a2_ = 0.0f;
    float z1_ = 0.0f, z2_ = 0.0f;
};

struct BiquadVec3 {
    BiquadFilter x, y, z;
    void configure_lpf(float fs, float fc, float q = 0.70710678f) {
        x.configure_lpf(fs, fc, q);
        y.configure_lpf(fs, fc, q);
        z.configure_lpf(fs, fc, q);
    }
    void configure_notch(float fs, float fc, float q = 4.0f) {
        x.configure_notch(fs, fc, q);
        y.configure_notch(fs, fc, q);
        z.configure_notch(fs, fc, q);
    }
    void reset(const Vec3& v = {0.0f, 0.0f, 0.0f}) {
        x.reset(v.x); y.reset(v.y); z.reset(v.z);
    }
    Vec3 step(const Vec3& v) {
        return {x.step(v.x), y.step(v.y), z.step(v.z)};
    }
};

} // namespace nihilo
