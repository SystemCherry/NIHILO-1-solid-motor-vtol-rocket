#pragma once
// ==============================================================================
// NIHILO-1 / VESPER TVC v6.2 — Exact Closed-Form IK & Forward Kinematics
// Matches cad/vesper_tvc_v6_2/ & sim/build_vesper_tvc_v6_2_cad.py 1:1.
// ==============================================================================

#include "types.hpp"
#include "math_3d.hpp"
#include "params.hpp"

namespace nihilo {

struct VesperIKResult {
    float tvc_p_clamped_deg;
    float tvc_y_clamped_deg;
    float horn1_delta_deg;
    float horn2_delta_deg;
    float heim_max_deg;
    float jaw_horn_deg;
    int16_t pwm_tvc_p_us;
    int16_t pwm_tvc_y_us;
    int16_t pwm_jaw1_us;
    int16_t pwm_jaw2_us;
    int16_t pwm_flap_px_us;
    int16_t pwm_flap_py_us;
    int16_t pwm_flap_nx_us;
    int16_t pwm_flap_ny_us;
};

inline Vec3 cardan_transform_pt(const Vec3& pt, float pitch_deg, float yaw_deg) {
    // Exact 2-DOF Cardan U-joint transform: Ry(-pitch) then Rx(yaw)
    float pr = pitch_deg * kDeg2Rad;
    float yr = yaw_deg * kDeg2Rad;
    float cp = cosf(pr), sp = sinf(pr);
    float cy = cosf(yr), sy = sinf(yr);
    float x1 = pt.x * cp - pt.z * sp;
    float y1 = pt.y;
    float z1 = pt.x * sp + pt.z * cp;
    return {x1, y1 * cy - z1 * sy, y1 * sy + z1 * cy};
}

inline float solve_fixed_heim_channel(const FlightParams& p, const Vec3& lug_local,
                                      float az_deg, float pitch_deg, float yaw_deg,
                                      float* out_heim_deg) {
    Vec3 pc_w = cardan_transform_pt(lug_local, pitch_deg, yaw_deg);
    float az = -az_deg * kDeg2Rad;
    float ca = cosf(az), sa = sinf(az);
    float uc = pc_w.x * ca - pc_w.y * sa;
    float vc = pc_w.x * sa + pc_w.y * ca;
    float zc = pc_w.z;

    float sin_h = clampf(fabsf(vc) / fmaxf(1.0f, p.v62_rod_len_mm), 0.0f, 0.99f);
    if (out_heim_deg) *out_heim_deg = asinf(sin_h) * kRad2Deg;
    float l_proj = sqrtf(fmaxf(1.0f, p.v62_rod_len_mm * p.v62_rod_len_mm - vc * vc));

    float du = uc - p.v62_u_shaft_mm;
    float dz = zc - p.v62_shaft_z_mm;
    float d  = hypotf(du, dz);
    float cval = clampf((p.v62_horn_r_mm * p.v62_horn_r_mm - l_proj * l_proj + d * d) /
                        fmaxf(1e-4f, 2.0f * p.v62_horn_r_mm * d), -1.0f, 1.0f);
    float base  = atan2f(dz, du);
    float delta = acosf(cval);

    float best_delta = 0.0f;
    float best_abs   = 1e9f;
    for (int s = -1; s <= 1; s += 2) {
        float th = (base + static_cast<float>(s) * delta) * kRad2Deg;
        float diff = fmodf(th - p.v62_horn_th0_deg + 540.0f, 360.0f) - 180.0f;
        if (fabsf(diff) < best_abs) {
            best_abs = fabsf(diff);
            best_delta = diff;
        }
    }
    return best_delta;
}

inline float solve_throttle_jaw_horn_deg(const FlightParams& p, float thr_01) {
    float jaw_deg = p.th_close_deg - clampf(thr_01, 0.0f, 1.0f) * (p.th_close_deg - p.th_open_deg);
    float jr = jaw_deg * kDeg2Rad;
    float cj = cosf(jr), sj = sinf(jr);
    float px = p.th_hinge_x_mm + (p.th_pin_dx_mm * cj + p.th_pin_dz_mm * sj);
    float pz = p.th_hinge_z_mm + (-p.th_pin_dx_mm * sj + p.th_pin_dz_mm * cj);
    float dx = px - p.th_shaft_x_mm;
    float dz = pz - p.th_shaft_z_mm;
    float d  = hypotf(dx, dz);
    float cv = clampf((p.th_horn_r_mm * p.th_horn_r_mm + d * d - p.th_rod_len_mm * p.th_rod_len_mm) /
                      fmaxf(1e-4f, 2.0f * p.th_horn_r_mm * d), -1.0f, 1.0f);
    return (atan2f(dz, dx) + acosf(cv)) * kRad2Deg;
}

inline int16_t clamp_pwm(float us, int16_t lo, int16_t hi) {
    int32_t v = static_cast<int32_t>(lroundf(clampf(us, static_cast<float>(lo), static_cast<float>(hi))));
    return static_cast<int16_t>(v);
}

inline VesperIKResult solve_vesper_v62_all(const FlightParams& p,
                                           float tvc_p_deg, float tvc_y_deg,
                                           float thr_01,
                                           float flap_x_deg, float flap_y_deg, float flap_roll_deg) {
    VesperIKResult out{};
    // Circular 8.0 deg Cardan gimbal cone clamp
    float mag = hypotf(tvc_p_deg, tvc_y_deg);
    if (mag > p.tvc_max_deg && mag > 1e-6f) {
        tvc_p_deg *= p.tvc_max_deg / mag;
        tvc_y_deg *= p.tvc_max_deg / mag;
    }
    out.tvc_p_clamped_deg = tvc_p_deg;
    out.tvc_y_clamped_deg = tvc_y_deg;

    // Inverted bay (Rx 180 deg) Newton's 3rd law sign map
    float p_cad = -tvc_p_deg;
    float y_cad =  tvc_y_deg;
    float h1_mis = 0.0f, h2_mis = 0.0f;
    out.horn1_delta_deg = solve_fixed_heim_channel(p, {p.v62_lug_r_mm, 0.0f, p.v62_collar_z_mm}, 0.0f,  p_cad, y_cad, &h1_mis);
    out.horn2_delta_deg = solve_fixed_heim_channel(p, {0.0f, p.v62_lug_r_mm, p.v62_collar_z_mm}, 90.0f, p_cad, y_cad, &h2_mis);
    out.heim_max_deg    = fmaxf(h1_mis, h2_mis);

    out.pwm_tvc_p_us = clamp_pwm(1500.0f + p.v62_trim_p_us + out.horn1_delta_deg * p.v62_servo_us_deg, 950, 2050);
    out.pwm_tvc_y_us = clamp_pwm(1500.0f + p.v62_trim_y_us + out.horn2_delta_deg * p.v62_servo_us_deg, 950, 2050);

    // 2-Jaw Blunt Ceramic Throttle (mirrored pair)
    out.jaw_horn_deg = solve_throttle_jaw_horn_deg(p, thr_01);
    out.pwm_jaw1_us  = clamp_pwm(1500.0f + out.jaw_horn_deg * 8.2f, 950, 2050);
    out.pwm_jaw2_us  = clamp_pwm(1500.0f - out.jaw_horn_deg * 8.2f, 950, 2050);

    // 4x Articulated Aero Glide Wing Flaps
    auto flap_us = [&](float deg) -> int16_t {
        return clamp_pwm(1500.0f + clampf(deg, -p.flap_max_deg, p.flap_max_deg) * 12.5f, 1000, 2000);
    };
    out.pwm_flap_px_us = flap_us( flap_y_deg + flap_roll_deg);
    out.pwm_flap_nx_us = flap_us(-flap_y_deg + flap_roll_deg);
    out.pwm_flap_py_us = flap_us( flap_x_deg + flap_roll_deg);
    out.pwm_flap_ny_us = flap_us(-flap_x_deg + flap_roll_deg);
    return out;
}

// ==============================================================================
// EXACT FORWARD KINEMATICS (2D Newton-Raphson) FOR SIL/PLANT VERIFICATION
// Given actual physical servo horn deltas (with backlash/quantization), returns
// the exact Cardan gimbal (tvc_pitch_deg, tvc_yaw_deg) and max Heim angle!
// ==============================================================================
inline void solve_vesper_v62_fk(const FlightParams& p,
                                float horn1_delta_deg, float horn2_delta_deg,
                                float* out_tvc_p_deg, float* out_tvc_y_deg,
                                float* out_heim_deg = nullptr) {
    float tp = 0.0f, ty = 0.0f;
    constexpr float eps = 0.02f;
    float h1_mis = 0.0f, h2_mis = 0.0f;

    for (int iter = 0; iter < 8; ++iter) {
        float f1 = solve_fixed_heim_channel(p, {p.v62_lug_r_mm, 0.0f, p.v62_collar_z_mm}, 0.0f,  -tp, ty, &h1_mis) - horn1_delta_deg;
        float f2 = solve_fixed_heim_channel(p, {0.0f, p.v62_lug_r_mm, p.v62_collar_z_mm}, 90.0f, -tp, ty, &h2_mis) - horn2_delta_deg;
        if (fabsf(f1) < 1e-4f && fabsf(f2) < 1e-4f) break;

        float j11 = (solve_fixed_heim_channel(p, {p.v62_lug_r_mm, 0.0f, p.v62_collar_z_mm}, 0.0f,  -(tp + eps), ty, nullptr) - horn1_delta_deg - f1) / eps;
        float j12 = (solve_fixed_heim_channel(p, {p.v62_lug_r_mm, 0.0f, p.v62_collar_z_mm}, 0.0f,  -tp, ty + eps, nullptr) - horn1_delta_deg - f1) / eps;
        float j21 = (solve_fixed_heim_channel(p, {0.0f, p.v62_lug_r_mm, p.v62_collar_z_mm}, 90.0f, -(tp + eps), ty, nullptr) - horn2_delta_deg - f2) / eps;
        float j22 = (solve_fixed_heim_channel(p, {0.0f, p.v62_lug_r_mm, p.v62_collar_z_mm}, 90.0f, -tp, ty + eps, nullptr) - horn2_delta_deg - f2) / eps;

        float det = j11 * j22 - j12 * j21;
        if (fabsf(det) < 1e-7f) break;
        float dtp = ( j22 * f1 - j12 * f2) / det;
        float dty = (-j21 * f1 + j11 * f2) / det;
        tp = clampf(tp - dtp, -12.0f, 12.0f);
        ty = clampf(ty - dty, -12.0f, 12.0f);
    }
    if (out_tvc_p_deg) *out_tvc_p_deg = tp;
    if (out_tvc_y_deg) *out_tvc_y_deg = ty;
    if (out_heim_deg)  *out_heim_deg  = fmaxf(h1_mis, h2_mis);
}

} // namespace nihilo
