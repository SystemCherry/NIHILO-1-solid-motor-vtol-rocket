#pragma once
// ==============================================================================
// NIHILO-1 / VESPER TVC v6.2 — Single-Source Flight Parameters & Motor Tables
// ==============================================================================

#include "types.hpp"
#include "math_3d.hpp"

namespace nihilo {

struct ThrustPt {
    float t;
    float f;
};

// Certified AeroTech K185W ThrustCurve.org table (54 mm landing motor, 1358 N-s, 7.715 s)
static constexpr ThrustPt kK185WCurve[] = {
    {0.000f,   0.0f}, {0.068f, 165.9f}, {0.165f, 276.6f}, {0.371f, 303.6f},
    {0.665f, 323.1f}, {1.031f, 338.4f}, {1.388f, 339.7f}, {1.883f, 326.8f},
    {2.416f, 299.1f}, {3.000f, 261.3f}, {3.500f, 215.2f}, {4.000f, 168.2f},
    {4.500f, 130.5f}, {5.000f,  98.9f}, {5.800f,  59.0f}, {6.800f,  24.5f},
    {7.715f,   0.0f}
};
static constexpr int kK185WPts = static_cast<int>(sizeof(kK185WCurve) / sizeof(kK185WCurve[0]));

// Certified AeroTech N2000W nominal burn time & impulse (for open-loop ascent mass accounting)
static constexpr float kN2000WBurnTimeS  = 7.68f;
static constexpr float kN2000WPropKg     = 7.667f;
static constexpr float kN2000WEmptyKg    = 4.616f;
static constexpr float kN2000WImpulseNs  = 13263.0f;

inline float k185w_nominal_thrust(float tb) {
    if (tb <= 0.0f || tb >= kK185WCurve[kK185WPts - 1].t) return 0.0f;
    for (int i = 0; i < kK185WPts - 1; ++i) {
        if (tb >= kK185WCurve[i].t && tb <= kK185WCurve[i + 1].t) {
            float dt = kK185WCurve[i + 1].t - kK185WCurve[i].t;
            float u = (dt > 1e-6f) ? ((tb - kK185WCurve[i].t) / dt) : 0.0f;
            return kK185WCurve[i].f + u * (kK185WCurve[i + 1].f - kK185WCurve[i].f);
        }
    }
    return 0.0f;
}

// ==============================================================================
// VERSIONED FLIGHT PARAMETER STRUCT (Live-tunable in SIL & Bench Wi-Fi Tuner!)
// ==============================================================================
struct FlightParams {
    uint32_t version = 1;

    // Loop & sensor filtering (200 Hz Core 1 GNC)
    float loop_hz            = 200.0f;
    float gyro_lpf_hz        = 55.0f;   // 2nd-order Butterworth LPF (low phase lag, crushes >100 Hz vib)
    float gyro_notch_hz      = 0.0f;    // Optional structural notch (0 = disabled)
    float gyro_notch_q       = 4.0f;
    float accel_lpf_hz       = 40.0f;   // 2nd-order Butterworth LPF on accel (for estimator)
    float att_err_lpf_tau_s  = 0.005f;  // Smooth attitude error LPF before TVC

    // IMU-to-body mounting alignment quaternion (fixes breakout board orientation!)
    float q_imu2body[4]      = {1.0f, 0.0f, 0.0f, 0.0f};

    // Vehicle physical constants (NIHILO-1)
    float dry_mass_kg        = 10.35f;
    float fairing_mass_kg    = 1.20f;
    float k185w_empty_kg     = 0.607f;
    float k185w_prop_kg      = 0.827f;
    float k185w_impulse_ns   = 1358.0f;
    float m2_ign_delay_s     = 0.15f;
    float z_m2_pivot_m       = 1.787f;
    float z_cg_land_est_m    = 1.230f;
    float descent_drag_cda   = 0.105f;
    float leg_foot_z_off_m   = 0.2644f; // 58 deg deployed leg tip beyond Z=2.050 LiDAR
    float nominal_bleed_est  = 0.19f;   // Nominal 19% closed-paddle supersonic bleed floor

    // Actuator mechanical limits & VESPER v6.2 geometry (mm)
    float tvc_max_deg        = 8.0f;
    float flap_max_deg       = 35.0f;
    float v62_collar_z_mm    = -162.0f;
    float v62_lug_r_mm       = 40.0f;
    float v62_u_shaft_mm     = 58.0f;
    float v62_shaft_z_mm     = -74.0f;
    float v62_horn_r_mm      = 22.0f;
    float v62_horn_th0_deg   = -30.0f;
    float v62_rod_len_mm     = 85.4517f;
    float v62_servo_us_deg   = 10.0f;
    float v62_trim_p_us      = 0.0f;    // Bench-calibrated neutral trim (µs)
    float v62_trim_y_us      = 0.0f;

    // 2-Jaw Blunt Throttle Geometry (mm)
    float th_hinge_x_mm      = 25.5f;
    float th_hinge_z_mm      = -266.5f;
    float th_shaft_x_mm      = 39.5f;
    float th_shaft_z_mm      = -209.0f;
    float th_horn_r_mm       = 12.0f;
    float th_rod_len_mm      = 53.9f;
    float th_open_deg        = -20.0f;
    float th_close_deg       = 58.0f;
    float th_pin_dx_mm       = 13.7263f;
    float th_pin_dz_mm       = 9.6994f;

    // Target pad coordinates (local ENU, m)
    float target_x_m         = 0.0f;
    float target_y_m         = 0.0f;

    // Aero Glide Return gains
    float glide_kp_pos       = 0.26f;
    float glide_ki_pos       = 0.045f;
    float glide_kd_vel       = 1.55f;
    float glide_max_tilt_deg = 44.0f;
    float glide_att_kp       = 110.0f;
    float glide_att_ki       = 85.0f;
    float glide_att_kd       = 24.0f;

    // Hoverslam & Terminal Hover LQR/PID gains (damped for real v6.2 servo-horn + backlash + biquad lag)
    float hoverslam_nom_thr  = 0.82f;   // Balanced margin: handles cold motors + preserves terminal hover time
    float tvc_kp_att         = 150.0f;  // Overdamped inner loop (zero 2 Hz Hoverslam limit cycle!)
    float tvc_ki_att_hs      = 45.0f;
    float tvc_ki_att_term    = 12.0f;
    float tvc_kd_att         = 85.0f;
    float term_kv_outer      = 0.165f;  // RHP-zero-safe outer velocity->tilt gain (rad/(m/s))
    float term_kiv_outer     = 0.080f;
    float vert_kp_v          = 5.0f;
    float vert_ki_v          = 2.0f;
    float settle_alt_m       = 0.12f;

    // 3-State Vertical KF [h, vz, b_az] & 2D Horizontal KF tuning
    float kf_z_q_accel       = 2.5f;    // Accel process noise spectral density (m^2/s^3)
    float kf_z_q_bias        = 0.02f;   // Accel bias random walk
    float kf_z_r_baro        = 0.35f;   // Barometer variance (m^2)
    float kf_z_r_lidar       = 0.012f;  // LiDAR variance (smooths exhaust-wash noise)
    float kf_z_lidar_gate_s  = 4.0f;    // Mahalanobis sigma gate to reject exhaust wash spikes!
    float kf_xy_q_accel      = 3.0f;
    float kf_xy_r_pos        = 0.04f;   // RTK-GPS pos variance (m^2)
    float kf_xy_r_vel        = 0.02f;   // RTK-GPS vel variance (m^2/s^2)

    // Safety limits
    float min_vbat_arm_v     = 7.0f;    // Min HV 2S LiPo voltage to allow arming
    float max_tilt_shutoff_d = 4.0f;    // Max upright tilt allowed to commit bleed shutoff
    float max_vh_shutoff_ms  = 0.85f;   // Max horizontal speed allowed to commit bleed shutoff
};

inline FlightParams default_flight_params() {
    return FlightParams{};
}

} // namespace nihilo
