#pragma once
// ==============================================================================
// NIHILO-1 — 200 Hz Multi-Rate Navigation & Kalman State Estimator (Pure C++17)
// Features:
//   - Fixed IMU-to-body mounting frame alignment (prevents board orientation bugs)
//   - 2nd-order Butterworth Biquad LPF + optional notch filter (vibration rejection)
//   - 3-State Vertical Kalman Filter [h_cg, v_z, b_az] driven by IMU accel +
//     Mach-gated Barometer (50 Hz) + Mahalanobis-gated LiDAR (100 Hz) + GPS-Z
//   - 2D Horizontal Kalman Filters [x, vx] & [y, vy] with RTK-GPS fusion &
//     graceful dead-reckoning during ascent >8g lockout or GPS dropouts
//   - Online mass & closed-paddle supersonic bleed thrust estimator
// ==============================================================================

#include "types.hpp"
#include "math_3d.hpp"
#include "params.hpp"
#include <string.h>

namespace nihilo {

// ==============================================================================
// 3-STATE VERTICAL KALMAN FILTER: x = [z_cg, vz, b_az]^T
// Predicts with measured world-Z specific force minus gravity; estimates vertical
// accel bias so barometer & LiDAR fusion remain drift-free under high-G burns!
// ==============================================================================
class VerticalKF3 {
public:
    float x[3] = {0.0f, 0.0f, 0.0f}; // [z_cg (m), vz (m/s), accel_z_bias (m/s^2)]
    float P[3][3] = {};

    void reset(float z0 = 0.0f, float vz0 = 0.0f) {
        x[0] = z0; x[1] = vz0; x[2] = 0.0f;
        memset(P, 0, sizeof(P));
        P[0][0] = 0.5f;
        P[1][1] = 0.5f;
        P[2][2] = 0.25f;
    }

    void predict(float az_meas_world, float dt, float q_accel, float q_bias) {
        float a_corr = az_meas_world - x[2];
        float dt2 = dt * dt;
        float dt3 = dt2 * dt;

        // State prediction: z += vz*dt + 0.5*a*dt^2, vz += a*dt, b_az = b_az
        x[0] += x[1] * dt + 0.5f * a_corr * dt2;
        x[1] += a_corr * dt;

        // F = [[1, dt, -0.5*dt^2], [0, 1, -dt], [0, 0, 1]]
        float F[3][3] = {
            {1.0f, dt, -0.5f * dt2},
            {0.0f, 1.0f, -dt},
            {0.0f, 0.0f, 1.0f}
        };
        float FP[3][3] = {};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];

        float Pn[3][3] = {};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                Pn[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];

        // Continuous white-noise acceleration discretization
        Pn[0][0] += q_accel * 0.25f * dt3 * dt;
        Pn[0][1] += q_accel * 0.5f * dt3;
        Pn[1][0] += q_accel * 0.5f * dt3;
        Pn[1][1] += q_accel * dt2;
        Pn[2][2] += q_bias * dt;

        memcpy(P, Pn, sizeof(P));
    }

    // Scalar position update z_meas = x[0] + v (with optional Mahalanobis sigma gate)
    bool update_pos(float z_meas, float R_var, float gate_sigma) {
        float y = z_meas - x[0];
        float S = P[0][0] + R_var;
        if (!is_finite_f(S) || S < 1e-6f) return false;

        if (gate_sigma > 0.0f && (y * y) > (gate_sigma * gate_sigma * S)) {
            return false; // Reject outlier spike (e.g. LiDAR exhaust wash!)
        }

        float K[3] = {P[0][0] / S, P[1][0] / S, P[2][0] / S};
        x[0] += K[0] * y;
        x[1] += K[1] * y;
        x[2] = clampf(x[2] + K[2] * y, -3.5f, 3.5f);

        // Joseph-form-like symmetric covariance update (keeps P positive semi-definite)
        float P_old[3][3];
        memcpy(P_old, P, sizeof(P));
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                P[i][j] = P_old[i][j] - K[i] * P_old[0][j];
            }
        }
        // Symmetrize & clamp diagonal
        for (int i = 0; i < 3; ++i) {
            if (P[i][i] < 1e-6f) P[i][i] = 1e-6f;
            for (int j = i + 1; j < 3; ++j) {
                float avg = 0.5f * (P[i][j] + P[j][i]);
                P[i][j] = P[j][i] = avg;
            }
        }
        return true;
    }

    // Scalar velocity update vz_meas = x[1] + v
    void update_vel(float vz_meas, float R_var) {
        float y = vz_meas - x[1];
        float S = P[1][1] + R_var;
        if (!is_finite_f(S) || S < 1e-6f) return;
        float K[3] = {P[0][1] / S, P[1][1] / S, P[2][1] / S};
        x[0] += K[0] * y;
        x[1] += K[1] * y;
        x[2] = clampf(x[2] + K[2] * y, -3.5f, 3.5f);

        float P_old[3][3];
        memcpy(P_old, P, sizeof(P));
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                P[i][j] = P_old[i][j] - K[i] * P_old[1][j];
        for (int i = 0; i < 3; ++i) {
            if (P[i][i] < 1e-6f) P[i][i] = 1e-6f;
            for (int j = i + 1; j < 3; ++j) {
                float avg = 0.5f * (P[i][j] + P[j][i]);
                P[i][j] = P[j][i] = avg;
            }
        }
    }
};

// ==============================================================================
// 2-STATE HORIZONTAL KALMAN FILTER: x = [pos, vel]^T
// ==============================================================================
class HorizKF2 {
public:
    float x[2] = {0.0f, 0.0f};
    float P[2][2] = {};

    void reset(float p0 = 0.0f, float v0 = 0.0f) {
        x[0] = p0; x[1] = v0;
        P[0][0] = 0.5f; P[0][1] = 0.0f;
        P[1][0] = 0.0f; P[1][1] = 0.5f;
    }

    void predict(float acc_world, float dt, float q_accel) {
        float dt2 = dt * dt;
        x[0] += x[1] * dt + 0.5f * acc_world * dt2;
        x[1] += acc_world * dt;

        float p00 = P[0][0] + dt * (P[1][0] + P[0][1]) + dt2 * P[1][1] + 0.25f * q_accel * dt2 * dt2;
        float p01 = P[0][1] + dt * P[1][1] + 0.5f * q_accel * dt2 * dt;
        float p11 = P[1][1] + q_accel * dt2;
        P[0][0] = p00; P[0][1] = p01;
        P[1][0] = p01; P[1][1] = p11;
    }

    void update_pos(float pos_meas, float R_var) {
        float y = pos_meas - x[0];
        float S = P[0][0] + R_var;
        if (!is_finite_f(S) || S < 1e-6f) return;
        float k0 = P[0][0] / S;
        float k1 = P[1][0] / S;
        x[0] += k0 * y;
        x[1] += k1 * y;
        float p00 = P[0][0], p01 = P[0][1], p11 = P[1][1];
        P[0][0] = fmaxf(1e-6f, (1.0f - k0) * p00);
        P[0][1] = (1.0f - k0) * p01;
        P[1][0] = P[0][1];
        P[1][1] = fmaxf(1e-6f, p11 - k1 * p01);
    }

    void update_vel(float vel_meas, float R_var) {
        float y = vel_meas - x[1];
        float S = P[1][1] + R_var;
        if (!is_finite_f(S) || S < 1e-6f) return;
        float k0 = P[0][1] / S;
        float k1 = P[1][1] / S;
        x[0] += k0 * y;
        x[1] += k1 * y;
        float p00 = P[0][0], p01 = P[0][1], p11 = P[1][1];
        P[0][0] = fmaxf(1e-6f, p00 - k0 * p01);
        P[0][1] = (1.0f - k1) * p01;
        P[1][0] = P[0][1];
        P[1][1] = fmaxf(1e-6f, (1.0f - k1) * p11);
    }
};

// ==============================================================================
// FULL ONBOARD NAVIGATION SYSTEM
// ==============================================================================
class NavigationEstimator {
public:
    NavState st{};
    double pad_lat_deg = 0.0;
    double pad_lon_deg = 0.0;
    float  pad_alt_msl = 0.0f;
    float  pad_baro_pa = 101325.0f;
    Vec3   gyro_bias{0.0f, 0.0f, 0.0f};
    uint16_t cal_samples = 0;

    void reset(const FlightParams& p) {
        memset(&st, 0, sizeof(st));
        st.q_b2w[0] = 1.0f;
        st.bleed_est_pct = p.nominal_bleed_est * 100.0f;
        st.mass_est_kg = p.dry_mass_kg + p.k185w_empty_kg + p.k185w_prop_kg;
        gyro_bias = {0.0f, 0.0f, 0.0f};
        cal_samples = 0;
        pad_baro_pa = 101325.0f;
        gps_dropout_timer_ = 0.0f;
        lidar_dropout_timer_ = 0.0f;
        lidar_reject_count_ = 0;
        last_lidar_h_ = -1.0f;
        lidar_vz_ema_ = 0.0f;
        cal_acc_sum_ = {0.0f, 0.0f, 0.0f};
        cal_mag_sum_ = {0.0f, 0.0f, 0.0f};
        mag_ref_w_   = {0.0f, 0.45f, -0.89f};
        mag_valid_ref_ = false;

        gyro_lpf_.configure_lpf(p.loop_hz, p.gyro_lpf_hz);
        gyro_notch_.configure_notch(p.loop_hz, p.gyro_notch_hz, p.gyro_notch_q);
        accel_lpf_.configure_lpf(p.loop_hz, p.accel_lpf_hz);

        kf_z_.reset(1.25f, 0.0f);
        kf_x_.reset(0.0f, 0.0f);
        kf_y_.reset(0.0f, 0.0f);
    }

    // Apply fixed IMU-to-body mounting alignment quaternion
    Vec3 map_imu_vec(const FlightParams& p, const float raw[3]) const {
        Quat q_i2b = q_norm({p.q_imu2body[0], p.q_imu2body[1], p.q_imu2body[2], p.q_imu2body[3]});
        return q_rot(q_i2b, {raw[0], raw[1], raw[2]});
    }

    // Runs during MODE_PAD_CALIBRATION (~1.0 s stationary on launch rail)
    bool calibrate_on_pad(const RawSensorFrame& raw, const FlightParams& p) {
        Vec3 g_b = map_imu_vec(p, raw.gyro_b);
        Vec3 a_b = map_imu_vec(p, raw.accel_b);
        if (!is_finite_f(g_b.x) || !is_finite_f(a_b.x)) {
            st.fault_flags |= FAULT_IMU_NAN;
            return false;
        }
        gyro_bias = v_add(gyro_bias, g_b);
        cal_acc_sum_ = v_add(cal_acc_sum_, a_b);
        Vec3 m_b = map_imu_vec(p, raw.mag_b);
        if (v_norm(m_b) > 0.1f) {
            cal_mag_sum_ = v_add(cal_mag_sum_, m_b);
        }
        if (raw.baro_new && raw.baro_pa > 50000.0f && raw.baro_pa < 115000.0f) {
            pad_baro_pa = (cal_samples == 0) ? raw.baro_pa : (0.92f * pad_baro_pa + 0.08f * raw.baro_pa);
        }
        if (raw.gps_valid && raw.gps_sats >= 6) {
            pad_lat_deg = raw.gps_lat_deg;
            pad_lon_deg = raw.gps_lon_deg;
            pad_alt_msl = raw.gps_alt_msl_m;
            st.pad_origin_locked = 1;
        }
        cal_samples++;

        uint16_t target_samples = static_cast<uint16_t>(fmaxf(50.0f, 1.0f * p.loop_hz));
        if (cal_samples >= target_samples) {
            float inv = 1.0f / static_cast<float>(cal_samples);
            gyro_bias = v_scale(gyro_bias, inv);
            Vec3 a_avg = v_scale(cal_acc_sum_, inv);
            float an = v_norm(a_avg);
            if (an > 5.0f) {
                // Align initial pad attitude from averaged gravity vector
                Vec3 g_unit = v_scale(a_avg, 1.0f / an);
                Vec3 cr = v_cross(g_unit, {0.0f, 0.0f, 1.0f});
                Quat q0 = q_norm({1.0f + g_unit.z, cr.x, cr.y, cr.z});
                st.q_b2w[0] = q0.w; st.q_b2w[1] = q0.x; st.q_b2w[2] = q0.y; st.q_b2w[3] = q0.z;
                // Lock Earth magnetic field reference in world ENU frame
                Vec3 m_avg = v_scale(cal_mag_sum_, inv);
                float mn = v_norm(m_avg);
                if (mn > 0.1f) {
                    mag_ref_w_ = q_rot(q0, v_scale(m_avg, 1.0f / mn));
                    mag_valid_ref_ = true;
                }
            }
            gyro_lpf_.reset({0.0f, 0.0f, 0.0f});
            gyro_notch_.reset({0.0f, 0.0f, 0.0f});
            accel_lpf_.reset(a_avg);
            kf_z_.reset(1.25f, 0.0f);
            kf_x_.reset(0.0f, 0.0f);
            kf_y_.reset(0.0f, 0.0f);
            st.pos_enu[0] = 0.0f; st.pos_enu[1] = 0.0f; st.pos_enu[2] = 1.25f;
            st.vel_enu[0] = 0.0f; st.vel_enu[1] = 0.0f; st.vel_enu[2] = 0.0f;
            st.h_foot_agl_m = 0.0f;
            return true;
        }
        return false;
    }

    bool update(const RawSensorFrame& raw, float dt, uint8_t mode,
                const FlightParams& p, float mass_est, float f_m2_raw_est,
                bool legs_deployed) {
        bool lidar_rejected_this_tick = false;
        st.mass_est_kg = mass_est;
        st.fault_flags &= ~(FAULT_IMU_NAN | FAULT_LIDAR_OUTLIER);

        Vec3 g_raw = map_imu_vec(p, raw.gyro_b);
        Vec3 a_raw = map_imu_vec(p, raw.accel_b);
        if (!is_finite_f(g_raw.x) || !is_finite_f(g_raw.y) || !is_finite_f(g_raw.z) ||
            !is_finite_f(a_raw.x) || !is_finite_f(a_raw.y) || !is_finite_f(a_raw.z)) {
            st.fault_flags |= FAULT_IMU_NAN;
            return false;
        }

        // 1. Bias-corrected gyro + 2nd-order Butterworth LPF (+ optional notch)
        Vec3 om_unbiased = v_sub(g_raw, gyro_bias);
        Vec3 om_filt = gyro_lpf_.step(gyro_notch_.step(om_unbiased));
        Vec3 acc_filt = accel_lpf_.step(a_raw);

        st.omega_f[0] = om_filt.x;
        st.omega_f[1] = om_filt.y;
        st.omega_f[2] = om_filt.z;

        // 2. 9-DOF Mahony AHRS Quaternion Propagation (Gyro + Magnetometer + 1g Accel Trim)
        Quat q = {st.q_b2w[0], st.q_b2w[1], st.q_b2w[2], st.q_b2w[3]};
        Vec3 om_corr = om_unbiased;

        // 2a. Gentle magnetometer vector correction (eliminates yaw/roll drift across 120 s flight!)
        Vec3 m_raw = map_imu_vec(p, raw.mag_b);
        float mn = v_norm(m_raw);
        if (mag_valid_ref_ && mn > 0.25f && mn < 2.5f) {
            Vec3 m_meas_b = v_scale(m_raw, 1.0f / mn);
            Vec3 m_est_b  = q_inv_rot(q, mag_ref_w_);
            Vec3 err_m    = v_cross(m_meas_b, m_est_b);
            float kp_mag  = (mode == MODE_HOVERSLAM_PID || mode == MODE_TERMINAL_HOVER_LQR) ? 0.25f : 0.60f;
            om_corr = v_add(om_corr, v_scale(err_m, kp_mag));
        }

        // 2b. Accelerometer gravity tilt trim ONLY when stationary on pad/bench (never during aero glide!)
        float am = v_norm(acc_filt);
        bool on_ground_1g = (fabsf(am - kG0) < 0.85f) &&
                            (mode == MODE_PAD_ARMED || mode == MODE_BENCH_TEST);
        if (on_ground_1g && am > 5.0f) {
            Vec3 g_meas_b = v_scale(acc_filt, 1.0f / am);
            Vec3 g_est_b  = q_inv_rot(q, {0.0f, 0.0f, 1.0f});
            Vec3 err_g    = v_cross(g_meas_b, g_est_b);
            om_corr = v_add(om_corr, v_scale(err_g, 0.80f));
        }

        float om_mag = v_norm(om_corr);
        if (om_mag > 1e-7f) {
            Quat dq = q_from_axis_angle(om_corr, om_mag * dt);
            q = q_norm(q_mul(q, dq));
        }
        st.q_b2w[0] = q.w; st.q_b2w[1] = q.x; st.q_b2w[2] = q.y; st.q_b2w[3] = q.z;

        // 3. World-frame linear acceleration prediction
        Vec3 acc_w = q_rot(q, acc_filt);
        acc_w.z -= kG0;

        bool in_flight = (mode >= MODE_ASCENT_POWERED && mode < MODE_LANDED_SAFE);
        if (in_flight) {
            kf_z_.predict(acc_w.z, dt, p.kf_z_q_accel, p.kf_z_q_bias);
            kf_x_.predict(acc_w.x, dt, p.kf_xy_q_accel);
            kf_y_.predict(acc_w.y, dt, p.kf_xy_q_accel);
        }

        // 4. Barometer fusion (50 Hz) with transonic Mach static-port dip gating!
        float speed_est = sqrtf(kf_x_.x[1]*kf_x_.x[1] + kf_y_.x[1]*kf_y_.x[1] + kf_z_.x[1]*kf_z_.x[1]);
        bool transonic_gate = (speed_est > 240.0f && speed_est < 420.0f); // Mach ~0.72..1.25
        if (raw.baro_new && raw.baro_pa > 5000.0f && raw.baro_pa < 120000.0f) {
            float p_ratio = clampf(raw.baro_pa / fmaxf(1000.0f, pad_baro_pa), 0.05f, 1.2f);
            st.baro_agl_m = 44330.77f * (1.0f - powf(p_ratio, 0.1902632f));
            if (in_flight && !transonic_gate && !st.lidar_healthy) {
                // Baro is absolute anchor (no hard reject gate so filter can never lock out!)
                float baro_z = fmaxf(0.0f, st.baro_agl_m + 1.05f);
                kf_z_.update_pos(baro_z, p.kf_z_r_baro, 0.0f);
            }
        }

        // 5. RTK-GPS fusion (10-20 Hz) with 80 ms latency compensation & >8g blackout dead-reckoning!
        if (raw.gps_new && raw.gps_valid && raw.gps_sats >= 6 && st.pad_origin_locked) {
            gps_dropout_timer_ = 0.0f;
            st.gps_healthy = 1;
            st.fault_flags &= ~FAULT_GPS_TIMEOUT;

            constexpr double kREarth = 6378137.0;
            constexpr float  kGpsLatencyS = 0.08f;
            double dlat = (raw.gps_lat_deg - pad_lat_deg) * static_cast<double>(kDeg2Rad);
            double dlon = (raw.gps_lon_deg - pad_lon_deg) * static_cast<double>(kDeg2Rad);
            // Compensate 80 ms RTK-GPS receiver latency using measured GPS velocity!
            float gx = static_cast<float>(dlon * kREarth * cos(pad_lat_deg * static_cast<double>(kDeg2Rad)))
                     + raw.gps_vel_enu[0] * kGpsLatencyS;
            float gy = static_cast<float>(dlat * kREarth)
                     + raw.gps_vel_enu[1] * kGpsLatencyS;
            float gz = (raw.gps_alt_msl_m - pad_alt_msl) + 1.05f
                     + raw.gps_vel_enu[2] * kGpsLatencyS;

            if (in_flight) {
                kf_x_.update_pos(gx, p.kf_xy_r_pos);
                kf_y_.update_pos(gy, p.kf_xy_r_pos);
                kf_x_.update_vel(raw.gps_vel_enu[0], p.kf_xy_r_vel);
                kf_y_.update_vel(raw.gps_vel_enu[1], p.kf_xy_r_vel);
                if (!st.lidar_healthy) {
                    kf_z_.update_pos(gz, 0.25f, 0.0f);
                }
                kf_z_.update_vel(raw.gps_vel_enu[2], 0.05f);
            }
        } else {
            gps_dropout_timer_ += dt;
            if (gps_dropout_timer_ > 1.5f) {
                st.gps_healthy = 0;
                st.fault_flags |= FAULT_GPS_TIMEOUT;
            }
        }

        // 6. Downward LiDAR fusion (100 Hz) with Mahalanobis exhaust-wash gating + persistent recovery!
        Vec3 bz = q_rot(q, {0.0f, 0.0f, 1.0f});
        st.tilt_upright_deg = acosf(clampf(-bz.z, -1.0f, 1.0f)) * kRad2Deg;

        // Distance from CG to foot plane along -bz when inverted
        float cg_to_foot_m = (2.050f - p.z_cg_land_est_m) + (legs_deployed ? p.leg_foot_z_off_m : 0.0f);
        bool lidar_in_fov = (bz.z < -0.35f && raw.lidar_slant_m >= 0.02f && raw.lidar_slant_m <= 45.0f);

        if (raw.lidar_new && lidar_in_fov) {
            float foot_off = legs_deployed ? p.leg_foot_z_off_m : 0.0f;
            float h_foot_meas = fmaxf(0.0f, (raw.lidar_slant_m - foot_off) * (-bz.z));
            float z_cg_meas = h_foot_meas + cg_to_foot_m * (-bz.z);

            // If first LiDAR lock after descent or 5 consecutive consistent rejections, trust LiDAR!
            bool consistent_prev = (last_raw_lidar_z_ > 0.0f && fabsf(z_cg_meas - last_raw_lidar_z_) < 1.2f);
            last_raw_lidar_z_ = z_cg_meas;
            float gate = (lidar_dropout_timer_ > 0.5f || lidar_consec_reject_ >= 5) ? 0.0f : p.kf_z_lidar_gate_s;
            bool accepted = kf_z_.update_pos(z_cg_meas, p.kf_z_r_lidar, gate);
            if (accepted) {
                lidar_dropout_timer_ = 0.0f;
                lidar_consec_reject_ = 0;
                st.lidar_healthy = 1;
                if (last_lidar_h_ >= 0.0f) {
                    float dt_lid = fmaxf(dt, 0.01f);
                    float raw_vz = (h_foot_meas - last_lidar_h_) / dt_lid;
                    lidar_vz_ema_ = 0.70f * lidar_vz_ema_ + 0.30f * clampf(raw_vz, -80.0f, 20.0f);
                }
                last_lidar_h_ = h_foot_meas;
            } else {
                lidar_reject_count_++;
                if (consistent_prev) lidar_consec_reject_++;
                else lidar_consec_reject_ = 0;
                lidar_rejected_this_tick = true;
                st.fault_flags |= FAULT_LIDAR_OUTLIER;
            }
        } else {
            lidar_dropout_timer_ += dt;
            if (lidar_dropout_timer_ > 0.25f) {
                st.lidar_healthy = 0;
                last_lidar_h_ = -1.0f;
                lidar_consec_reject_ = 0;
            }
        }

        // Publish fused state
        st.pos_enu[0] = kf_x_.x[0];
        st.pos_enu[1] = kf_y_.x[0];
        st.pos_enu[2] = fmaxf(0.0f, kf_z_.x[0]);
        st.vel_enu[0] = kf_x_.x[1];
        st.vel_enu[1] = kf_y_.x[1];
        st.vel_enu[2] = kf_z_.x[1];
        st.accel_z_bias_ms2 = kf_z_.x[2];

        float h_from_kf = fmaxf(0.0f, kf_z_.x[0] - cg_to_foot_m * fmaxf(0.5f, -bz.z));
        st.h_foot_agl_m  = (st.lidar_healthy && last_lidar_h_ >= 0.0f && h_from_kf < 35.0f)
                           ? (0.65f * h_from_kf + 0.35f * last_lidar_h_)
                           : h_from_kf;
        st.vz_landing_ms = kf_z_.x[1];

        // 7. Home-pad range/bearing & online closed-paddle bleed thrust estimator
        st.dist_to_pad_m = hypotf(st.pos_enu[0] - p.target_x_m, st.pos_enu[1] - p.target_y_m);
        st.bearing_pad_deg = fmodf(atan2f(p.target_x_m - st.pos_enu[0],
                                          p.target_y_m - st.pos_enu[1]) * kRad2Deg + 360.0f, 360.0f);

        if (mode == MODE_BLEED_SHUTOFF_SETTLE && !raw.leg_touch && f_m2_raw_est > 30.0f) {
            float f_meas = mass_est * fmaxf(0.0f, -acc_filt.z);
            float b_pct = clampf(100.0f * (f_meas / f_m2_raw_est), 12.0f, 26.0f);
            st.bleed_est_pct = 0.92f * st.bleed_est_pct + 0.08f * b_pct;
        }
        return lidar_rejected_this_tick;
    }

private:
    BiquadVec3 gyro_lpf_;
    BiquadVec3 gyro_notch_;
    BiquadVec3 accel_lpf_;
    VerticalKF3 kf_z_;
    HorizKF2    kf_x_;
    HorizKF2    kf_y_;

    Vec3  cal_acc_sum_{0.0f, 0.0f, 0.0f};
    Vec3  cal_mag_sum_{0.0f, 0.0f, 0.0f};
    Vec3  mag_ref_w_{0.0f, 0.45f, -0.89f};
    bool  mag_valid_ref_ = false;
    float gps_dropout_timer_ = 0.0f;
    float lidar_dropout_timer_ = 0.0f;
    float last_lidar_h_ = -1.0f;
    float last_raw_lidar_z_ = -1.0f;
    float lidar_vz_ema_ = 0.0f;
    uint32_t lidar_reject_count_ = 0;
    uint8_t  lidar_consec_reject_ = 0;
};

} // namespace nihilo
