#pragma once
// ==============================================================================
// NIHILO-1 — Torque-Normalized PID / RHP-Zero-Safe LQR Controller (Pure C++17)
// Features:
//   - Aero glide return with reactive integral wind rejection (zero wind cheat!)
//   - Online numerical stopping-altitude predictor using nominal K185W curve
//   - Torque-normalized attitude PID with clamping anti-windup across K185W decay
//   - Explicit cos(tilt_body) * cos(tvc_p) * cos(tvc_y) vertical thrust comp
//   - Cooperative minimum-phase aero flaps during hoverslam
//   - Gust-resilient continuous LQR terminal hover & bleed-shutoff settle
// ==============================================================================

#include "types.hpp"
#include "math_3d.hpp"
#include "params.hpp"

namespace nihilo {

struct ControlOutput {
    float tvc_pitch_deg = 0.0f;
    float tvc_yaw_deg   = 0.0f;
    float throttle_cmd  = 1.0f;
    float flap_x_deg    = 0.0f;
    float flap_y_deg    = 0.0f;
    float flap_roll_deg = 0.0f;
};

class GncController {
public:
    void reset_all() {
        glide_ix_ = glide_iy_ = 0.0f;
        reset_phase_integrators();
        last_tvc_p_deg_ = 0.0f;
        last_tvc_y_deg_ = 0.0f;
    }

    void reset_phase_integrators() {
        att_ix_ = att_iy_ = 0.0f;
        tvc_att_ix_ = tvc_att_iy_ = 0.0f;
        tvc_ivx_ = tvc_ivy_ = 0.0f;
        vert_iv_ = 0.0f;
        ex_att_f_ = ey_att_f_ = 0.0f;
    }

    // Fast forward numerical predictor using ONLY nominal K185W curve & nominal 19% bleed
    static float predict_stop_alt(const FlightParams& p, float h_foot, float vz,
                                  float mass_kg, float t_in_burn, float nom_thr) {
        float h = h_foot, v = vz, m = mass_kg;
        constexpr float dt = 0.015f;
        float delay = (t_in_burn < 0.0f) ? p.m2_ign_delay_s : 0.0f;
        float tb0   = (t_in_burn > 0.0f) ? t_in_burn : 0.0f;
        float eff_nom = p.nominal_bleed_est + (1.0f - p.nominal_bleed_est) * nom_thr;
        float m_min = p.dry_mass_kg + p.k185w_empty_kg;
        float t_sim = 0.0f;
        while (t_sim < 6.5f && v < -0.25f) {
            float tb = tb0 + t_sim - delay;
            float f_raw = k185w_nominal_thrust(tb);
            if (tb > 0.6f && f_raw < m * kG0 * 0.90f) break;
            float f_eff = f_raw * eff_nom;
            if (p.k185w_impulse_ns > 1.0f) {
                m = fmaxf(m_min, m - (f_raw / p.k185w_impulse_ns) * p.k185w_prop_kg * dt);
            }
            // ISA density approximation for descent altitude (< 200 m)
            float rho = 1.225f * expf(-fmaxf(0.0f, h) / 8500.0f);
            float az = (f_eff + 0.5f * rho * p.descent_drag_cda * v * v) / fmaxf(1.0f, m) - kG0;
            v += az * dt;
            h += v * dt;
            t_sim += dt;
        }
        return h;
    }

    ControlOutput step_aero_glide(const NavState& ns, const FlightParams& p,
                                  float dt, float t_since_stage) {
        ControlOutput out{};
        out.throttle_cmd = 1.0f; // Jaws wide open during glide

        float ex = p.target_x_m - ns.pos_enu[0];
        float ey = p.target_y_m - ns.pos_enu[1];
        float vx = ns.vel_enu[0], vy = ns.vel_enu[1];
        float wx = ns.omega_f[0], wy = ns.omega_f[1], wz = ns.omega_f[2];
        float h_foot = ns.h_foot_agl_m;
        Quat q = {ns.q_b2w[0], ns.q_b2w[1], ns.q_b2w[2], ns.q_b2w[3]};
        Vec3 bz = q_rot(q, {0.0f, 0.0f, 1.0f});

        // Reactive integral wind-rejection with anti-windup
        if (t_since_stage > 3.5f) {
            if (fabsf(ex) < 40.0f && fabsf(vx) < 7.0f)
                glide_ix_ = clampf(glide_ix_ + ex * dt, -180.0f, 180.0f);
            else
                glide_ix_ *= powf(0.985f, dt * 100.0f);

            if (fabsf(ey) < 40.0f && fabsf(vy) < 7.0f)
                glide_iy_ = clampf(glide_iy_ + ey * dt, -180.0f, 180.0f);
            else
                glide_iy_ *= powf(0.985f, dt * 100.0f);
        }

        float max_vh = (h_foot > 140.0f) ? 28.0f : clampf(4.0f + 0.16f * h_foot, 4.0f, 24.0f);
        float des_vx = clampf(p.glide_kp_pos * ex + p.glide_ki_pos * glide_ix_, -max_vh, max_vh);
        float des_vy = clampf(p.glide_kp_pos * ey + p.glide_ki_pos * glide_iy_, -max_vh, max_vh);

        float ax_des = clampf(p.glide_kd_vel * (des_vx - vx), -18.0f, 18.0f);
        float ay_des = clampf(p.glide_kd_vel * (des_vy - vy), -18.0f, 18.0f);

        float max_tilt = (h_foot > 130.0f)
            ? p.glide_max_tilt_deg
            : clampf(36.0f + (h_foot - 50.0f) * ((p.glide_max_tilt_deg - 36.0f) / 80.0f),
                     36.0f, p.glide_max_tilt_deg);
        float ms = sinf(max_tilt * kDeg2Rad);
        float tx = clampf(ax_des / 8.0f, -ms, ms);
        float ty = clampf(ay_des / 8.0f, -ms, ms);
        float nxy = hypotf(tx, ty);
        if (nxy > ms && nxy > 1e-6f) { tx *= ms / nxy; ty *= ms / nxy; }

        Vec3 b_des = {tx, ty, -sqrtf(fmaxf(0.1f, 1.0f - tx * tx - ty * ty))};
        Vec3 err_b = q_inv_rot(q, v_cross(bz, b_des));

        // Clamping anti-windup on inner glide attitude loop
        float raw_tx = p.glide_att_kp * err_b.x + p.glide_att_ki * att_ix_ - p.glide_att_kd * wx;
        float raw_ty = p.glide_att_kp * err_b.y + p.glide_att_ki * att_iy_ - p.glide_att_kd * wy;
        if (fabsf(raw_tx) < p.flap_max_deg) att_ix_ = clampf(att_ix_ + err_b.x * dt, -0.45f, 0.45f);
        if (fabsf(raw_ty) < p.flap_max_deg) att_iy_ = clampf(att_iy_ + err_b.y * dt, -0.45f, 0.45f);

        out.flap_x_deg    = clampf(-raw_ty, -p.flap_max_deg, p.flap_max_deg);
        out.flap_y_deg    = clampf( raw_tx, -p.flap_max_deg, p.flap_max_deg);
        out.flap_roll_deg = clampf(-2.8f * wz, -5.0f, 5.0f);
        return out;
    }

    ControlOutput step_hoverslam(const NavState& ns, const FlightParams& p,
                                 float dt, float t_in_burn, float f_m2_raw) {
        ControlOutput out{};
        float ex = p.target_x_m - ns.pos_enu[0];
        float ey = p.target_y_m - ns.pos_enu[1];
        float vx = ns.vel_enu[0], vy = ns.vel_enu[1];
        float wx = ns.omega_f[0], wy = ns.omega_f[1], wz = ns.omega_f[2];
        float h_foot = ns.h_foot_agl_m;
        float vz_use = ns.vz_landing_ms;
        Quat q = {ns.q_b2w[0], ns.q_b2w[1], ns.q_b2w[2], ns.q_b2w[3]};
        Vec3 bz = q_rot(q, {0.0f, 0.0f, 1.0f});
        Vec3 neg_bz = {-bz.x, -bz.y, -bz.z};

        // Explicit vertical thrust-loss compensation: cos(body_tilt) * cos(gimbal_p) * cos(gimbal_y)
        float cos_gimbal = cosf(last_tvc_p_deg_ * kDeg2Rad) * cosf(last_tvc_y_deg_ * kDeg2Rad);
        float cos_eff = fmaxf(0.82f, fmaxf(0.85f, neg_bz.z) * cos_gimbal);

        // 1. Bleed-aware stopping-curve + vertical velocity PID
        float thr = 1.0f;
        if (t_in_burn <= 0.0f) {
            thr = 1.0f;
        } else if (h_foot > 5.0f) {
            float h_pred = predict_stop_alt(p, h_foot, vz_use, ns.mass_est_kg, t_in_burn, p.hoverslam_nom_thr);
            float thr_raw = p.hoverslam_nom_thr - 0.14f * (h_pred - 0.55f);
            thr = clampf(thr_raw / cos_eff, 0.0f, 1.0f);
        } else {
            float v_ref = -clampf(sqrtf(fmaxf(0.0f, 7.2f * fmaxf(0.0f, h_foot - 0.55f))), 0.45f, 7.5f);
            float v_err = v_ref - vz_use;
            float a_cmd = kG0 + p.vert_kp_v * v_err + p.vert_ki_v * vert_iv_;
            float eff = (ns.mass_est_kg * a_cmd) / fmaxf(10.0f, f_m2_raw * cos_eff);
            thr = clampf((eff - p.nominal_bleed_est) / (1.0f - p.nominal_bleed_est), 0.0f, 1.0f);
            if (thr > 0.02f && thr < 0.98f) {
                vert_iv_ = clampf(vert_iv_ + v_err * dt, -3.5f, 3.5f);
            }
        }
        out.throttle_cmd = thr;

        float f_eff = fmaxf(25.0f, f_m2_raw * (p.nominal_bleed_est + (1.0f - p.nominal_bleed_est) * thr));

        // 2. Outer horizontal guidance -> desired thrust vector tilt
        float vh_cap = (h_foot > 4.0f) ? clampf(0.55f * (h_foot - 2.0f), 0.0f, 8.5f) : 2.4f;
        float kp_p   = (h_foot > 4.0f) ? 0.95f : 0.60f;
        float evx = clampf(kp_p * ex, -vh_cap, vh_cap) - vx;
        float evy = clampf(kp_p * ey, -vh_cap, vh_cap) - vy;

        float tx_w = 0.0f, ty_w = 0.0f;
        if (-vz_use < 44.0f && t_in_burn > 0.06f) {
            float mt = sinf(clampf(14.0f + 1.1f * h_foot, 14.0f, 22.0f) * kDeg2Rad);
            tx_w = clampf(0.38f * evx + 0.18f * tvc_ivx_, -mt, mt);
            ty_w = clampf(0.38f * evy + 0.18f * tvc_ivy_, -mt, mt);
            float nxy = hypotf(tx_w, ty_w);
            if (nxy < 0.95f * mt) {
                tvc_ivx_ = clampf(tvc_ivx_ + evx * dt, -3.5f, 3.5f);
                tvc_ivy_ = clampf(tvc_ivy_ + evy * dt, -3.5f, 3.5f);
            } else if (nxy > mt && nxy > 1e-6f) {
                tx_w *= mt / nxy;
                ty_w *= mt / nxy;
            }
        }
        Vec3 t_des = {tx_w, ty_w, sqrtf(fmaxf(0.1f, 1.0f - tx_w * tx_w - ty_w * ty_w))};
        Vec3 err_raw = q_inv_rot(q, v_cross(neg_bz, t_des));

        float a_att = dt / (p.att_err_lpf_tau_s + dt);
        ex_att_f_ += a_att * (err_raw.x - ex_att_f_);
        ey_att_f_ += a_att * (err_raw.y - ey_att_f_);

        // 3. Torque-normalized TVC attitude PID (smooth 60 ms arm ramp after ignition)
        float r_piv = fmaxf(0.35f, p.z_m2_pivot_m - p.z_cg_land_est_m);
        float nm_per_deg = fmaxf(0.40f, r_piv * f_eff * kDeg2Rad);
        float tvc_arm = clampf(t_in_burn / 0.06f, 0.0f, 1.0f);

        if (tvc_arm > 0.0f) {
            float tau_x = p.tvc_kp_att * ex_att_f_ + p.tvc_ki_att_hs * tvc_att_ix_ - p.tvc_kd_att * wx;
            float tau_y = p.tvc_kp_att * ey_att_f_ + p.tvc_ki_att_hs * tvc_att_iy_ - p.tvc_kd_att * wy;
            out.tvc_pitch_deg = clampf(tvc_arm * ( tau_y / nm_per_deg), -p.tvc_max_deg, p.tvc_max_deg);
            out.tvc_yaw_deg   = clampf(tvc_arm * (-tau_x / nm_per_deg), -p.tvc_max_deg, p.tvc_max_deg);
        }
        if (t_in_burn > 0.20f && fabsf(out.tvc_yaw_deg)   < 0.85f * p.tvc_max_deg)
            tvc_att_ix_ = clampf(tvc_att_ix_ + ex_att_f_ * dt, -0.14f, 0.14f);
        if (t_in_burn > 0.20f && fabsf(out.tvc_pitch_deg) < 0.85f * p.tvc_max_deg)
            tvc_att_iy_ = clampf(tvc_att_iy_ + ey_att_f_ * dt, -0.14f, 0.14f);

        // 4. Cooperative minimum-phase aero flaps (taper to 0 below 1.5 m AGL)
        float fb = clampf((h_foot - 1.5f) / 2.5f, 0.0f, 1.0f);
        out.flap_x_deg    = clampf(-fb * (160.0f * ey_att_f_ + 85.0f * tvc_att_iy_ - 45.0f * wy), -p.flap_max_deg * fb, p.flap_max_deg * fb);
        out.flap_y_deg    = clampf( fb * (160.0f * ex_att_f_ + 85.0f * tvc_att_ix_ - 45.0f * wx), -p.flap_max_deg * fb, p.flap_max_deg * fb);
        out.flap_roll_deg = clampf(-2.5f * wz, -5.0f, 5.0f);

        last_tvc_p_deg_ = out.tvc_pitch_deg;
        last_tvc_y_deg_ = out.tvc_yaw_deg;
        return out;
    }

    ControlOutput step_terminal_hover(const NavState& ns, const FlightParams& p,
                                      float dt, float t_in_burn, float f_m2_raw) {
        ControlOutput out{};
        float ex = p.target_x_m - ns.pos_enu[0];
        float ey = p.target_y_m - ns.pos_enu[1];
        float vx = ns.vel_enu[0], vy = ns.vel_enu[1];
        float wx = ns.omega_f[0], wy = ns.omega_f[1];
        float h_foot = ns.h_foot_agl_m;
        float vz_use = ns.vz_landing_ms;
        float vh_now = hypotf(vx, vy);
        Quat q = {ns.q_b2w[0], ns.q_b2w[1], ns.q_b2w[2], ns.q_b2w[3]};
        Vec3 bz = q_rot(q, {0.0f, 0.0f, 1.0f});
        Vec3 neg_bz = {-bz.x, -bz.y, -bz.z};

        // Smooth continuous RHP-zero-safe LQR terminal protocol:
        // Prioritize pad centering early, then dedicate final 1.2 s strictly to braking vh -> 0 & leveling upright!
        float w_pos = clampf((2.95f - t_in_burn) / 0.65f, 0.0f, 1.0f);
        bool need_hold = (t_in_burn < 3.85f) &&
            ((w_pos > 0.05f && ns.dist_to_pad_m > 0.7f) || vh_now > 0.45f || ns.tilt_upright_deg > 3.0f);

        float v_ref = need_hold
            ? clampf(-2.0f * (h_foot - (w_pos > 0.2f ? 1.45f : 1.20f)), -2.0f, 0.50f)
            : clampf(-1.60f * (h_foot - p.settle_alt_m) - 0.45f, -1.70f, 0.05f);

        float cos_gimbal = cosf(last_tvc_p_deg_ * kDeg2Rad) * cosf(last_tvc_y_deg_ * kDeg2Rad);
        float cos_eff = fmaxf(0.84f, fmaxf(0.86f, neg_bz.z) * cos_gimbal);

        float v_err = v_ref - vz_use;
        float a_cmd = fmaxf(0.80f * kG0, kG0 + 4.4f * v_err + 1.6f * vert_iv_);
        float eff = (ns.mass_est_kg * a_cmd) / fmaxf(10.0f, f_m2_raw * cos_eff);
        float thr = clampf((eff - p.nominal_bleed_est) / (1.0f - p.nominal_bleed_est), 0.0f, 1.0f);
        if (thr > 0.02f && thr < 0.98f) {
            vert_iv_ = clampf(vert_iv_ + v_err * dt, -2.5f, 2.5f);
        }
        out.throttle_cmd = thr;

        float f_eff = fmaxf(45.0f, f_m2_raw * (p.nominal_bleed_est + (1.0f - p.nominal_bleed_est) * thr));

        float des_vx = (h_foot > 0.50f) ? w_pos * clampf(0.85f * ex, -3.0f, 3.0f) : 0.0f;
        float des_vy = (h_foot > 0.50f) ? w_pos * clampf(0.85f * ey, -3.0f, 3.0f) : 0.0f;
        float evx = des_vx - vx, evy = des_vy - vy;

        float tx_w = 0.0f, ty_w = 0.0f;
        if (h_foot > 0.25f) {
            float max_st = need_hold ? 13.0f : clampf(1.5f + 9.0f * fmaxf(0.0f, h_foot - 0.25f), 1.5f, 9.0f);
            float mt = sinf(max_st * kDeg2Rad);
            tx_w = clampf(p.term_kv_outer * evx + p.term_kiv_outer * tvc_ivx_, -mt, mt);
            ty_w = clampf(p.term_kv_outer * evy + p.term_kiv_outer * tvc_ivy_, -mt, mt);
            float nxy = hypotf(tx_w, ty_w);
            if (nxy < 0.95f * mt) {
                tvc_ivx_ = clampf(tvc_ivx_ + evx * dt, -1.5f, 1.5f);
                tvc_ivy_ = clampf(tvc_ivy_ + evy * dt, -1.5f, 1.5f);
            } else if (nxy > mt && nxy > 1e-6f) {
                tx_w *= mt / nxy;
                ty_w *= mt / nxy;
            }
        }

        Vec3 t_des = {tx_w, ty_w, sqrtf(fmaxf(0.1f, 1.0f - tx_w * tx_w - ty_w * ty_w))};
        Vec3 err_raw = q_inv_rot(q, v_cross(neg_bz, t_des));
        float a_att = dt / (p.att_err_lpf_tau_s + dt);
        ex_att_f_ += a_att * (err_raw.x - ex_att_f_);
        ey_att_f_ += a_att * (err_raw.y - ey_att_f_);

        float r_piv = fmaxf(0.35f, p.z_m2_pivot_m - p.z_cg_land_est_m);
        float nm_per_deg = fmaxf(0.42f, r_piv * f_eff * kDeg2Rad);
        float tau_x = p.tvc_kp_att * ex_att_f_ + p.tvc_ki_att_term * tvc_att_ix_ - p.tvc_kd_att * wx;
        float tau_y = p.tvc_kp_att * ey_att_f_ + p.tvc_ki_att_term * tvc_att_iy_ - p.tvc_kd_att * wy;
        out.tvc_pitch_deg = clampf( tau_y / nm_per_deg, -p.tvc_max_deg, p.tvc_max_deg);
        out.tvc_yaw_deg   = clampf(-tau_x / nm_per_deg, -p.tvc_max_deg, p.tvc_max_deg);

        if (fabsf(out.tvc_yaw_deg)   < 0.80f * p.tvc_max_deg)
            tvc_att_ix_ = clampf(tvc_att_ix_ + ex_att_f_ * dt, -0.06f, 0.06f);
        if (fabsf(out.tvc_pitch_deg) < 0.80f * p.tvc_max_deg)
            tvc_att_iy_ = clampf(tvc_att_iy_ + ey_att_f_ * dt, -0.06f, 0.06f);

        last_tvc_p_deg_ = out.tvc_pitch_deg;
        last_tvc_y_deg_ = out.tvc_yaw_deg;
        return out;
    }

    ControlOutput step_bleed_shutoff(const NavState& ns, const FlightParams& p,
                                     float f_m2_raw, bool leg_touch) {
        ControlOutput out{};
        out.throttle_cmd = 0.0f; // Blunt jaws clamped 100% shut (+58 deg)
        if (!leg_touch) {
            float f_bld = fmaxf(12.0f, f_m2_raw * p.nominal_bleed_est);
            float r_piv = fmaxf(0.35f, p.z_m2_pivot_m - p.z_cg_land_est_m);
            float nm_deg = fmaxf(0.22f, r_piv * f_bld * kDeg2Rad);
            Quat q = {ns.q_b2w[0], ns.q_b2w[1], ns.q_b2w[2], ns.q_b2w[3]};
            Vec3 bz = q_rot(q, {0.0f, 0.0f, 1.0f});
            Vec3 neg_bz = {-bz.x, -bz.y, -bz.z};
            Vec3 err_b = q_inv_rot(q, v_cross(neg_bz, {0.0f, 0.0f, 1.0f}));
            out.tvc_pitch_deg = clampf((35.0f * err_b.y - 22.0f * ns.omega_f[1]) / nm_deg, -p.tvc_max_deg, p.tvc_max_deg);
            out.tvc_yaw_deg   = clampf(-(35.0f * err_b.x - 22.0f * ns.omega_f[0]) / nm_deg, -p.tvc_max_deg, p.tvc_max_deg);
        } else {
            out.tvc_pitch_deg = 0.0f;
            out.tvc_yaw_deg   = 0.0f;
        }
        last_tvc_p_deg_ = out.tvc_pitch_deg;
        last_tvc_y_deg_ = out.tvc_yaw_deg;
        return out;
    }

private:
    float glide_ix_ = 0.0f, glide_iy_ = 0.0f;
    float att_ix_ = 0.0f, att_iy_ = 0.0f;
    float tvc_att_ix_ = 0.0f, tvc_att_iy_ = 0.0f;
    float tvc_ivx_ = 0.0f, tvc_ivy_ = 0.0f;
    float vert_iv_ = 0.0f;
    float ex_att_f_ = 0.0f, ey_att_f_ = 0.0f;
    float last_tvc_p_deg_ = 0.0f, last_tvc_y_deg_ = 0.0f;
};

} // namespace nihilo
