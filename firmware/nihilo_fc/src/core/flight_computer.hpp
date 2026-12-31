#pragma once
// ==============================================================================
// NIHILO-1 — Top-Level Deterministic Flight Computer & Safety FSM (Pure C++17)
// Identical code runs on ESP32-S3 Core 1 (200 Hz) AND inside Python SIL/HIL!
// ==============================================================================

#include "types.hpp"
#include "math_3d.hpp"
#include "params.hpp"
#include "kinematics_v62.hpp"
#include "estimator.hpp"
#include "controller.hpp"

namespace nihilo {

class FlightComputer {
public:
    FlightParams        params;
    NavigationEstimator nav;
    GncController       ctrl;

    void init(const FlightParams& cfg) {
        params = cfg;
        reset();
    }

    void reset() {
        nav.reset(params);
        ctrl.reset_all();
        mode_            = MODE_PAD_CALIBRATION;
        pending_evt_     = EVT_NONE;
        t_liftoff_       = -1.0f;
        t_stage_         = -1.0f;
        t_m2_cmd_        = -1.0f;
        cutoff_t_        = -1.0f;
        m1_attached_     = true;
        fairing_attached_= true;
        legs_deployed_   = false;
        m1_prop_est_     = kN2000WPropKg;
        m2_prop_est_     = params.k185w_prop_kg;
        liftoff_timer_   = 0.0f;
        apogee_timer_    = 0.0f;
        settle_timer_    = 0.0f;
        touch_debounce_  = 0.0f;
        tick_count_      = 0;
        bench_tvc_p_     = 0.0f;
        bench_tvc_y_     = 0.0f;
        bench_thr_       = 1.0f;
        bench_fl_x_      = 0.0f;
        bench_fl_y_      = 0.0f;
        bench_fl_r_      = 0.0f;
    }

    void set_bench_command(float tvc_p, float tvc_y, float thr,
                           float fl_x, float fl_y, float fl_r) {
        bench_tvc_p_ = clampf(tvc_p, -params.tvc_max_deg, params.tvc_max_deg);
        bench_tvc_y_ = clampf(tvc_y, -params.tvc_max_deg, params.tvc_max_deg);
        bench_thr_   = clampf(thr, 0.0f, 1.0f);
        bench_fl_x_  = clampf(fl_x, -params.flap_max_deg, params.flap_max_deg);
        bench_fl_y_  = clampf(fl_y, -params.flap_max_deg, params.flap_max_deg);
        bench_fl_r_  = clampf(fl_r, -15.0f, 15.0f);
    }

    void force_abort() {
        transition(MODE_ABORT_SAFE, EVT_ABORT_TRIGGERED);
    }

    FlightMode mode() const { return mode_; }
    const NavState& nav_state() const { return nav.st; }

    ActuatorCmd step(const RawSensorFrame& raw, float dt) {
        dt = clampf(dt, 1e-4f, 0.05f);
        tick_count_++;
        pending_evt_ = EVT_NONE;

        // Battery voltage health flag
        if (raw.vbat_v > 0.5f && raw.vbat_v < params.min_vbat_arm_v) {
            nav.st.fault_flags |= FAULT_VBAT_LOW;
        } else {
            nav.st.fault_flags &= ~FAULT_VBAT_LOW;
        }

        // Open-loop motor propellant accounting (strictly nominal curves, no world cheating)
        float f_m2_raw = 0.0f;
        float tb = -1.0f;
        if (mode_ == MODE_ASCENT_POWERED && t_liftoff_ >= 0.0f) {
            float t_asc = raw.t_s - t_liftoff_;
            if (t_asc < kN2000WBurnTimeS) {
                m1_prop_est_ = fmaxf(0.0f, kN2000WPropKg * (1.0f - t_asc / kN2000WBurnTimeS));
            } else {
                m1_prop_est_ = 0.0f;
            }
        }
        if (t_m2_cmd_ >= 0.0f) {
            tb = (raw.t_s - t_m2_cmd_) - params.m2_ign_delay_s;
            f_m2_raw = k185w_nominal_thrust(tb);
            if (f_m2_raw > 0.0f && params.k185w_impulse_ns > 1.0f) {
                m2_prop_est_ = fmaxf(0.0f, m2_prop_est_ - (f_m2_raw / params.k185w_impulse_ns) * params.k185w_prop_kg * dt);
            }
        }

        float mass_est = params.dry_mass_kg + params.k185w_empty_kg + m2_prop_est_
                       + (m1_attached_ ? (kN2000WEmptyKg + m1_prop_est_) : 0.0f)
                       + (fairing_attached_ ? params.fairing_mass_kg : 0.0f);

        // Touchdown switch debounce (15 ms)
        if (raw.leg_touch) touch_debounce_ = fminf(0.1f, touch_debounce_ + dt);
        else               touch_debounce_ = 0.0f;
        bool leg_touch_confirmed = (touch_debounce_ >= 0.015f);

        // Bench mode request (ONLY allowed on the ground before liftoff!)
        if (raw.bench_mode_req && (mode_ == MODE_PAD_CALIBRATION || mode_ == MODE_PAD_ARMED)) {
            transition(MODE_BENCH_TEST, EVT_NONE);
        } else if (!raw.bench_mode_req && mode_ == MODE_BENCH_TEST) {
            transition(MODE_PAD_CALIBRATION, EVT_NONE);
            nav.reset(params);
        }

        // Pad calibration phase
        if (mode_ == MODE_PAD_CALIBRATION) {
            if (nav.calibrate_on_pad(raw, params)) {
                transition(MODE_PAD_ARMED, EVT_PAD_LOCK);
            }
            return pack_cmd(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, false, false, false, false);
        }

        // Run 200 Hz multi-rate navigation estimator
        bool lidar_rej = nav.update(raw, dt, static_cast<uint8_t>(mode_), params, mass_est, f_m2_raw, legs_deployed_);
        if (lidar_rej && pending_evt_ == EVT_NONE) {
            pending_evt_ = EVT_LIDAR_REJECTED;
        }

        const NavState& ns = nav.st;
        Quat q = {ns.q_b2w[0], ns.q_b2w[1], ns.q_b2w[2], ns.q_b2w[3]};
        Vec3 bz = q_rot(q, {0.0f, 0.0f, 1.0f});
        float h_foot = ns.h_foot_agl_m;
        float vz_use = ns.vz_landing_ms;
        float vh_now = hypotf(ns.vel_enu[0], ns.vel_enu[1]);
        float t_mission = (t_liftoff_ >= 0.0f) ? (raw.t_s - t_liftoff_) : 0.0f;

        ControlOutput out{};
        out.throttle_cmd = 1.0f;
        bool fire_stage = false;
        bool fire_m2    = false;
        bool beacon     = false;

        switch (mode_) {
            case MODE_BENCH_TEST:
                // Pyros strictly hard-locked OFF; direct actuator commands for bench verification
                out.tvc_pitch_deg = bench_tvc_p_;
                out.tvc_yaw_deg   = bench_tvc_y_;
                out.throttle_cmd  = bench_thr_;
                out.flap_x_deg    = bench_fl_x_;
                out.flap_y_deg    = bench_fl_y_;
                out.flap_roll_deg = bench_fl_r_;
                break;

            case MODE_PAD_ARMED: {
                // Multi-sensor liftoff detection: physical arm switch + sustained >3.0 g axial accel
                Vec3 a_b = nav.map_imu_vec(params, raw.accel_b);
                bool bit_ok = ((ns.fault_flags & (FAULT_IMU_NAN | FAULT_VBAT_LOW)) == 0u);
                if (raw.arm_switch && bit_ok && (a_b.z > 3.0f * kG0 || ns.vel_enu[2] > 4.0f)) {
                    liftoff_timer_ += dt;
                    if (liftoff_timer_ >= 0.035f) {
                        t_liftoff_ = raw.t_s;
                        transition(MODE_ASCENT_POWERED, EVT_LIFTOFF);
                    }
                } else {
                    liftoff_timer_ = 0.0f;
                }
                break;
            }

            case MODE_ASCENT_POWERED: {
                // Passive fin-stabilized supersonic ascent: lock flaps & TVC strictly neutral (0 deg)
                // to prevent high-q_dyn supersonic aeroservoelastic flap flutter!
                Vec3 a_b = nav.map_imu_vec(params, raw.accel_b);
                if (t_mission > (kN2000WBurnTimeS + 0.15f) && a_b.z < 0.6f * kG0) {
                    transition(MODE_ASCENT_COAST, EVT_M1_BURNOUT);
                }
                break;
            }

            case MODE_ASCENT_COAST:
                // Hold flaps strictly neutral during supersonic/transonic coast; gentle roll damp only below 120 m/s
                if (ns.vel_enu[2] > 20.0f && ns.vel_enu[2] < 120.0f) {
                    out.flap_roll_deg = clampf(-1.2f * ns.omega_f[2], -3.0f, 3.0f);
                }
                // Multi-condition apogee vote: vz <= 1.5 m/s, alt > 200 m, min flight time > 10 s
                if (ns.vel_enu[2] <= 1.5f && ns.pos_enu[2] > 200.0f && t_mission > 10.0f) {
                    apogee_timer_ += dt;
                    if (apogee_timer_ >= 0.05f) {
                        t_stage_ = raw.t_s;
                        m1_attached_ = false;
                        fairing_attached_ = false;
                        fire_stage = true;
                        transition(MODE_APOGEE_STAGE_FLIP, EVT_APOGEE_STAGE);
                    }
                } else {
                    apogee_timer_ = 0.0f;
                }
                break;

            case MODE_APOGEE_STAGE_FLIP:
                fire_stage = ((raw.t_s - t_stage_) < 0.45f);
                // Hold flaps & TVC neutral during passive aerodynamic weathervane flip
                if (bz.z < -0.78f && ns.vel_enu[2] < -8.0f) {
                    transition(MODE_AERO_GLIDE_RETURN, EVT_FLIP_COMPLETE);
                }
                break;

            case MODE_AERO_GLIDE_RETURN:
                out = ctrl.step_aero_glide(ns, params, dt, raw.t_s - t_stage_);
                if (h_foot < 120.0f && !legs_deployed_) {
                    legs_deployed_ = true;
                    pending_evt_ = EVT_LEG_DEPLOY;
                }
                if (h_foot < 160.0f && vz_use < -5.0f) {
                    float h_end = GncController::predict_stop_alt(
                        params, h_foot, vz_use, mass_est, -1.0f, params.hoverslam_nom_thr);
                    if (h_end <= 0.50f && h_foot > 12.0f) {
                        t_m2_cmd_ = raw.t_s;
                        fire_m2 = true;
                        transition(MODE_HOVERSLAM_PID, EVT_M2_IGNITE);
                    }
                }
                break;

            case MODE_HOVERSLAM_PID:
                legs_deployed_ = true;
                fire_m2 = (tb < 0.35f);
                out = ctrl.step_hoverslam(ns, params, dt, tb, f_m2_raw);
                if (h_foot <= 2.40f && tb > 1.2f && vz_use > -5.5f) {
                    transition(MODE_TERMINAL_HOVER_LQR, EVT_TERMINAL_HOVER);
                } else if (leg_touch_confirmed && tb > 0.8f) {
                    cutoff_t_ = raw.t_s;
                    transition(MODE_BLEED_SHUTOFF_SETTLE, EVT_BLEED_SHUTOFF);
                }
                break;

            case MODE_TERMINAL_HOVER_LQR:
                legs_deployed_ = true;
                settle_timer_ += dt;
                out = ctrl.step_terminal_hover(ns, params, dt, tb, f_m2_raw);
                {
                    bool safe_envelope = (h_foot <= params.settle_alt_m && vz_use > -1.7f &&
                                          ns.tilt_upright_deg < params.max_tilt_shutoff_d &&
                                          vh_now < params.max_vh_shutoff_ms);
                    bool motor_near_tail = (f_m2_raw < mass_est * kG0 * 1.06f);
                    if (safe_envelope || leg_touch_confirmed || motor_near_tail || settle_timer_ > 3.10f) {
                        cutoff_t_ = raw.t_s;
                        transition(MODE_BLEED_SHUTOFF_SETTLE, EVT_BLEED_SHUTOFF);
                    }
                }
                break;

            case MODE_BLEED_SHUTOFF_SETTLE:
                legs_deployed_ = true;
                out = ctrl.step_bleed_shutoff(ns, params, f_m2_raw, leg_touch_confirmed);
                if (leg_touch_confirmed && fabsf(vz_use) < 0.25f && vh_now < 0.45f &&
                    (raw.t_s - cutoff_t_) > 0.65f) {
                    transition(MODE_LANDED_SAFE, EVT_LANDED_SAFE);
                }
                break;

            case MODE_LANDED_SAFE:
                legs_deployed_ = true;
                out.throttle_cmd = 0.0f;
                beacon = (((tick_count_ / 100u) % 4u) == 0u);
                break;

            case MODE_ABORT_SAFE:
            default:
                // Pyros hard-safed; jaws shut if M2 was lit, neutral gimbal
                out.throttle_cmd = (t_m2_cmd_ >= 0.0f) ? 0.0f : 1.0f;
                beacon = (((tick_count_ / 50u) % 2u) == 0u);
                break;
        }

        return pack_cmd(out.tvc_pitch_deg, out.tvc_yaw_deg, out.throttle_cmd,
                        out.flap_x_deg, out.flap_y_deg, out.flap_roll_deg,
                        fire_stage, fire_m2, legs_deployed_, beacon);
    }

private:
    void transition(FlightMode next, FlightEvent evt) {
        if (mode_ == next) return;
        mode_ = next;
        pending_evt_ = evt;
        ctrl.reset_phase_integrators();
        settle_timer_ = 0.0f;
    }

    ActuatorCmd pack_cmd(float tvc_p, float tvc_y, float thr,
                         float fl_x, float fl_y, float fl_r,
                         bool fire_stage, bool fire_m2, bool deploy_legs, bool beacon) {
        VesperIKResult ik = solve_vesper_v62_all(params, tvc_p, tvc_y, thr, fl_x, fl_y, fl_r);
        if (ik.heim_max_deg > 22.0f) {
            nav.st.fault_flags |= FAULT_HEIM_LIMIT;
        } else {
            nav.st.fault_flags &= ~FAULT_HEIM_LIMIT;
        }
        ActuatorCmd cmd{};
        cmd.mode             = static_cast<uint8_t>(mode_);
        cmd.event_code       = static_cast<uint8_t>(pending_evt_);
        cmd.fire_stage_pyro  = fire_stage ? 1 : 0;
        cmd.fire_m2_igniter  = fire_m2 ? 1 : 0;
        cmd.deploy_legs      = deploy_legs ? 1 : 0;
        cmd.recovery_beacon  = beacon ? 1 : 0;
        cmd.tvc_pitch_deg    = ik.tvc_p_clamped_deg;
        cmd.tvc_yaw_deg      = ik.tvc_y_clamped_deg;
        cmd.throttle_cmd     = clampf(thr, 0.0f, 1.0f);
        cmd.flap_x_deg       = clampf(fl_x, -params.flap_max_deg, params.flap_max_deg);
        cmd.flap_y_deg       = clampf(fl_y, -params.flap_max_deg, params.flap_max_deg);
        cmd.flap_roll_deg    = clampf(fl_r, -15.0f, 15.0f);
        cmd.horn1_delta_deg  = ik.horn1_delta_deg;
        cmd.horn2_delta_deg  = ik.horn2_delta_deg;
        cmd.heim_max_deg     = ik.heim_max_deg;
        cmd.jaw_horn_deg     = ik.jaw_horn_deg;
        cmd.pwm_tvc_pitch_us = ik.pwm_tvc_p_us;
        cmd.pwm_tvc_yaw_us   = ik.pwm_tvc_y_us;
        cmd.pwm_jaw1_us      = ik.pwm_jaw1_us;
        cmd.pwm_jaw2_us      = ik.pwm_jaw2_us;
        cmd.pwm_flap_px_us   = ik.pwm_flap_px_us;
        cmd.pwm_flap_py_us   = ik.pwm_flap_py_us;
        cmd.pwm_flap_nx_us   = ik.pwm_flap_nx_us;
        cmd.pwm_flap_ny_us   = ik.pwm_flap_ny_us;
        return cmd;
    }

    FlightMode  mode_ = MODE_PAD_CALIBRATION;
    FlightEvent pending_evt_ = EVT_NONE;
    float t_liftoff_ = -1.0f;
    float t_stage_   = -1.0f;
    float t_m2_cmd_  = -1.0f;
    float cutoff_t_  = -1.0f;
    bool  m1_attached_      = true;
    bool  fairing_attached_ = true;
    bool  legs_deployed_    = false;
    float m1_prop_est_      = kN2000WPropKg;
    float m2_prop_est_      = 0.827f;
    float liftoff_timer_    = 0.0f;
    float apogee_timer_     = 0.0f;
    float settle_timer_     = 0.0f;
    float touch_debounce_   = 0.0f;
    uint32_t tick_count_    = 0;

    float bench_tvc_p_ = 0.0f, bench_tvc_y_ = 0.0f, bench_thr_ = 1.0f;
    float bench_fl_x_ = 0.0f, bench_fl_y_ = 0.0f, bench_fl_r_ = 0.0f;
};

} // namespace nihilo
