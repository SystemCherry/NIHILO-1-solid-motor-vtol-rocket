"""NIHILO-1 Full 6-DOF Rigid-Body Flight Plant (RK4 Integrator + VESPER v6.2 FK + Raw Sensors).
Drives the EXACT C++17 ESP32-S3 firmware via NativeCSIL or ESP32SerialHIL."""

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .actuators import HardwareServoModel
from .aerodynamics import compute_aero_forces_torques
from .environment import G0, ROCKETPY_ACTIVE, HiddenWorldEnvironment, atmosphere, clamp
from .fc_bridge import MODE_NAMES, NativeCSIL
from .propulsion import MotorCurve
from .sensors import RawSensorSuite, SensorImperfections

# Exact NIHILO-1 CAD geometry (matches cad/nihilo_1/ 1:1)
Z_AFT_CONTACT = -0.058
LEG_R_HINGE = 0.080
LEG_Z_HINGE = 2.060
LEG_LENGTH = 0.480
LEG_STOWED_DEG = -5.5
LEG_DEPLOYED_DEG = 58.0
LEG_ANGLES_RAD = [math.radians(a) for a in (45.0, 135.0, 225.0, 315.0)]
SENSOR_Z_BODY = 2.050


def v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def v_sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def v_scale(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def v_dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def v_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def v_norm(a): return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def q_norm(q):
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n) if n > 1e-12 else (1.0, 0.0, 0.0, 0.0)


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def q_conj(q): return (q[0], -q[1], -q[2], -q[3])
def q_rot_vec(q, v):
    r = q_mul(q_mul(q, (0.0, v[0], v[1], v[2])), q_conj(q))
    return (r[1], r[2], r[3])
def q_inv_rot_vec(q, v): return q_rot_vec(q_conj(q), v)


def q_from_axis_angle(axis, ang_rad):
    n = v_norm(axis)
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    s = math.sin(0.5 * ang_rad) / n
    return q_norm((math.cos(0.5 * ang_rad), axis[0] * s, axis[1] * s, axis[2] * s))


def leg_foot_body(ang_rad: float, leg_deg: float, z_cg: float) -> Tuple[float, float, float]:
    lr = math.radians(leg_deg)
    r_tip = LEG_R_HINGE + LEG_LENGTH * math.sin(lr)
    z_tip = LEG_Z_HINGE + LEG_LENGTH * math.cos(lr)
    return (r_tip * math.cos(ang_rad), r_tip * math.sin(ang_rad), z_tip - z_cg)


@dataclass
class PlantOverrides:
    """Real-world hardware imperfection & fault-injection knobs."""
    wind_scale: float = 1.0
    gust_scale: float = 1.0
    tvc_backlash_deg: float = 0.25       # Half-width mechanical horn backlash (deg) -> ~0.05 deg gimbal slack
    tvc_resolution_deg: float = 0.15     # Servo PWM/encoder step resolution (deg)
    m2_impulse_scale: float = 1.0
    m2_burn_rate_scale: float = 1.0
    m2_igniter_delay_s: float = 0.15
    m2_misalign_x_deg: float = 0.0
    m2_misalign_y_deg: float = 0.0
    m2_roll_swirl_nm_per_n: float = 0.0
    fin_cant_deg: float = 0.0
    sensors: SensorImperfections = field(default_factory=SensorImperfections)
    fc_params: Dict[str, float] = field(default_factory=dict)


def run_flight_test(
    cfg: dict,
    motors: Dict[str, MotorCurve],
    seed: Optional[int] = None,
    overrides: Optional[PlantOverrides] = None,
    fc_bridge=None,
    record_frames: bool = True,
) -> Tuple[dict, dict]:
    """Runs a complete end-to-end 6-DOF flight test from pad calibration to touchdown."""
    ov = overrides or PlantOverrides()
    env_cfg = cfg["earth_environment"]
    rc = cfg["rocket_inputs"]
    pc = cfg["pid_landing_protocol"]

    m1 = motors[rc["launch_motor_id"]]
    m2 = motors[rc["landing_motor_id"]].with_dispersion(
        impulse_scale=ov.m2_impulse_scale,
        burn_rate_scale=ov.m2_burn_rate_scale,
        misalign_x_deg=ov.m2_misalign_x_deg,
        misalign_y_deg=ov.m2_misalign_y_deg,
        roll_swirl_nm_per_n=ov.m2_roll_swirl_nm_per_n,
    )

    world = HiddenWorldEnvironment(env_cfg, seed=seed, wind_scale=ov.wind_scale, gust_scale=ov.gust_scale)
    sensors = RawSensorSuite(ov.sensors, seed=(world.seed * 7919) + 1337, qnh_offset_pa=world.pad_qnh_offset_pa)

    owns_fc = fc_bridge is None
    fc = NativeCSIL(param_overrides=ov.fc_params) if owns_fc else fc_bridge

    try:
        return _simulate_loop(cfg, rc, env_cfg, pc, m1, m2, world, sensors, fc, ov, record_frames)
    finally:
        if owns_fc:
            fc.close()


def _simulate_loop(cfg, rc, env_cfg, pc, m1, m2, world, sensors, fc, ov: PlantOverrides, record_frames: bool):
    # Pad initial orientation along 6.0 m launch rail
    rail_tilt = math.radians(env_cfg["launch_rail_tilt_deg"])
    rail_az = math.radians(env_cfg["launch_rail_azimuth_deg"])
    q = q_from_axis_angle((-math.sin(rail_az), math.cos(rail_az), 0.0), rail_tilt)

    m_init = rc["dry_mass_kg"] + rc["fairing_mass_kg"] + m1.loaded_mass_kg + m2.loaded_mass_kg
    z_cg_0 = (
        rc["dry_mass_kg"] * rc["z_dry_cg_m"]
        + m1.loaded_mass_kg * rc["z_m1_cg_m"]
        + m2.loaded_mass_kg * rc["z_m2_cg_m"]
        + rc["fairing_mass_kg"] * rc["z_fairing_cg_m"]
    ) / m_init

    rim_pts_b = [(0.042 * math.cos(a), 0.042 * math.sin(a), Z_AFT_CONTACT - z_cg_0) for a in LEG_ANGLES_RAD]
    pos = (0.0, 0.0, -min(q_rot_vec(q, rp)[2] for rp in rim_pts_b))
    vel = (0.0, 0.0, 0.0)
    omega_b = (0.0, 0.0, 0.0)
    acc_w_prev = (0.0, 0.0, 0.0)
    alpha_b_prev = (0.0, 0.0, 0.0)

    m1_attached = True
    fairing_attached = True
    m1_prop = m1.propellant_mass_kg
    m2_prop = m2.propellant_mass_kg
    m1_imp = m1.total_impulse_ns
    m2_imp = m2.total_impulse_ns

    # 400 Hz physics (RK4), 200 Hz C++17 Flight Computer!
    dt = 0.0025
    fc_dt = 1.0 / 200.0
    next_fc_t = 0.0
    dt_log = 1.0 / 24.0
    next_log_t = 0.0
    t_pad_cal_s = 1.15  # 1.15 s pad calibration before M1 ignition!

    delay_steps = max(1, int(round(rc.get("servo_delay_s", 0.008) / dt)))
    # VESPER v6.2 Fixed-Servo Horn Actuators (simulated in actual servo-horn space -> FK -> gimbal!)
    # Mechanical leverage ratio ~5.0:1 (horn ±40 deg -> gimbal ±8 deg)
    horn_vmax = rc["tvc_gimbal_rate_dps"] * 5.0
    horn_amax = rc.get("tvc_gimbal_accel_dps2", 2200.0) * 5.0
    act_horn1 = HardwareServoModel(0.0, rc.get("tvc_servo_wn_rads", 52.0), rc.get("tvc_servo_zeta", 0.80),
                                   horn_vmax, horn_amax, delay_steps,
                                   resolution=ov.tvc_resolution_deg, backlash_half=ov.tvc_backlash_deg, pwm_period_s=1.0/333.0)
    act_horn2 = HardwareServoModel(0.0, rc.get("tvc_servo_wn_rads", 52.0), rc.get("tvc_servo_zeta", 0.80),
                                   horn_vmax, horn_amax, delay_steps,
                                   resolution=ov.tvc_resolution_deg, backlash_half=ov.tvc_backlash_deg, pwm_period_s=1.0/333.0)
    act_thr = HardwareServoModel(1.0, rc.get("throttle_servo_wn_rads", 48.0), 0.80,
                                 rc["throttle_servo_rate_dps"] / 78.0, rc.get("throttle_servo_accel_dps2", 5000.0) / 78.0,
                                 delay_steps, resolution=0.002, backlash_half=0.003, pwm_period_s=1.0/333.0)
    act_flx = HardwareServoModel(0.0, 50.0, 0.80, rc["flap_servo_rate_dps"], rc.get("flap_servo_accel_dps2", 20000.0),
                                 delay_steps, resolution=0.15, backlash_half=0.15, pwm_period_s=1.0/200.0)
    act_fly = HardwareServoModel(0.0, 50.0, 0.80, rc["flap_servo_rate_dps"], rc.get("flap_servo_accel_dps2", 20000.0),
                                 delay_steps, resolution=0.15, backlash_half=0.15, pwm_period_s=1.0/200.0)
    act_flr = HardwareServoModel(0.0, 50.0, 0.80, rc["flap_servo_rate_dps"], rc.get("flap_servo_accel_dps2", 20000.0),
                                 delay_steps, resolution=0.15, backlash_half=0.15, pwm_period_s=1.0/200.0)

    flap_x = flap_y = flap_roll = 0.0
    tvc_pitch = tvc_yaw = 0.0
    heim_actual = 0.0
    throttle_act = 1.0
    leg_deg = LEG_STOWED_DEG
    fairing_body = m1_body = None

    last_cmd = None
    last_nav = None
    t_m1_ign = t_pad_cal_s
    t_m2_ign_cmd = -1.0
    stage_fired = False
    t_landed = -1.0

    # Metrics & estimator RMSE accumulators
    t = 0.0
    apogee_m = 0.0
    apogee_xy = (0.0, 0.0)
    max_mach = 0.0
    touchdown_t = -1.0
    touchdown_vz = 0.0
    touchdown_vh = 0.0
    max_tvc_used = 0.0
    max_heim_used = 0.0
    max_wind_seen = 0.0
    min_foot_z_ever = 999.0
    m2_bleed_thrust_at_cutoff = 0.0
    leg_bearing_weight = False
    lidar_rejections = 0

    est_pos_err_sq = 0.0
    est_vel_err_sq = 0.0
    est_att_err_sq = 0.0
    est_samples = 0
    frames: List[Dict] = []

    while t < 185.0:
        world.step(dt)
        m_m1 = (m1.empty_mass_kg + m1_prop) if m1_attached else 0.0
        m_m2 = m2.empty_mass_kg + m2_prop
        m_fair = rc["fairing_mass_kg"] if fairing_attached else 0.0
        mass = rc["dry_mass_kg"] + m_m1 + m_m2 + m_fair
        z_cg = (
            rc["dry_mass_kg"] * rc["z_dry_cg_m"]
            + m_m1 * rc["z_m1_cg_m"]
            + m_m2 * rc["z_m2_cg_m"]
            + m_fair * rc["z_fairing_cg_m"]
        ) / mass
        I_trans = (
            rc["dry_mass_kg"] * (0.38 + (rc["z_dry_cg_m"] - z_cg) ** 2)
            + m_m1 * (0.09 + (rc["z_m1_cg_m"] - z_cg) ** 2)
            + m_m2 * (0.03 + (rc["z_m2_cg_m"] - z_cg) ** 2)
            + m_fair * (0.04 + (rc["z_fairing_cg_m"] - z_cg) ** 2)
        )
        I_roll = 0.5 * mass * (rc["diameter_m"] * 0.5) ** 2

        min_foot_z = min(v_add(pos, q_rot_vec(q, leg_foot_body(a, leg_deg, z_cg)))[2] for a in LEG_ANGLES_RAD)

        # Current motor thrust for raw sensor vibration model
        f_m1_now = m1.thrust_at(t - t_m1_ign) if (t >= t_m1_ign and m1_attached) else 0.0
        f_m2_now = 0.0
        if t_m2_ign_cmd >= 0.0:
            f_m2_now = m2.thrust_at((t - t_m2_ign_cmd) - ov.m2_igniter_delay_s)

        # ---- 200 Hz ISOLATED C++17 FLIGHT COMPUTER TICK (RAW SENSORS ONLY!) ----
        if t + 1e-9 >= next_fc_t:
            next_fc_t += fc_dt
            _, a_s_now, _ = atmosphere(pos[2])
            mach_now = v_norm(v_sub(vel, world.wind_at(pos[2]))) / max(1.0, a_s_now)
            servo_load = clamp((abs(tvc_pitch) + abs(tvc_yaw)) / 12.0 + (0.4 if f_m2_now > 10.0 else 0.0), 0.0, 1.0)
            raw = sensors.sample(
                t_s=t, pos_w=pos, vel_w=vel, acc_w_true=acc_w_prev,
                q_b2w=q, omega_b=omega_b, alpha_b=alpha_b_prev, z_cg=z_cg,
                mach=mach_now, thrust_n=f_m1_now + f_m2_now, m2_burning=(f_m2_now > 5.0),
                leg_touch=leg_bearing_weight, arm_switch=True, servo_load_01=servo_load,
            )
            last_cmd, last_nav = fc.step(raw, fc_dt)
            if last_cmd.event_code == 14:  # EVT_LIDAR_REJECTED
                lidar_rejections += 1

            # Handle discrete pyro & staging commands
            if last_cmd.fire_stage_pyro and not stage_fired:
                stage_fired = True
                fairing_attached = False
                m1_attached = False
                bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
                fairing_body = {"pos": v_add(pos, v_scale(bz_w, 1.2)), "vel": v_add(vel, v_scale(bz_w, 5.5)), "q": q, "omega": (0.8, -0.5, 0.3)}
                m1_body = {"pos": v_add(pos, v_scale(bz_w, -1.0)), "vel": v_add(vel, v_scale(bz_w, -4.5)), "q": q, "omega": (-0.4, 0.6, 0.2)}
                omega_b = (omega_b[0] + 0.20, omega_b[1] - 0.14, omega_b[2])

            if last_cmd.fire_m2_igniter and t_m2_ign_cmd < 0.0:
                t_m2_ign_cmd = t

            if last_cmd.mode == 9 and t_landed < 0.0:  # MODE_LANDED_SAFE
                t_landed = t

            # Track estimator accuracy vs ground truth (in flight)
            if last_cmd.mode >= 2 and last_cmd.mode <= 8:
                ep = math.sqrt((last_nav.pos_enu[0] - pos[0])**2 + (last_nav.pos_enu[1] - pos[1])**2 + (last_nav.pos_enu[2] - pos[2])**2)
                ev = math.sqrt((last_nav.vel_enu[0] - vel[0])**2 + (last_nav.vel_enu[1] - vel[1])**2 + (last_nav.vel_enu[2] - vel[2])**2)
                q_e = (last_nav.q_b2w[0], last_nav.q_b2w[1], last_nav.q_b2w[2], last_nav.q_b2w[3])
                dot_q = clamp(abs(q[0]*q_e[0] + q[1]*q_e[1] + q[2]*q_e[2] + q[3]*q_e[3]), 0.0, 1.0)
                ang_err_deg = math.degrees(2.0 * math.acos(dot_q))
                est_pos_err_sq += ep * ep
                est_vel_err_sq += ev * ev
                est_att_err_sq += ang_err_deg * ang_err_deg
                est_samples += 1

        mode_id = last_cmd.mode if last_cmd is not None else 0
        state_name = MODE_NAMES[mode_id] if mode_id < len(MODE_NAMES) else "UNKNOWN"

        # ---- REALISTIC SERVO + VESPER v6.2 FORWARD KINEMATICS ----
        vbat_scale = clamp((8.25 - 0.55 * (0.4 if f_m2_now > 10.0 else 0.0)) / 8.2, 0.85, 1.02)
        target_leg_deg = LEG_DEPLOYED_DEG if (last_cmd and last_cmd.deploy_legs) else LEG_STOWED_DEG
        leg_deg += clamp(target_leg_deg - leg_deg, -110.0 * dt, 110.0 * dt)

        fmax_lim = rc["flap_max_deg"]
        flap_x = act_flx.step(last_cmd.flap_x_deg if last_cmd else 0.0, dt, -fmax_lim, fmax_lim, vbat_scale)
        flap_y = act_fly.step(last_cmd.flap_y_deg if last_cmd else 0.0, dt, -fmax_lim, fmax_lim, vbat_scale)
        flap_roll = act_flr.step(last_cmd.flap_roll_deg if last_cmd else 0.0, dt, -15.0, 15.0, vbat_scale)

        # Simulate physical fixed-servo horns with quantization & backlash -> exact VESPER v6.2 FK!
        h1_act = act_horn1.step(last_cmd.horn1_delta_deg if last_cmd else 0.0, dt, -52.0, 52.0, vbat_scale)
        h2_act = act_horn2.step(last_cmd.horn2_delta_deg if last_cmd else 0.0, dt, -52.0, 52.0, vbat_scale)
        tvc_pitch, tvc_yaw, heim_actual = fc.solve_v62_fk(h1_act, h2_act)
        gm = math.hypot(tvc_pitch, tvc_yaw)
        gmax_lim = rc["tvc_gimbal_max_deg"]
        if gm > gmax_lim:
            tvc_pitch *= gmax_lim / gm
            tvc_yaw *= gmax_lim / gm
            gm = gmax_lim
        max_tvc_used = max(max_tvc_used, gm)
        max_heim_used = max(max_heim_used, heim_actual)

        throttle_act = act_thr.step(last_cmd.throttle_cmd if last_cmd else 1.0, dt, 0.0, 1.0, vbat_scale)

        # ---- PROPULSION + 18-20% RANDOMIZED BLEED + MISALIGNMENT + SWIRL ----
        f_m1_raw = 0.0
        f_m2_raw = 0.0
        f_m2_actual_mag = 0.0
        bleed_now = world.sample_bleed_fraction(record=False)
        f_thrust_b = (0.0, 0.0, 0.0)
        tau_thrust_b = (0.0, 0.0, 0.0)

        if t >= t_m1_ign and m1_attached:
            f_m1_raw = m1.thrust_at(t - t_m1_ign)
            if f_m1_raw > 0.0:
                m1_prop = max(0.0, m1_prop - (f_m1_raw / m1_imp) * m1.propellant_mass_kg * dt)
            f_thrust_b = (0.0, 0.0, f_m1_raw)
        elif t_m2_ign_cmd >= 0.0 and mode_id != 9:
            t_b = (t - t_m2_ign_cmd) - ov.m2_igniter_delay_s
            f_m2_raw = m2.thrust_at(t_b)
            if f_m2_raw > 0.0:
                m2_prop = max(0.0, m2_prop - (f_m2_raw / m2_imp) * m2.propellant_mass_kg * dt)
                bleed_now = world.sample_bleed_fraction(record=(throttle_act < 0.05))
                eff_axial = bleed_now + (1.0 - bleed_now) * throttle_act
                f_m2_actual_mag = f_m2_raw * eff_axial
                if mode_id == 8 and throttle_act <= 0.02 and m2_bleed_thrust_at_cutoff == 0.0:
                    m2_bleed_thrust_at_cutoff = f_m2_actual_mag

                pr = math.radians(tvc_pitch + m2.thrust_misalign_x_deg)
                yr = math.radians(tvc_yaw + m2.thrust_misalign_y_deg)
                sx, sy = math.sin(pr), math.sin(yr)
                cz = math.sqrt(max(0.1, 1.0 - sx * sx - sy * sy))
                f_thrust_b = (f_m2_actual_mag * sx, f_m2_actual_mag * sy, -f_m2_actual_mag * cz)
                tau_piv = v_cross((0.0, 0.0, rc["z_m2_pivot_m"] - z_cg), f_thrust_b)
                tau_thrust_b = (tau_piv[0], tau_piv[1], tau_piv[2] + f_m2_actual_mag * m2.roll_swirl_nm_per_n)

        # ---- HELPER: RIGID-BODY DERIVATIVES FOR RK4 ----
        rho, a_sound, _ = atmosphere(pos[2])
        wind_w = world.wind_at(pos[2])
        max_wind_seen = max(max_wind_seen, math.hypot(wind_w[0], wind_w[1]))
        descending_att = (mode_id >= 4 and mode_id <= 8)
        on_pad_cal = (t < t_m1_ign)
        legs_dep_flag = bool(last_cmd and last_cmd.deploy_legs)

        def eval_derivs(p_st, v_st, q_st, w_st):
            if on_pad_cal:
                return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0, 0.0, 0.0

            v_air_b = q_inv_rot_vec(q_st, v_sub(v_st, wind_w))
            if mode_id != 9:
                f_aero_b, tau_aero_b, m_loc = compute_aero_forces_torques(
                    rc, v_air_b, w_st, rho, a_sound, z_cg,
                    flap_x, flap_y, flap_roll, fairing_attached, legs_dep_flag, descending_att,
                    fin_cant_deg=ov.fin_cant_deg,
                )
            else:
                f_aero_b, tau_aero_b, m_loc = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0

            # 4-leg shock-strut spring-damper contact
            f_con_w = (0.0, 0.0, 0.0)
            t_con_b = (0.0, 0.0, 0.0)
            l_touch = 0
            tot_fn = 0.0
            if t > (t_m1_ign + 5.0) and p_st[2] < 5.0:
                for a in LEG_ANGLES_RAD:
                    rf_b = leg_foot_body(a, leg_deg, z_cg)
                    pf_w = v_add(p_st, q_rot_vec(q_st, rf_b))
                    if pf_w[2] < 0.0:
                        l_touch += 1
                        vf_w = v_add(v_st, q_rot_vec(q_st, v_cross(w_st, rf_b)))
                        fn = max(0.0, -5500.0 * pf_w[2] - 380.0 * vf_w[2])
                        tot_fn += fn
                        fx = clamp(-200.0 * vf_w[0], -0.65 * fn, 0.65 * fn)
                        fy = clamp(-200.0 * vf_w[1], -0.65 * fn, 0.65 * fn)
                        f_con_w = v_add(f_con_w, (fx, fy, fn))
                        t_con_b = v_add(t_con_b, v_cross(rf_b, q_inv_rot_vec(q_st, (fx, fy, fn))))
                for a in LEG_ANGLES_RAD:
                    ra_b = (0.095 * math.cos(a), 0.095 * math.sin(a), 0.0 - z_cg)
                    pa_w = v_add(p_st, q_rot_vec(q_st, ra_b))
                    if pa_w[2] < 0.0:
                        va_w = v_add(v_st, q_rot_vec(q_st, v_cross(w_st, ra_b)))
                        fn = max(0.0, -5500.0 * pa_w[2] - 380.0 * va_w[2])
                        fx = clamp(-200.0 * va_w[0], -0.65 * fn, 0.65 * fn)
                        fy = clamp(-200.0 * va_w[1], -0.65 * fn, 0.65 * fn)
                        f_con_w = v_add(f_con_w, (fx, fy, fn))
                        t_con_b = v_add(t_con_b, v_cross(ra_b, q_inv_rot_vec(q_st, (fx, fy, fn))))

            f_tot_w = v_add(v_add(q_rot_vec(q_st, v_add(f_thrust_b, f_aero_b)), f_con_w), (0.0, 0.0, -mass * G0))
            acc_w = v_scale(f_tot_w, 1.0 / mass)

            # 6.0 m launch rail constraint during initial liftoff
            rail_dist = v_norm(p_st)
            if (t - t_m1_ign) < 4.0 and m1_attached and rail_dist < env_cfg["launch_rail_length_m"]:
                bz_w = q_rot_vec(q_st, (0.0, 0.0, 1.0))
                a_along = v_dot(acc_w, bz_w)
                acc_w = v_scale(bz_w, max(0.0, a_along)) if (a_along > 0.0 or v_norm(v_st) >= 0.01) else (0.0, 0.0, 0.0)
                tau_b = (0.0, 0.0, 0.0)
            else:
                tau_b = v_add(v_add(tau_thrust_b, tau_aero_b), t_con_b)

            # Full Euler rotational equation: I * dw/dt = tau - w x (I * w)
            Iw = (I_trans * w_st[0], I_trans * w_st[1], I_roll * w_st[2])
            gyro_t = v_cross(w_st, Iw)
            alpha_b = (
                (tau_b[0] - gyro_t[0]) / I_trans,
                (tau_b[1] - gyro_t[1]) / I_trans,
                (tau_b[2] - gyro_t[2]) / I_roll,
            )
            dq = q_mul(q_st, (0.0, 0.5 * w_st[0], 0.5 * w_st[1], 0.5 * w_st[2]))
            return v_st, acc_w, dq, alpha_b, l_touch, tot_fn, m_loc

        # ---- RK4 INTEGRATION STEP ----
        dp1, dv1, dq1, dw1, lt1, fn1, mach_step = eval_derivs(pos, vel, q, omega_b)
        max_mach = max(max_mach, mach_step)
        acc_w_prev = dv1
        alpha_b_prev = dw1

        if not on_pad_cal:
            h2 = 0.5 * dt
            p2 = v_add(pos, v_scale(dp1, h2))
            v2 = v_add(vel, v_scale(dv1, h2))
            q2 = q_norm(tuple(q[i] + dq1[i] * h2 for i in range(4)))
            w2 = v_add(omega_b, v_scale(dw1, h2))
            dp2, dv2, dq2, dw2, _, _, _ = eval_derivs(p2, v2, q2, w2)

            p3 = v_add(pos, v_scale(dp2, h2))
            v3 = v_add(vel, v_scale(dv2, h2))
            q3 = q_norm(tuple(q[i] + dq2[i] * h2 for i in range(4)))
            w3 = v_add(omega_b, v_scale(dw2, h2))
            dp3, dv3, dq3, dw3, _, _, _ = eval_derivs(p3, v3, q3, w3)

            p4 = v_add(pos, v_scale(dp3, dt))
            v4 = v_add(vel, v_scale(dv3, dt))
            q4 = q_norm(tuple(q[i] + dq3[i] * dt for i in range(4)))
            w4 = v_add(omega_b, v_scale(dw3, dt))
            dp4, dv4, dq4, dw4, _, _, _ = eval_derivs(p4, v4, q4, w4)

            c6 = dt / 6.0
            pos = tuple(pos[i] + c6 * (dp1[i] + 2.0 * dp2[i] + 2.0 * dp3[i] + dp4[i]) for i in range(3))
            vel = tuple(vel[i] + c6 * (dv1[i] + 2.0 * dv2[i] + 2.0 * dv3[i] + dv4[i]) for i in range(3))
            q = q_norm(tuple(q[i] + c6 * (dq1[i] + 2.0 * dq2[i] + 2.0 * dq3[i] + dq4[i]) for i in range(4)))
            omega_b = tuple(omega_b[i] + c6 * (dw1[i] + 2.0 * dw2[i] + 2.0 * dw3[i] + dw4[i]) for i in range(3))
            if mode_id == 9:
                omega_b = v_scale(omega_b, 0.990)

        if t > (t_m1_ign + 5.0):
            min_foot_z_ever = min(min_foot_z_ever, min_foot_z)
        leg_bearing_weight = (lt1 >= 1) and (fn1 > 0.15 * mass * G0)
        if leg_bearing_weight and touchdown_t < 0.0:
            touchdown_t = t
            touchdown_vz = vel[2]
            touchdown_vh = math.hypot(vel[0], vel[1])

        # Jettisoned stages
        for sub, sub_cd, sub_area, sub_m in [(fairing_body, 1.1, 0.050, rc["fairing_mass_kg"]), (m1_body, 1.2, 0.042, m1.empty_mass_kg)]:
            if sub is not None and sub["pos"][2] > 0.0:
                sr, _, _ = atmosphere(sub["pos"][2])
                sv_air = v_sub(sub["vel"], wind_w)
                fd = v_scale(sv_air, -0.5 * sr * sub_cd * sub_area * v_norm(sv_air) / sub_m)
                sub["vel"] = v_add(sub["vel"], v_scale(v_add(fd, (0.0, 0.0, -G0)), dt))
                sub["pos"] = v_add(sub["pos"], v_scale(sub["vel"], dt))
                if sub["pos"][2] < 0.0:
                    sub["pos"] = (sub["pos"][0], sub["pos"][1], 0.0)
                    sub["vel"] = (0.0, 0.0, 0.0)

        if pos[2] > apogee_m:
            apogee_m = pos[2]
            apogee_xy = (pos[0], pos[1])

        if record_frames and (t + 1e-9 >= next_log_t):
            next_log_t += dt_log
            frames.append({
                "t": round(t, 3), "state": state_name,
                "pos": [round(c, 3) for c in pos],
                "vel": [round(c, 2) for c in vel],
                "q": [round(c, 5) for c in q],
                "bz_z": round(q_rot_vec(q, (0.0, 0.0, 1.0))[2], 3),
                "z_cg": round(z_cg, 3), "mass": round(mass, 3), "mach": round(mach_step, 3),
                "f_m1": round(f_m1_raw, 1), "f_m2_raw": round(f_m2_raw, 1),
                "f_m2_actual": round(f_m2_actual_mag, 1),
                "tvc_deg": [round(tvc_pitch, 2), round(tvc_yaw, 2)],
                "heim_deg": round(heim_actual, 2),
                "throttle_pct": round(throttle_act * 100.0, 1),
                "bleed_pct": round(bleed_now * 100.0, 2),
                "flaps": [round(flap_x, 1), round(flap_y, 1), round(flap_roll, 1)],
                "wind": [round(wind_w[0], 2), round(wind_w[1], 2)],
                "leg_deg": round(leg_deg, 1),
                "h_foot_agl": round(min_foot_z, 3),
                "est_pos": [round(last_nav.pos_enu[i], 3) for i in range(3)] if last_nav else [0.0, 0.0, 0.0],
                "est_vel": [round(last_nav.vel_enu[i], 2) for i in range(3)] if last_nav else [0.0, 0.0, 0.0],
                "est_q": [round(last_nav.q_b2w[i], 5) for i in range(4)] if last_nav else [1.0, 0.0, 0.0, 0.0],
            })

        if t_landed > 0.0 and (t - t_landed) >= 1.5:
            break
        if t > (t_m1_ign + 10.0) and pos[2] < -0.5:
            break
        t += dt

    bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
    tilt_td_deg = math.degrees(math.acos(clamp(-bz_w[2], -1.0, 1.0)))
    pos_err = math.hypot(pos[0] - pc["target_x_m"], pos[1] - pc["target_y_m"])
    mean_bleed_pct = round(100.0 * (sum(world.bleed_samples) / len(world.bleed_samples)), 2) if world.bleed_samples else round(100.0 * world.bleed_mean, 2)

    summary = {
        "vehicle": cfg["vehicle_name"],
        "seed": world.seed,
        "rocketpy_atmosphere": ROCKETPY_ACTIVE,
        "flight_time_s": round(t, 2),
        "apogee_alt_m": round(apogee_m, 1),
        "apogee_horiz_dist_m": round(math.hypot(apogee_xy[0], apogee_xy[1]), 1),
        "max_mach": round(max_mach, 2),
        "touchdown_time_s": round(touchdown_t, 2),
        "touchdown_xy_m": [round(pos[0], 2), round(pos[1], 2)],
        "pad_error_m": round(pos_err, 2),
        "touchdown_vz_ms": round(touchdown_vz, 3),
        "touchdown_vhoriz_ms": round(touchdown_vh, 3),
        "touchdown_tilt_deg": round(tilt_td_deg, 2),
        "max_tvc_gimbal_deg": round(max_tvc_used, 2),
        "max_heim_misalign_deg": round(max_heim_used, 2),
        "max_wind_ms": round(max_wind_seen, 2),
        "closed_paddle_bleed_mean_pct": mean_bleed_pct,
        "bleed_thrust_at_shutoff_N": round(m2_bleed_thrust_at_cutoff, 1),
        "lidar_spikes_rejected": lidar_rejections,
        "est_pos_rmse_m": round(math.sqrt(est_pos_err_sq / max(1, est_samples)), 3),
        "est_vel_rmse_ms": round(math.sqrt(est_vel_err_sq / max(1, est_samples)), 3),
        "est_att_rmse_deg": round(math.sqrt(est_att_err_sq / max(1, est_samples)), 3),
        "final_state": state_name,
        "upright": tilt_td_deg <= 6.0 and abs(touchdown_vz) <= 2.5 and min_foot_z_ever >= -0.06,
        "success": state_name == "LANDED_SAFE" and abs(touchdown_vz) <= 2.2 and tilt_td_deg <= 6.0 and pos_err <= 4.0 and min_foot_z_ever >= -0.06,
    }
    return {"summary": summary, "frames": frames}, summary
