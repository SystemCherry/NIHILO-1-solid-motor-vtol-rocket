import csv
import json
import math
import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

G0 = 9.80665
LBF_TO_N = 4.4482216

Z_AFT_CONTACT = -0.050
LEG_R_HINGE = 0.084
LEG_Z_HINGE = 2.040
LEG_LENGTH = 0.520
LEG_STOWED_DEG = -5.0
LEG_DEPLOYED_DEG = 42.0
LEG_ANGLES_RAD = [0.0, math.pi * 0.5, math.pi, math.pi * 1.5]
SENSOR_Z_BODY = 2.050


def v_add(a, b): return (a[0]+b[0], a[1]+b[1], a[2]+b[2])
def v_sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def v_scale(a, s): return (a[0]*s, a[1]*s, a[2]*s)
def v_dot(a, b): return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
def v_cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])
def v_norm(a): return math.sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])
def clamp(v, lo, hi): return max(lo, min(hi, v))


def q_norm(q):
    n = math.sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3])
    return (q[0]/n, q[1]/n, q[2]/n, q[3]/n) if n > 1e-12 else (1.0, 0.0, 0.0, 0.0)


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    )


def q_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def q_rot_vec(q, v):
    r = q_mul(q_mul(q, (0.0, v[0], v[1], v[2])), q_conj(q))
    return (r[1], r[2], r[3])


def q_inv_rot_vec(q, v):
    return q_rot_vec(q_conj(q), v)


def q_from_euler_xyz(rx, ry, rz):
    cx, sx = math.cos(rx*0.5), math.sin(rx*0.5)
    cy, sy = math.cos(ry*0.5), math.sin(ry*0.5)
    cz, sz = math.cos(rz*0.5), math.sin(rz*0.5)
    return q_norm((
        cx*cy*cz + sx*sy*sz,
        sx*cy*cz - cx*sy*sz,
        cx*sy*cz + sx*cy*sz,
        cx*cy*sz - sx*sy*cz,
    ))


def leg_foot_body(ang_rad: float, leg_deg: float, z_cg: float) -> Tuple[float, float, float]:
    lr = math.radians(leg_deg)
    r_tip = LEG_R_HINGE + LEG_LENGTH * math.sin(lr)
    z_tip = LEG_Z_HINGE + LEG_LENGTH * math.cos(lr)
    return (r_tip * math.cos(ang_rad), r_tip * math.sin(ang_rad), z_tip - z_cg)


def leg_foot_z_offset(leg_deg: float) -> float:
    return (LEG_Z_HINGE + LEG_LENGTH * math.cos(math.radians(leg_deg))) - SENSOR_Z_BODY


def atmosphere(z_m: float) -> Tuple[float, float]:
    z = clamp(z_m, 0.0, 11000.0)
    T = 288.15 - 0.0065 * z
    rho = 1.225 * (T / 288.15) ** (G0 / (287.05 * 0.0065) - 1.0)
    return rho, math.sqrt(1.4 * 287.05 * T)


def transonic_cd_factor(mach: float) -> float:
    if mach < 0.75:
        return 1.0
    if mach < 1.05:
        x = (mach - 0.75) / 0.30
        return 1.0 + 0.85 * x * x
    if mach < 1.60:
        return 1.85 - 0.40 * ((mach - 1.05) / 0.55)
    return 1.45


@dataclass
class MotorCurve:
    name: str
    loaded_mass_kg: float
    propellant_mass_kg: float
    target_impulse_ns: float
    points: List[Tuple[float, float]]

    def __post_init__(self):
        raw = self.total_impulse_ns
        if raw > 0 and self.target_impulse_ns > 0:
            s = self.target_impulse_ns / raw
            self.points = [(t, f * s) for t, f in self.points]

    @property
    def burn_time_s(self) -> float:
        return self.points[-1][0]

    @property
    def empty_mass_kg(self) -> float:
        return self.loaded_mass_kg - self.propellant_mass_kg

    @property
    def total_impulse_ns(self) -> float:
        return sum(0.5 * (f0 + f1) * (t1 - t0) for (t0, f0), (t1, f1) in zip(self.points[:-1], self.points[1:]))

    def thrust_at(self, t: float) -> float:
        if t <= 0.0 or t >= self.points[-1][0]:
            return 0.0
        for (t0, f0), (t1, f1) in zip(self.points[:-1], self.points[1:]):
            if t0 <= t <= t1:
                return f1 if t1 == t0 else f0 + ((t - t0) / (t1 - t0)) * (f1 - f0)
        return 0.0


AEROTECH_M1315W = MotorCurve(
    name="AeroTech M1315W-PS",
    loaded_mass_kg=5.675,
    propellant_mass_kg=3.351,
    target_impulse_ns=6714.0,
    points=[
        (0.00, 0.0), (0.08, 260 * LBF_TO_N), (0.15, 415 * LBF_TO_N), (0.18, 450 * LBF_TO_N),
        (0.28, 405 * LBF_TO_N), (0.40, 385 * LBF_TO_N), (0.70, 380 * LBF_TO_N), (1.00, 375 * LBF_TO_N),
        (1.50, 355 * LBF_TO_N), (2.00, 338 * LBF_TO_N), (2.50, 326 * LBF_TO_N), (3.00, 308 * LBF_TO_N),
        (3.50, 286 * LBF_TO_N), (3.85, 250 * LBF_TO_N), (4.10, 185 * LBF_TO_N), (4.40, 108 * LBF_TO_N),
        (4.75, 55 * LBF_TO_N), (5.10, 18 * LBF_TO_N), (5.40, 0.0),
    ],
)

AEROTECH_K185W = MotorCurve(
    name="AeroTech K185W-14A",
    loaded_mass_kg=1.418,
    propellant_mass_kg=0.783,
    target_impulse_ns=1500.0,
    points=[
        (0.00, 0.0), (0.15, 52 * LBF_TO_N), (0.45, 67 * LBF_TO_N), (0.85, 74 * LBF_TO_N),
        (1.25, 77 * LBF_TO_N), (1.75, 74 * LBF_TO_N), (2.25, 69 * LBF_TO_N), (2.75, 63 * LBF_TO_N),
        (3.25, 55 * LBF_TO_N), (3.75, 45 * LBF_TO_N), (4.25, 36 * LBF_TO_N), (4.75, 29 * LBF_TO_N),
        (5.25, 23 * LBF_TO_N), (5.75, 18 * LBF_TO_N), (6.25, 13 * LBF_TO_N), (6.75, 9 * LBF_TO_N),
        (7.25, 5 * LBF_TO_N), (7.70, 1.5 * LBF_TO_N), (8.00, 0.0),
    ],
)

AEROTECH_J275W = MotorCurve(
    name="AeroTech J275W",
    loaded_mass_kg=0.864,
    propellant_mass_kg=0.472,
    target_impulse_ns=774.0,
    points=[
        (0.000, 0.000), (0.075, 239.740), (0.227, 289.133), (0.380, 299.773),
        (0.533, 312.721), (0.686, 323.878), (0.840, 332.165), (0.992, 336.422),
        (1.145, 335.110), (1.298, 329.538), (1.451, 325.343), (1.604, 309.980),
        (1.756, 292.901), (1.909, 275.732), (2.063, 257.341), (2.216, 234.891),
        (2.369, 213.102), (2.521, 182.501), (2.674, 167.853), (2.827, 153.041),
        (2.980, 138.115), (3.133, 105.605), (3.285, 67.369), (3.439, 29.239),
        (3.592, 14.599), (3.745, 6.662), (3.898, 0.000),
    ],
)

MOTOR_CATALOG = {
    "AEROTECH_M1315W": AEROTECH_M1315W,
    "AEROTECH_K185W": AEROTECH_K185W,
    "AEROTECH_J275W": AEROTECH_J275W,
}


def ceramic_paddle_exhaust_forces(f_raw_n: float, a_px: float, a_nx: float, a_py: float, a_ny: float):
    """Maps 4 paddle angles (0..60 deg PWM/TVC, 60..72 deg clamp-shut diverter) to body force."""
    if f_raw_n <= 0.0:
        return (0.0, 0.0, 0.0)

    def block_frac(ang_deg: float) -> float:
        return 0.42 * (clamp(ang_deg / 60.0, 0.0, 1.0) ** 1.35)

    b_px, b_nx, b_py, b_ny = block_frac(a_px), block_frac(a_nx), block_frac(a_py), block_frac(a_ny)
    avg_ang = 0.25 * (a_px + a_nx + a_py + a_ny)

    if avg_ang > 60.0:
        shut_u = clamp((avg_ang - 60.0) / 12.0, 0.0, 1.0)
        axial_eff = 0.30 - 0.15 * shut_u
        return (
            f_raw_n * 0.20 * (b_px - b_nx) * (1.0 - shut_u),
            f_raw_n * 0.20 * (b_py - b_ny) * (1.0 - shut_u),
            -f_raw_n * axial_eff,
        )

    total_block = min(0.76, b_px + b_nx + b_py + b_ny)
    axial_eff = clamp((1.0 - total_block) + total_block * 0.08, 0.30, 1.0)
    side_x = f_raw_n * 0.58 * (b_px - b_nx)
    side_y = f_raw_n * 0.58 * (b_py - b_ny)
    f_axial = max(0.28 * f_raw_n, f_raw_n * axial_eff - 0.22 * math.hypot(side_x, side_y))
    return (side_x, side_y, -f_axial)


def inverse_axial_eff_to_pinch(des_eff: float) -> float:
    des_eff = clamp(des_eff, 0.30, 1.0)
    b_each = clamp(((1.0 - des_eff) / 0.92) / 4.0, 0.0, 0.42)
    return clamp(((b_each / 0.42) ** (1.0 / 1.35)) * 60.0, 0.0, 60.0)


@dataclass
class WorldConfig:
    wind_surface_x: float = 2.2
    wind_surface_y: float = -1.4
    wind_aloft_x: float = 5.5
    wind_aloft_y: float = -2.8
    gust_amp_ms: float = 1.2
    pad_tilt_x_deg: float = 1.2
    pad_tilt_y_deg: float = -0.8


@dataclass
class RocketSpec:
    dry_mass_kg: float = 9.80
    fairing_mass_kg: float = 1.20
    diameter_m: float = 0.190
    length_m: float = 2.85
    z_m1_cg: float = 0.38
    z_dry_cg: float = 1.28
    z_m2_cg: float = 1.76
    z_m2_nozzle: float = 2.05
    z_fairing_cg: float = 2.38
    z_fins_cp: float = 0.16
    z_body_cp: float = 1.35
    cd_ascent_base: float = 0.42
    cd_descent_blunt: float = 1.25
    descent_drag_cda_m2: float = 0.095
    fin_area_pair_m2: float = 0.068
    flap_max_deg: float = 18.0
    pwm_freq_hz: float = 10.0
    servo_rate_dps: float = 650.0
    m2_igniter_delay_s: float = 0.15
    target_x_m: float = 0.0
    target_y_m: float = 0.0
    hoverslam_nom_throttle: float = 0.918
    micro_hover_target_m: float = 0.035
    micro_hover_duration_s: float = 0.25
    paddle_clamp_shut_deg: float = 72.0


def sample_world_wind(t: float, z: float, world: WorldConfig):
    f = clamp(z / 2000.0, 0.0, 1.0)
    wx = world.wind_surface_x + f * (world.wind_aloft_x - world.wind_surface_x) + world.gust_amp_ms * math.sin(0.35 * t + 0.004 * z)
    wy = world.wind_surface_y + f * (world.wind_aloft_y - world.wind_surface_y) + 0.7 * world.gust_amp_ms * math.cos(0.27 * t + 0.003 * z)
    return (wx, wy, 0.0)


class BottomRangeSensor:
    def __init__(self, max_range_m: float = 45.0):
        self.max_range_m = max_range_m
        self.last_h: Optional[float] = None
        self.vz_est = 0.0

    def read(self, pos_cg, q, z_cg: float, leg_deg: float, dt: float) -> Optional[float]:
        b_z = q_rot_vec(q, (0.0, 0.0, 1.0))
        if b_z[2] >= -0.35:
            self.last_h = None
            return None
        p_sens = v_add(pos_cg, q_rot_vec(q, (0.0, 0.0, SENSOR_Z_BODY - z_cg)))
        slant = p_sens[2] / (-b_z[2])
        if slant < 0.01 or slant > self.max_range_m:
            self.last_h = None
            return None
        h_foot = slant * (-b_z[2]) - leg_foot_z_offset(leg_deg) * (-b_z[2])
        if self.last_h is not None and dt > 0:
            self.vz_est = 0.75 * self.vz_est + 0.25 * ((h_foot - self.last_h) / dt)
        self.last_h = h_foot
        return h_foot


def predict_stop_altitude(h_foot_m: float, vz_ms: float, mass_kg: float, spec: RocketSpec, m2: MotorCurve, nom_throttle: float):
    h, vz, m, dt, t = h_foot_m, vz_ms, mass_kg, 0.01, 0.0
    imp = m2.total_impulse_ns
    max_t = m2.burn_time_s + spec.m2_igniter_delay_s
    while t < max_t and vz < -0.15:
        f_raw = m2.thrust_at(t - spec.m2_igniter_delay_s)
        f_eff = f_raw * nom_throttle
        if t > spec.m2_igniter_delay_s + 0.5 and f_eff < m * G0 * 0.85:
            break
        dm = (f_raw / imp) * m2.propellant_mass_kg * dt if imp > 0 else 0.0
        m = max(spec.dry_mass_kg + m2.empty_mass_kg, m - dm)
        rho, _ = atmosphere(max(0.0, h))
        az = (f_eff + 0.5 * rho * spec.descent_drag_cda_m2 * vz * vz) / m - G0
        vz += az * dt
        h += vz * dt
        t += dt
    return h, t


class ReactiveFlightController:
    """Onboard GNC with zero access to world wind."""

    def __init__(self, spec: RocketSpec, m1: MotorCurve, m2: MotorCurve):
        self.spec = spec
        self.m1 = m1
        self.m2 = m2
        self.state = "LAUNCH"
        self.t_m2_cmd = -1.0
        self.t_stage = -1.0
        self.ignite_alt_m = 0.0
        self.legs_cmd = False
        self.int_ex = 0.0
        self.int_ey = 0.0
        self.hover_timer = 0.0
        self.hover_entered_t = -1.0
        self.hover_heights: List[float] = []
        self.cutoff_t = -1.0
        self.landed_t = -1.0

    def update(self, t, dt, pos, vel, q, omega_b, mass_est, sensor_h_foot, sensor_vz, leg_bearing_weight):
        x, y, z = pos
        vx, vy, vz = vel
        ex, ey = self.spec.target_x_m - x, self.spec.target_y_m - y
        b_z = q_rot_vec(q, (0.0, 0.0, 1.0))
        h_est = sensor_h_foot if sensor_h_foot is not None else max(0.0, z - 1.05)

        fire_stage = False
        flap_x_deg = flap_y_deg = 0.0
        paddles = [0.0, 0.0, 0.0, 0.0]

        def attitude_tvc(max_tilt_deg, kp_pos, kp_att, kd_att):
            gain_s = clamp(h_est / 10.0, 0.10, 1.0)
            des_vx = clamp(kp_pos * ex, -14.0, 14.0) * gain_s
            des_vy = clamp(kp_pos * ey, -14.0, 14.0) * gain_s
            mt = math.radians(max_tilt_deg)
            tx_w = clamp(0.20 * (des_vx - vx), -math.sin(mt), math.sin(mt))
            ty_w = clamp(0.20 * (des_vy - vy), -math.sin(mt), math.sin(mt))
            tz_w = math.sqrt(max(0.1, 1.0 - tx_w*tx_w - ty_w*ty_w))
            err_b = q_inv_rot_vec(q, v_cross((-b_z[0], -b_z[1], -b_z[2]), (tx_w, ty_w, tz_w)))
            des_tau_x = kp_att * err_b[0] - kd_att * omega_b[0]
            des_tau_y = kp_att * err_b[1] - kd_att * omega_b[1]
            return clamp(des_tau_y * 16.0, -28.0, 28.0), clamp(-des_tau_x * 16.0, -28.0, 28.0)

        def pwm_paddles(des_eff, fx_bias, fy_bias):
            des_eff = clamp(des_eff, 0.30, 1.0)
            if des_eff >= 0.95:
                return [
                    clamp(max(0.0, fx_bias), 0.0, 38.0), clamp(max(0.0, -fx_bias), 0.0, 38.0),
                    clamp(max(0.0, fy_bias), 0.0, 38.0), clamp(max(0.0, -fy_bias), 0.0, 38.0),
                ]
            steady_deg = inverse_axial_eff_to_pinch(des_eff)
            phase = (t * self.spec.pwm_freq_hz) % 1.0
            duty_open = clamp((des_eff - 0.30) / 0.70, 0.0, 1.0)
            base = clamp(steady_deg + (-12.0 if phase < duty_open else 12.0), 0.0, 58.0)
            return [
                clamp(base + max(0.0, fx_bias), 0.0, 60.0), clamp(base + max(0.0, -fx_bias), 0.0, 60.0),
                clamp(base + max(0.0, fy_bias), 0.0, 60.0), clamp(base + max(0.0, -fy_bias), 0.0, 60.0),
            ]

        if self.state == "LAUNCH":
            if t >= self.m1.burn_time_s:
                self.state = "COAST_ASCENT"
        elif self.state == "COAST_ASCENT":
            if vz <= 2.0 and z > 100.0:
                self.state = "DESCENT_FLIP"
                self.t_stage = t
                fire_stage = True
        elif self.state == "DESCENT_FLIP":
            if b_z[2] < -0.75 and vz < -10.0:
                self.state = "DESCENT_GLIDE"
        elif self.state == "DESCENT_GLIDE":
            self.int_ex = clamp(self.int_ex + ex * dt, -30.0, 30.0) if abs(ex) < 20.0 else self.int_ex * 0.99
            self.int_ey = clamp(self.int_ey + ey * dt, -30.0, 30.0) if abs(ey) < 20.0 else self.int_ey * 0.99
            des_vx = clamp(0.22 * ex + 0.08 * self.int_ex, -16.0, 16.0)
            des_vy = clamp(0.22 * ey + 0.08 * self.int_ey, -16.0, 16.0)
            a_des_b = q_inv_rot_vec(q, (clamp(0.85 * (des_vx - vx), -8.5, 8.5), clamp(0.85 * (des_vy - vy), -8.5, 8.5), 0.0))
            flap_x_deg = clamp(3.8 * a_des_b[0] + 18.0 * omega_b[1], -self.spec.flap_max_deg, self.spec.flap_max_deg)
            flap_y_deg = clamp(3.8 * a_des_b[1] - 18.0 * omega_b[0], -self.spec.flap_max_deg, self.spec.flap_max_deg)
            if h_est < 25.0:
                self.legs_cmd = True
            h_foot_approx = z - 1.05
            h_end, _ = predict_stop_altitude(h_foot_approx, vz, mass_est, self.spec, self.m2, self.spec.hoverslam_nom_throttle)
            if h_end <= 0.70 and h_foot_approx > 10.0:
                self.state = "LANDING_HOVERSLAM"
                self.t_m2_cmd = t
                self.ignite_alt_m = h_foot_approx
        elif self.state == "LANDING_HOVERSLAM":
            t_in_burn = max(0.0, (t - self.t_m2_cmd) - self.spec.m2_igniter_delay_s)
            if h_est < 38.0:
                self.legs_cmd = True
            fx_bias, fy_bias = attitude_tvc(14.0 if h_est > 10.0 else 3.0, 0.95, 9.5, 3.8)
            vz_use = sensor_vz if (sensor_h_foot is not None and h_est < 25.0) else vz
            rem_pts = [(max(0.0, tp - t_in_burn), fp) for tp, fp in self.m2.points if tp >= t_in_burn - 0.05] or [(0.0, 0.0)]
            rem_motor = MotorCurve("rem", self.m2.loaded_mass_kg, self.m2.propellant_mass_kg, 0.0, rem_pts)
            h_rem_pred, _ = predict_stop_altitude(h_est, vz_use, mass_est, self.spec, rem_motor, self.spec.hoverslam_nom_throttle)
            des_eff = clamp(1.0 - 0.25 * (h_rem_pred - 0.08), 0.45, 1.0) if h_rem_pred > 0.08 else 1.0
            paddles = pwm_paddles(des_eff, fx_bias, fy_bias)
            flap_x_deg = clamp(12.0 * omega_b[1], -10.0, 10.0)
            flap_y_deg = clamp(-12.0 * omega_b[0], -10.0, 10.0)
            if sensor_h_foot is not None and sensor_h_foot <= 1.20 and t_in_burn > 1.5:
                self.state = "LANDING_MICRO_HOVER"
                self.hover_entered_t = t
            elif leg_bearing_weight:
                self.state = "LANDING_CUTOFF_SETTLE"
                self.cutoff_t = t
        elif self.state == "LANDING_MICRO_HOVER":
            t_in_burn = max(0.0, (t - self.t_m2_cmd) - self.spec.m2_igniter_delay_s)
            self.legs_cmd = True
            fx_bias, fy_bias = attitude_tvc(5.5, 0.0, 11.0, 4.0)
            vz_use = sensor_vz if sensor_h_foot is not None else vz
            h_cur = sensor_h_foot if sensor_h_foot is not None else h_est
            a_cmd = G0 + 22.0 * (self.spec.micro_hover_target_m - h_cur) - 10.5 * vz_use
            f_now = self.m2.thrust_at(t_in_burn)
            base = inverse_axial_eff_to_pinch(clamp((mass_est * a_cmd) / max(1.0, f_now), 0.30, 1.0))
            paddles = [
                clamp(base + max(0.0, fx_bias), 0.0, 60.0), clamp(base + max(0.0, -fx_bias), 0.0, 60.0),
                clamp(base + max(0.0, fy_bias), 0.0, 60.0), clamp(base + max(0.0, -fy_bias), 0.0, 60.0),
            ]
            if 0.010 <= h_cur <= 0.080 and abs(vz_use) <= 0.45:
                self.hover_timer += dt
                self.hover_heights.append(h_cur)
            elif h_cur <= 0.015:
                self.hover_timer += dt * 0.5
                self.hover_heights.append(h_cur)
            if self.hover_timer >= self.spec.micro_hover_duration_s or leg_bearing_weight or f_now < mass_est * G0 * 0.98 or (t - self.hover_entered_t) > 1.5:
                self.state = "LANDING_CUTOFF_SETTLE"
                self.cutoff_t = t
        elif self.state == "LANDING_CUTOFF_SETTLE":
            self.legs_cmd = True
            paddles = [self.spec.paddle_clamp_shut_deg] * 4
            if leg_bearing_weight and (t - self.cutoff_t) > 0.08:
                self.state = "LANDED"
                self.landed_t = t
        elif self.state == "LANDED":
            self.legs_cmd = True
            paddles = [self.spec.paddle_clamp_shut_deg] * 4

        return {
            "state": self.state,
            "fire_stage": fire_stage,
            "flap_x_deg": flap_x_deg,
            "flap_y_deg": flap_y_deg,
            "paddles": paddles,
            "legs_cmd": self.legs_cmd,
        }


def run_sim(spec: RocketSpec, world: WorldConfig, m1: MotorCurve, m2: MotorCurve, dt: float = 0.0025):
    m_init = spec.dry_mass_kg + spec.fairing_mass_kg + m1.loaded_mass_kg + m2.loaded_mass_kg
    z_cg_0 = (spec.dry_mass_kg * spec.z_dry_cg + m1.loaded_mass_kg * spec.z_m1_cg + m2.loaded_mass_kg * spec.z_m2_cg + spec.fairing_mass_kg * spec.z_fairing_cg) / m_init
    q = q_from_euler_xyz(math.radians(world.pad_tilt_y_deg), math.radians(world.pad_tilt_x_deg), 0.0)
    rim_pts_b = [(0.034 * math.cos(a), 0.034 * math.sin(a), Z_AFT_CONTACT - z_cg_0) for a in LEG_ANGLES_RAD]
    pos = (0.0, 0.0, -min(q_rot_vec(q, rp)[2] for rp in rim_pts_b))
    vel = (0.0, 0.0, 0.0)
    omega_b = (0.0, 0.0, 0.0)

    m1_attached = fairing_attached = True
    m1_prop, m2_prop = m1.propellant_mass_kg, m2.propellant_mass_kg
    m1_imp, m2_imp = m1.total_impulse_ns, m2.total_impulse_ns
    paddles = [0.0, 0.0, 0.0, 0.0]
    flap_x = flap_y = 0.0
    leg_deg = LEG_STOWED_DEG
    fairing_body = m1_body = None

    ctrl = ReactiveFlightController(spec, m1, m2)
    sensor = BottomRangeSensor(max_range_m=45.0)
    area_ref = math.pi * (0.5 * spec.diameter_m) ** 2

    t = apogee_m = max_mach = 0.0
    flip_done_t = touchdown_t = -1.0
    min_axial_eff = 1.0
    hoverslam_effs: List[float] = []
    min_foot_z_ever = 999.0
    initial_min_z = min(v_add(pos, q_rot_vec(q, rp))[2] for rp in rim_pts_b)
    leg_bearing_weight = False
    touchdown_vz = touchdown_vh = 0.0

    dt_log = 1.0 / 24.0
    next_log_t = 0.0
    frames: List[Dict] = []

    while t < 120.0:
        m_m1 = (m1.empty_mass_kg + m1_prop) if m1_attached else 0.0
        m_m2 = m2.empty_mass_kg + m2_prop
        m_fair = spec.fairing_mass_kg if fairing_attached else 0.0
        mass = spec.dry_mass_kg + m_m1 + m_m2 + m_fair
        z_cg = (spec.dry_mass_kg * spec.z_dry_cg + m_m1 * spec.z_m1_cg + m_m2 * spec.z_m2_cg + m_fair * spec.z_fairing_cg) / mass
        I_trans = (
            spec.dry_mass_kg * (0.35 + (spec.z_dry_cg - z_cg) ** 2)
            + m_m1 * (0.05 + (spec.z_m1_cg - z_cg) ** 2)
            + m_m2 * (0.03 + (spec.z_m2_cg - z_cg) ** 2)
            + m_fair * (0.04 + (spec.z_fairing_cg - z_cg) ** 2)
        )
        I_roll = 0.5 * mass * (spec.diameter_m * 0.5) ** 2

        sensor_h_foot = sensor.read(pos, q, z_cg, leg_deg, dt)
        min_foot_z = min(v_add(pos, q_rot_vec(q, leg_foot_body(a, leg_deg, z_cg)))[2] for a in LEG_ANGLES_RAD)
        cmd = ctrl.update(t, dt, pos, vel, q, omega_b, mass, sensor_h_foot, sensor.vz_est, leg_bearing_weight)
        state = cmd["state"]

        if cmd["fire_stage"]:
            fairing_attached = m1_attached = False
            bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
            fairing_body = {"pos": v_add(pos, v_scale(bz_w, 1.2)), "vel": v_add(vel, v_scale(bz_w, 5.0)), "q": q, "omega": (0.8, -0.5, 0.3)}
            m1_body = {"pos": v_add(pos, v_scale(bz_w, -1.0)), "vel": v_add(vel, v_scale(bz_w, -4.0)), "q": q, "omega": (-0.4, 0.6, 0.2)}
            omega_b = (omega_b[0] + 0.18, omega_b[1] - 0.12, omega_b[2])

        target_leg_deg = LEG_DEPLOYED_DEG if cmd["legs_cmd"] else LEG_STOWED_DEG
        leg_deg += clamp(target_leg_deg - leg_deg, -110.0 * dt, 110.0 * dt)
        max_step = spec.servo_rate_dps * dt
        for i in range(4):
            paddles[i] += clamp(cmd["paddles"][i] - paddles[i], -max_step, max_step)
        flap_x += clamp(cmd["flap_x_deg"] - flap_x, -max_step, max_step)
        flap_y += clamp(cmd["flap_y_deg"] - flap_y, -max_step, max_step)

        f_m1_raw = f_m2_raw = 0.0
        f_thrust_b = tau_thrust_b = (0.0, 0.0, 0.0)
        if state == "LAUNCH":
            f_m1_raw = m1.thrust_at(t)
            if f_m1_raw > 0:
                m1_prop = max(0.0, m1_prop - (f_m1_raw / m1_imp) * m1.propellant_mass_kg * dt)
            f_thrust_b = (0.0, 0.0, f_m1_raw)
        elif state in ("LANDING_HOVERSLAM", "LANDING_MICRO_HOVER", "LANDING_CUTOFF_SETTLE") and ctrl.t_m2_cmd >= 0.0:
            f_m2_raw = m2.thrust_at((t - ctrl.t_m2_cmd) - spec.m2_igniter_delay_s)
            if f_m2_raw > 0:
                m2_prop = max(0.0, m2_prop - (f_m2_raw / m2_imp) * m2.propellant_mass_kg * dt)
            f_thrust_b = ceramic_paddle_exhaust_forces(f_m2_raw, *paddles)
            if f_m2_raw > 20.0:
                eff_now = abs(f_thrust_b[2]) / f_m2_raw
                min_axial_eff = min(min_axial_eff, eff_now)
                if state == "LANDING_HOVERSLAM":
                    hoverslam_effs.append(eff_now)
            tau_thrust_b = v_cross((0.0, 0.0, spec.z_m2_nozzle - z_cg), f_thrust_b)

        rho, a_sound = atmosphere(pos[2])
        wind_w = sample_world_wind(t, pos[2], world)
        v_air_b = q_inv_rot_vec(q, v_sub(vel, wind_w))
        v_mag = v_norm(v_air_b)
        mach = v_mag / a_sound
        max_mach = max(max_mach, mach)

        f_aero_b = tau_aero_b = (0.0, 0.0, 0.0)
        if v_mag > 0.2 and state != "LANDED":
            q_dyn = 0.5 * rho * v_mag * v_mag
            vz_b = v_air_b[2]
            if state in ("DESCENT_FLIP", "DESCENT_GLIDE", "LANDING_HOVERSLAM", "LANDING_MICRO_HOVER", "LANDING_CUTOFF_SETTLE") and vz_b > 0.0:
                cda_ax = spec.descent_drag_cda_m2 * transonic_cd_factor(mach) + (0.015 if cmd["legs_cmd"] else 0.0)
                f_drag_z = -math.copysign(q_dyn * cda_ax, vz_b)
            else:
                cd_ax = (spec.cd_ascent_base if vz_b >= 0 else spec.cd_descent_blunt) * transonic_cd_factor(mach)
                f_drag_z = -math.copysign(q_dyn * area_ref * cd_ax, vz_b)

            sin_ax, sin_ay = clamp(v_air_b[0] / v_mag, -1.0, 1.0), clamp(v_air_b[1] / v_mag, -1.0, 1.0)
            f_fin_x = q_dyn * spec.fin_area_pair_m2 * (-2.4 * sin_ax * (1.0 + 0.5 * abs(sin_ax)) + 0.045 * flap_x * abs(vz_b / v_mag))
            f_fin_y = q_dyn * spec.fin_area_pair_m2 * (-2.4 * sin_ay * (1.0 + 0.5 * abs(sin_ay)) + 0.045 * flap_y * abs(vz_b / v_mag))
            body_area = spec.diameter_m * (2.05 if not fairing_attached else 2.55)
            f_body_x = -0.6 * q_dyn * body_area * sin_ax * abs(sin_ax)
            f_body_y = -0.6 * q_dyn * body_area * sin_ay * abs(sin_ay)
            f_aero_b = (f_fin_x + f_body_x, f_fin_y + f_body_y, f_drag_z)

            tau_fin = v_cross((0.0, 0.0, spec.z_fins_cp - z_cg), (f_fin_x, f_fin_y, 0.0))
            tau_bod = v_cross((0.0, 0.0, spec.z_body_cp - z_cg), (f_body_x, f_body_y, 0.0))
            c_damp = 0.30 * rho * v_mag * spec.fin_area_pair_m2 * ((spec.z_fins_cp - z_cg) ** 2)
            tau_damp = (-c_damp * omega_b[0] - 0.25 * omega_b[0], -c_damp * omega_b[1] - 0.25 * omega_b[1], -0.08 * omega_b[2])
            tau_aero_b = v_add(v_add(tau_fin, tau_bod), tau_damp)

        f_contact_w = tau_contact_b = (0.0, 0.0, 0.0)
        legs_touching = 0
        total_fn = 0.0
        if t > 5.0 and pos[2] < 5.0:
            for a in LEG_ANGLES_RAD:
                rf_b = leg_foot_body(a, leg_deg, z_cg)
                pf_w = v_add(pos, q_rot_vec(q, rf_b))
                min_foot_z_ever = min(min_foot_z_ever, pf_w[2])
                if pf_w[2] < 0.0:
                    legs_touching += 1
                    vf_w = v_add(vel, q_rot_vec(q, v_cross(omega_b, rf_b)))
                    fn = max(0.0, -24000.0 * pf_w[2] - 1150.0 * vf_w[2])
                    total_fn += fn
                    fx = clamp(-2800.0 * vf_w[0], -0.78 * fn, 0.78 * fn)
                    fy = clamp(-2800.0 * vf_w[1], -0.78 * fn, 0.78 * fn)
                    f_contact_w = v_add(f_contact_w, (fx, fy, fn))
                    tau_contact_b = v_add(tau_contact_b, v_cross(rf_b, q_inv_rot_vec(q, (fx, fy, fn))))

        leg_bearing_weight = (legs_touching >= 2) or (total_fn > 0.35 * mass * G0)
        if leg_bearing_weight and touchdown_t < 0.0:
            touchdown_t, touchdown_vz, touchdown_vh = t, vel[2], math.hypot(vel[0], vel[1])

        acc_w = v_scale(v_add(v_add(q_rot_vec(q, v_add(f_thrust_b, f_aero_b)), f_contact_w), (0.0, 0.0, -mass * G0)), 1.0 / mass)
        if t < 3.0 and state == "LAUNCH" and pos[2] < 4.2:
            bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
            a_along = v_dot(acc_w, bz_w)
            if a_along <= 0.0 and v_norm(vel) < 0.01:
                acc_w = vel = (0.0, 0.0, 0.0)
            else:
                acc_w = v_scale(bz_w, max(0.0, a_along))
            tau_total_b = (0.0, 0.0, 0.0)
        else:
            tau_total_b = v_add(v_add(tau_thrust_b, tau_aero_b), tau_contact_b)

        vel = v_add(vel, v_scale(acc_w, dt))
        pos = v_add(pos, v_scale(vel, dt))
        omega_b = v_add(omega_b, (tau_total_b[0] / I_trans * dt, tau_total_b[1] / I_trans * dt, tau_total_b[2] / I_roll * dt))
        dq = q_mul(q, (0.0, 0.5 * omega_b[0] * dt, 0.5 * omega_b[1] * dt, 0.5 * omega_b[2] * dt))
        q = q_norm((q[0]+dq[0], q[1]+dq[1], q[2]+dq[2], q[3]+dq[3]))
        if state == "LANDED":
            omega_b = v_scale(omega_b, 0.992)

        for sub, sub_cd, sub_area, sub_m in [(fairing_body, 1.1, 0.045, spec.fairing_mass_kg), (m1_body, 1.2, 0.030, m1.empty_mass_kg)]:
            if sub is not None and sub["pos"][2] > 0.0:
                sr, _ = atmosphere(sub["pos"][2])
                sv_air = v_sub(sub["vel"], wind_w)
                fd = v_scale(sv_air, -0.5 * sr * sub_cd * sub_area * v_norm(sv_air) / sub_m)
                sub["vel"] = v_add(sub["vel"], v_scale(v_add(fd, (0.0, 0.0, -G0)), dt))
                sub["pos"] = v_add(sub["pos"], v_scale(sub["vel"], dt))
                sdq = q_mul(sub["q"], (0.0, 0.5*sub["omega"][0]*dt, 0.5*sub["omega"][1]*dt, 0.5*sub["omega"][2]*dt))
                sub["q"] = q_norm(tuple(sub["q"][i] + sdq[i] for i in range(4)))
                if sub["pos"][2] < 0.0:
                    sub["pos"] = (sub["pos"][0], sub["pos"][1], 0.0)
                    sub["vel"] = (0.0, 0.0, 0.0)

        apogee_m = max(apogee_m, pos[2])
        if flip_done_t < 0 and state == "DESCENT_GLIDE":
            flip_done_t = t

        if t + 1e-9 >= next_log_t:
            next_log_t += dt_log
            in_burn = state in ("LANDING_HOVERSLAM", "LANDING_MICRO_HOVER", "LANDING_CUTOFF_SETTLE")
            frames.append({
                "t": round(t, 4), "state": state,
                "pos": [round(c, 4) for c in pos], "vel": [round(c, 3) for c in vel],
                "q": [round(c, 5) for c in q], "bz_z": round(q_rot_vec(q, (0.0, 0.0, 1.0))[2], 3),
                "z_cg": round(z_cg, 4), "mass": round(mass, 3), "mach": round(mach, 3),
                "f_m1": round(f_m1_raw, 1), "f_m2_raw": round(f_m2_raw, 1),
                "f_m2_eff": [round(c, 1) for c in f_thrust_b] if in_burn else [0.0, 0.0, 0.0],
                "paddles": [round(a, 1) for a in paddles], "flaps": [round(flap_x, 1), round(flap_y, 1)],
                "leg_deg": round(leg_deg, 2), "h_foot_agl": round(min_foot_z, 4),
                "sensor_agl": None if sensor_h_foot is None else round(sensor_h_foot, 4),
                "fairing": None if fairing_body is None else {"pos": [round(c, 2) for c in fairing_body["pos"]], "q": [round(c, 4) for c in fairing_body["q"]]},
                "m1_case": None if m1_body is None else {"pos": [round(c, 2) for c in m1_body["pos"]], "q": [round(c, 4) for c in m1_body["q"]]},
            })

        if state == "LANDED" and (t - ctrl.landed_t) >= 1.5:
            break
        t += dt

    bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
    tilt_td_deg = math.degrees(math.acos(clamp(-bz_w[2], -1.0, 1.0)))
    pos_err = math.hypot(pos[0] - spec.target_x_m, pos[1] - spec.target_y_m)
    hover_h_cm = round((sum(ctrl.hover_heights) / len(ctrl.hover_heights)) * 100.0, 2) if ctrl.hover_heights else None
    burn_used_s = max(0.0, ctrl.cutoff_t - ctrl.t_m2_cmd - spec.m2_igniter_delay_s) if ctrl.cutoff_t > 0 else 0.0
    no_clip_ok = abs(initial_min_z) < 0.005 and min_foot_z_ever >= -0.015

    summary = {
        "m1_motor": f"{m1.name} ({round(m1.total_impulse_ns)} N-s, {m1.burn_time_s}s)",
        "m2_motor": f"{m2.name} ({round(m2.total_impulse_ns)} N-s, {m2.burn_time_s}s)",
        "fps_realtime": 24,
        "total_frames_24fps": len(frames),
        "flight_time_s": round(t, 2),
        "initial_min_z_m": round(initial_min_z, 4),
        "min_foot_z_ever_m": round(min_foot_z_ever, 4),
        "apogee_m": round(apogee_m, 1),
        "max_mach": round(max_mach, 2),
        "stage_time_s": round(ctrl.t_stage, 2),
        "flip_complete_time_s": round(flip_done_t, 2),
        "m2_ignite_time_s": round(ctrl.t_m2_cmd, 2),
        "m2_ignite_alt_m": round(ctrl.ignite_alt_m, 2),
        "landing_burn_used_s": round(burn_used_s, 2),
        "burn_margin_remaining_s": round(max(0.0, m2.burn_time_s - burn_used_s), 2),
        "avg_hoverslam_throttle_pct": round(100.0 * sum(hoverslam_effs) / len(hoverslam_effs), 1) if hoverslam_effs else 100.0,
        "hover_height_cm": hover_h_cm,
        "hover_duration_s": round(ctrl.hover_timer, 3),
        "cutoff_time_s": round(ctrl.cutoff_t, 2),
        "touchdown_time_s": round(touchdown_t, 2),
        "touchdown_xy_m": [round(pos[0], 2), round(pos[1], 2)],
        "position_error_m": round(pos_err, 2),
        "touchdown_vz_ms": round(touchdown_vz, 3),
        "touchdown_vhoriz_ms": round(touchdown_vh, 3),
        "touchdown_tilt_deg": round(tilt_td_deg, 2),
        "min_ceramic_axial_eff": round(min_axial_eff, 3),
        "m2_prop_remaining_g": round(m2_prop * 1000.0, 1),
        "success": state == "LANDED" and abs(touchdown_vz) <= 2.2 and tilt_td_deg <= 8.0 and pos_err <= 6.0 and no_clip_ok,
    }
    return {"summary": summary, "frames": frames}, summary


def load_mission_config(path: str):
    with open(path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    env, ri, pm = cfg["earth_environment"], cfg["rocket_inputs"], cfg["protocol_and_maneuvers"]
    world = WorldConfig(
        wind_surface_x=env["wind_surface_x_ms"], wind_surface_y=env["wind_surface_y_ms"],
        wind_aloft_x=env["wind_aloft_x_ms"], wind_aloft_y=env["wind_aloft_y_ms"],
        gust_amp_ms=env["gust_amp_ms"], pad_tilt_x_deg=env["pad_tilt_x_deg"], pad_tilt_y_deg=env["pad_tilt_y_deg"],
    )
    spec = RocketSpec(
        dry_mass_kg=ri["dry_mass_kg"], fairing_mass_kg=ri["fairing_mass_kg"],
        diameter_m=ri["diameter_m"], length_m=ri["length_m"],
        cd_ascent_base=ri["cd_ascent_base"], cd_descent_blunt=ri["cd_descent_blunt"],
        descent_drag_cda_m2=ri["descent_drag_cda_m2"],
        pwm_freq_hz=pm["paddle_pwm_freq_hz"], target_x_m=pm["target_x_m"], target_y_m=pm["target_y_m"],
        hoverslam_nom_throttle=pm["hoverslam_nominal_throttle"],
        micro_hover_target_m=pm["micro_hover_target_cm"] / 100.0,
        micro_hover_duration_s=pm["micro_hover_duration_s"],
        paddle_clamp_shut_deg=pm["paddle_clamp_shut_deg"],
    )
    return spec, world, MOTOR_CATALOG[ri["launch_motor_id"]], MOTOR_CATALOG[ri["landing_motor_id"]]


if __name__ == "__main__":
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    cfg_path = os.path.join(root, "config", "mission.json")
    data_dir = os.path.join(root, "data")
    os.makedirs(data_dir, exist_ok=True)

    spec, world, m1, m2 = load_mission_config(cfg_path)
    data, summary = run_sim(spec, world, m1, m2)

    with open(os.path.join(data_dir, "latest_flight.json"), "w", encoding="utf-8") as f:
        json.dump(data, f)
    with open(os.path.join(data_dir, "latest_flight_log.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "state", "x", "y", "z_cg", "vx", "vy", "vz", "h_foot_agl", "sensor_agl", "leg_deg", "bz_z", "mass", "mach", "f_m1", "f_m2_raw", "f_m2_z", "p_px", "p_nx", "p_py", "p_ny"])
        for fr in data["frames"]:
            w.writerow([fr["t"], fr["state"], *fr["pos"], *fr["vel"], fr["h_foot_agl"], fr["sensor_agl"], fr["leg_deg"], fr["bz_z"], fr["mass"], fr["mach"], fr["f_m1"], fr["f_m2_raw"], fr["f_m2_eff"][2], *fr["paddles"]])

    for k, v in summary.items():
        print(f"{k:28s}: {v}")
