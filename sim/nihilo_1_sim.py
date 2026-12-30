import csv
import json
import math
import os
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# Real ISA / USSA76 atmosphere via RocketPy when available (with identical analytic fallback)
try:
    from rocketpy import Environment as _RpEnv
    _RP_ENV = _RpEnv(latitude=0.0, longitude=0.0, elevation=0.0)
    _RP_ENV.set_atmospheric_model(type="standard_atmosphere")
    ROCKETPY_ACTIVE = True
except Exception:
    _RP_ENV = None
    ROCKETPY_ACTIVE = False

G0 = 9.80665

# Exact NIHILO-1 CAD geometry (matches sim/build_nihilo_1_cad.py 1:1!)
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
def clamp(v, lo, hi): return max(lo, min(hi, v))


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


def leg_foot_z_offset(leg_deg: float) -> float:
    return (LEG_Z_HINGE + LEG_LENGTH * math.cos(math.radians(leg_deg))) - SENSOR_Z_BODY


# Pre-tabulate RocketPy USSA76 atmosphere (0..12000 m every 50 m) for fast real-time queries
_ATMO_STEP = 50.0
_ATMO_N = 241
_ATMO_TABLE: List[Tuple[float, float]] = []
for _i in range(_ATMO_N):
    _z = _i * _ATMO_STEP
    if ROCKETPY_ACTIVE:
        _rho = float(_RP_ENV.density(_z))
        _cs = float(_RP_ENV.speed_of_sound(_z))
    else:
        _T = 288.15 - 0.0065 * min(_z, 11000.0)
        _rho = 1.225 * (_T / 288.15) ** (G0 / (287.05 * 0.0065) - 1.0)
        _cs = math.sqrt(1.4 * 287.05 * _T)
    _ATMO_TABLE.append((_rho, _cs))


def atmosphere(z_m: float) -> Tuple[float, float]:
    z = clamp(z_m, 0.0, 12000.0)
    idx = z / _ATMO_STEP
    i0 = min(_ATMO_N - 2, int(idx))
    f = idx - i0
    r0, c0 = _ATMO_TABLE[i0]
    r1, c1 = _ATMO_TABLE[i0 + 1]
    return r0 + f * (r1 - r0), c0 + f * (c1 - c0)


def transonic_cd_factor(mach: float) -> float:
    if mach < 0.78:
        return 1.0
    if mach < 1.08:
        x = (mach - 0.78) / 0.30
        return 1.0 + 0.90 * x * x
    if mach < 1.65:
        return 1.90 - 0.45 * ((mach - 1.08) / 0.57)
    return 1.45


@dataclass
class MotorCurve:
    name: str
    loaded_mass_kg: float
    propellant_mass_kg: float
    points: List[Tuple[float, float]]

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


def load_thrustcurve_motors(path: str) -> Dict[str, MotorCurve]:
    with open(path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    out = {}
    for k, d in raw.items():
        hdr = d["header"]
        prop_kg = float(hdr[4])
        wet_kg = float(hdr[5])
        pts = [(float(p[0]), float(p[1])) for p in d["points"]]
        out[k] = MotorCurve(name=f"AeroTech {hdr[0]}", loaded_mass_kg=wet_kg, propellant_mass_kg=prop_kg, points=pts)
    return out


# ==============================================================================
# STRICTLY ISOLATED WORLD ENVIRONMENT (NEVER PASSED TO ONBOARD FLIGHT COMPUTER!)
# ==============================================================================

class HiddenWorldEnvironment:
    """Owns consistent altitude-sheared wind, continuous stochastic Ornstein-Uhlenbeck
    wind gusts, and randomized 18-20% supersonic closed-paddle bleed thrust."""

    def __init__(self, env_cfg: dict, seed: Optional[int] = None):
        self.cfg = env_cfg
        self.seed = env_cfg["seed"] if seed is None else seed
        self.rng = random.Random(self.seed)
        self.gust_x = 0.0
        self.gust_y = 0.0
        self.gust_z = 0.0
        # Draw this flight's true closed-paddle bleed mean strictly inside [0.18, 0.20]
        lo, hi = env_cfg["closed_paddle_bleed_mean_range"]
        self.bleed_mean = self.rng.uniform(lo, hi)
        self.bleed_jitter_std = env_cfg["closed_paddle_bleed_jitter_std"]
        self.bleed_live = self.bleed_mean
        self.bleed_samples: List[float] = []

    def step(self, dt: float):
        """Advances continuous Ornstein-Uhlenbeck gust turbulence & supersonic bleed fluctuation."""
        tau = max(0.2, self.cfg["gust_tau_s"])
        alpha = math.exp(-dt / tau)
        s_xy = self.cfg["gust_sigma_xy_ms"] * math.sqrt(max(0.0, 1.0 - alpha * alpha))
        s_z = self.cfg["gust_sigma_z_ms"] * math.sqrt(max(0.0, 1.0 - alpha * alpha))
        self.gust_x = alpha * self.gust_x + s_xy * self.rng.gauss(0.0, 1.0)
        self.gust_y = alpha * self.gust_y + s_xy * self.rng.gauss(0.0, 1.0)
        self.gust_z = alpha * self.gust_z + s_z * self.rng.gauss(0.0, 1.0)

        # Supersonic exhaust attachment bleed around paddles fluctuates rapidly (tau = 0.12 s)
        ab = math.exp(-dt / 0.12)
        sb = self.bleed_jitter_std * math.sqrt(max(0.0, 1.0 - ab * ab))
        self.bleed_live = clamp(
            self.bleed_mean + ab * (self.bleed_live - self.bleed_mean) + sb * self.rng.gauss(0.0, 1.0),
            0.165, 0.215,
        )

    def wind_at(self, z_m: float) -> Tuple[float, float, float]:
        # Smooth altitude shear from 15 m to 3.5 km + meteorological surface boundary layer (z < 15 m) + OU gusts
        f = clamp(z_m / 3500.0, 0.0, 1.0) ** 0.85
        bl = clamp((max(0.4, z_m) / 15.0) ** 0.22, 0.48, 1.0)
        wx = (self.cfg["wind_surface_x_ms"] + f * (self.cfg["wind_aloft_x_ms"] - self.cfg["wind_surface_x_ms"]) + self.gust_x) * bl
        wy = (self.cfg["wind_surface_y_ms"] + f * (self.cfg["wind_aloft_y_ms"] - self.cfg["wind_surface_y_ms"]) + self.gust_y) * bl
        # Suppress vertical gust right near the ground
        wz = self.gust_z * clamp(z_m / 25.0, 0.0, 1.0)
        return (wx, wy, wz)

    def sample_bleed_fraction(self, record: bool = False) -> float:
        if record:
            self.bleed_samples.append(self.bleed_live)
        return self.bleed_live


@dataclass
class OnboardSensorsPacket:
    """The ONLY information the isolated Flight Computer is allowed to observe."""
    t_s: float
    pos_est: Tuple[float, float, float]
    vel_est: Tuple[float, float, float]
    q_est: Tuple[float, float, float, float]
    omega_est: Tuple[float, float, float]
    lidar_foot_agl: Optional[float]
    lidar_vz_est: Optional[float]
    leg_touch_switch: bool


# ==============================================================================
# ONBOARD REACTIVE PID FLIGHT COMPUTER (ZERO WIND / ZERO BLEED LEAKAGE!)
# ==============================================================================

class NihiloFlightComputer:
    """Completely isolated 100 Hz reactive flight computer for NIHILO-1.
    Knows ONLY vehicle dry/motor specs, target pad (0, 0), and noisy sensor packets.
    Has ZERO access to world wind, gusts, or true randomized bleed thrust."""

    def __init__(self, rocket_cfg: dict, pid_cfg: dict, m1: MotorCurve, m2: MotorCurve):
        self.rc = rocket_cfg
        self.pc = pid_cfg
        self.m1 = m1
        self.m2 = m2
        self.state = "LAUNCH"
        self.t_stage = -1.0
        self.t_m2_cmd = -1.0
        self.ignite_alt_m = 0.0
        self.cutoff_t = -1.0
        self.landed_t = -1.0
        self.legs_cmd = False

        # Reactive PID integrators (learn unknown wind & unknown bleed offset purely from error!)
        self.glide_int_x = 0.0
        self.glide_int_y = 0.0
        self.att_int_x = 0.0
        self.att_int_y = 0.0
        self.tvc_att_ix = 0.0
        self.tvc_att_iy = 0.0
        self.tvc_ivx = 0.0
        self.tvc_ivy = 0.0
        self.vert_int_v = 0.0
        self.settle_timer = 0.0

        # 100 Hz onboard attitude/gyro/velocity low-pass filters (rejects raw IMU white noise!)
        self.wx_f = 0.0
        self.wy_f = 0.0
        self.wz_f = 0.0
        self.ex_att_f = 0.0
        self.ey_att_f = 0.0
        self.vx_f = 0.0
        self.vy_f = 0.0
        self.tvc_p_smooth = 0.0
        self.tvc_y_smooth = 0.0
        self.thr_smooth = 1.0

        # Onboard mass estimator (open-loop nominal burn accounting)
        self.m1_attached = True
        self.fairing_attached = True
        self.m1_prop_est = m1.propellant_mass_kg
        self.m2_prop_est = m2.propellant_mass_kg
        self.last_t = 0.0

    def _est_mass(self) -> float:
        m = self.rc["dry_mass_kg"] + self.m2.empty_mass_kg + self.m2_prop_est
        if self.m1_attached:
            m += self.m1.empty_mass_kg + self.m1_prop_est
        if self.fairing_attached:
            m += self.rc["fairing_mass_kg"]
        return m

    def _predict_stop_alt(self, h_foot: float, vz: float, mass_est: float, t_in_burn: float, nom_throttle: float) -> Tuple[float, float]:
        """Fast forward numerical predictor using ONLY nominal J275W curve & nominal bleed floor."""
        h, v, m, dt = h_foot, vz, mass_est, 0.015
        imp = self.m2.total_impulse_ns
        delay = self.pc["m2_igniter_delay_s"] if t_in_burn < 0.0 else 0.0
        t_b = max(0.0, t_in_burn)
        t_sim = 0.0
        t_max = self.m2.burn_time_s + delay - t_b
        cda = self.rc["descent_drag_cda_m2"]
        m_min = self.rc["dry_mass_kg"] + self.m2.empty_mass_kg
        eta_bleed = self.pc["nominal_bleed_est"]
        eff_nom = eta_bleed + (1.0 - eta_bleed) * nom_throttle

        while t_sim < t_max and v < -0.25:
            tb_now = t_b + t_sim - delay
            f_raw = self.m2.thrust_at(tb_now)
            f_eff = f_raw * eff_nom
            if tb_now > 0.6 and f_raw < m * G0 * 0.90:
                break
            dm = (f_raw / imp) * self.m2.propellant_mass_kg * dt if imp > 0 else 0.0
            m = max(m_min, m - dm)
            rho, _ = atmosphere(max(0.0, h))
            az = (f_eff + 0.5 * rho * cda * v * v) / m - G0
            v += az * dt
            h += v * dt
            t_sim += dt
        return h, t_sim

    def update(self, pkt: OnboardSensorsPacket) -> dict:
        t = pkt.t_s
        dt = max(1e-4, t - self.last_t)
        self.last_t = t

        x, y, z = pkt.pos_est
        vx_raw, vy_raw, vz = pkt.vel_est
        q = pkt.q_est
        wx_raw, wy_raw, wz_raw = pkt.omega_est
        ex = self.pc["target_x_m"] - x
        ey = self.pc["target_y_m"] - y

        # 100 Hz onboard lightweight sensor noise filter (32 Hz gyro LPF -> cuts white noise with <4 ms lag!)
        a_gyro = dt / (0.005 + dt)   # ~32 Hz gyro LPF
        a_vel = dt / (0.010 + dt)    # ~16 Hz horizontal velocity LPF
        self.wx_f += a_gyro * (wx_raw - self.wx_f)
        self.wy_f += a_gyro * (wy_raw - self.wy_f)
        self.wz_f += a_gyro * (wz_raw - self.wz_f)
        self.vx_f += a_vel * (vx_raw - self.vx_f)
        self.vy_f += a_vel * (vy_raw - self.vy_f)
        wx, wy, wz = self.wx_f, self.wy_f, self.wz_f
        vx, vy = self.vx_f, self.vy_f

        # Update onboard open-loop mass estimate
        if self.state == "LAUNCH":
            fm1 = self.m1.thrust_at(t)
            if fm1 > 0:
                self.m1_prop_est = max(0.0, self.m1_prop_est - (fm1 / self.m1.total_impulse_ns) * self.m1.propellant_mass_kg * dt)
        elif self.t_m2_cmd >= 0.0:
            tb = (t - self.t_m2_cmd) - self.pc["m2_igniter_delay_s"]
            fm2 = self.m2.thrust_at(tb)
            if fm2 > 0:
                self.m2_prop_est = max(0.0, self.m2_prop_est - (fm2 / self.m2.total_impulse_ns) * self.m2.propellant_mass_kg * dt)

        mass_est = self._est_mass()
        b_z = q_rot_vec(q, (0.0, 0.0, 1.0))
        h_foot_est = pkt.lidar_foot_agl if pkt.lidar_foot_agl is not None else max(0.0, z - 1.08)
        vz_use = pkt.lidar_vz_est if (pkt.lidar_vz_est is not None and h_foot_est < 30.0) else vz

        fire_stage = False
        flap_x_cmd = 0.0
        flap_y_cmd = 0.0
        flap_roll_cmd = 0.0
        tvc_pitch_cmd = 0.0   # v6.1 Cardan gimbal pitch (deg, +-8.0)
        tvc_yaw_cmd = 0.0     # v6.1 Cardan gimbal yaw (deg, +-8.0)
        throttle_cmd = 1.0    # 0.0 = blunt jaws clamped shut (+58 deg), 1.0 = wide open (-20 deg)

        # ---------------- STATE MACHINE ----------------
        if self.state == "LAUNCH":
            # Active roll-rate damping once aero speed builds
            if vz > 35.0:
                flap_roll_cmd = clamp(-1.8 * wz, -4.0, 4.0)
            if t >= self.m1.burn_time_s + 0.15:
                self.state = "COAST_ASCENT"

        elif self.state == "COAST_ASCENT":
            if v_norm(pkt.vel_est) > 30.0:
                flap_roll_cmd = clamp(-1.8 * wz, -4.0, 4.0)
            if vz <= 1.5 and z > 200.0:
                self.state = "APOGEE_STAGE_FLIP"
                self.t_stage = t
                fire_stage = True
                self.m1_attached = False
                self.fairing_attached = False

        elif self.state == "APOGEE_STAGE_FLIP":
            # Wait for natural aerodynamic weathervane flip (M2 nozzle pointing downward: bz_z < -0.78)
            if b_z[2] < -0.78 and vz < -8.0:
                self.state = "AERO_GLIDE_RETURN"

        elif self.state == "AERO_GLIDE_RETURN":
            # FULL AERO WING/FLAP GUIDANCE BACK TO (0, 0) — ZERO WIND KNOWLEDGE!
            h_to_ign = max(12.0, h_foot_est - 62.0)
            t_go = clamp(h_to_ign / max(15.0, -vz), 2.0, 110.0)

            # Reactive integral wind-rejection with anti-windup (strong low-alt gust hold -> arrives < 2.0 m at ignition!)
            if (t - self.t_stage) > 3.5:
                if abs(ex) < 40.0 and abs(vx) < 7.0:
                    self.glide_int_x = clamp(self.glide_int_x + ex * dt, -180.0, 180.0)
                else:
                    self.glide_int_x *= 0.985
                if abs(ey) < 40.0 and abs(vy) < 7.0:
                    self.glide_int_y = clamp(self.glide_int_y + ey * dt, -180.0, 180.0)
                else:
                    self.glide_int_y *= 0.985

            # Smooth critically-damped horizontal velocity straight to (0,0) — brakes early, ZERO downwind overshoot!
            max_vh = 28.0 if h_foot_est > 140.0 else clamp(4.0 + 0.16 * h_foot_est, 4.0, 24.0)
            des_vx = clamp(self.pc["glide_kp_pos"] * ex + self.pc["glide_ki_pos"] * self.glide_int_x, -max_vh, max_vh)
            des_vy = clamp(self.pc["glide_kp_pos"] * ey + self.pc["glide_ki_pos"] * self.glide_int_y, -max_vh, max_vh)

            # Desired horizontal aero acceleration -> desired rocket glide tilt angle!
            ax_des = clamp(self.pc["glide_kd_vel"] * (des_vx - vx), -18.0, 18.0)
            ay_des = clamp(self.pc["glide_kd_vel"] * (des_vy - vy), -18.0, 18.0)

            # Keep strong wind-trimming authority (36 deg) down to ignition so low-alt gusts NEVER blow off-pad!
            if h_foot_est > 130.0:
                max_tilt_deg = self.pc["glide_max_tilt_deg"]
            else:
                max_tilt_deg = clamp(36.0 + (h_foot_est - 50.0) * ((self.pc["glide_max_tilt_deg"] - 36.0) / 80.0), 36.0, self.pc["glide_max_tilt_deg"])
            max_s = math.sin(math.radians(max_tilt_deg))
            tx = clamp(ax_des / 8.0, -max_s, max_s)
            ty = clamp(ay_des / 8.0, -max_s, max_s)
            norm_xy = math.hypot(tx, ty)
            if norm_xy > max_s:
                tx *= max_s / norm_xy
                ty *= max_s / norm_xy
            tz = -math.sqrt(max(0.1, 1.0 - tx * tx - ty * ty))

            # Inner-loop full PID attitude trim on the 4 articulated aero flaps (tuned for 2nd-order 240 deg/s servos!)
            att_err_b = q_inv_rot_vec(q, v_cross(b_z, (tx, ty, tz)))
            self.att_int_x = clamp(self.att_int_x + att_err_b[0] * dt, -0.45, 0.45)
            self.att_int_y = clamp(self.att_int_y + att_err_b[1] * dt, -0.45, 0.45)
            fmax = self.rc["flap_max_deg"]
            cmd_tx = 110.0 * att_err_b[0] + 85.0 * self.att_int_x - 24.0 * wx
            cmd_ty = 110.0 * att_err_b[1] + 85.0 * self.att_int_y - 24.0 * wy
            flap_x_cmd = clamp(-cmd_ty, -fmax, fmax)
            flap_y_cmd = clamp(cmd_tx, -fmax, fmax)
            flap_roll_cmd = clamp(-2.8 * wz, -5.0, 5.0)

            if h_foot_est < 120.0:
                self.legs_cmd = True

            # Online hoverslam ignition trigger (bleed-aware nominal throttle = 0.84 -> headroom both up & down!)
            if h_foot_est < 150.0 and vz < -5.0:
                h_end, _ = self._predict_stop_alt(h_foot_est, vz_use, mass_est, -1.0, self.pc["hoverslam_nom_throttle"])
                if h_end <= 0.45 and h_foot_est > 12.0:
                    self.state = "HOVERSLAM_PID"
                    self.t_m2_cmd = t
                    self.ignite_alt_m = h_foot_est
                    self.att_int_x = 0.0
                    self.att_int_y = 0.0

        elif self.state == "HOVERSLAM_PID":
            self.legs_cmd = True
            t_in_burn = (t - self.t_m2_cmd) - self.pc["m2_igniter_delay_s"]
            f_raw_est = self.m2.thrust_at(t_in_burn)
            eta_nom = self.pc["nominal_bleed_est"]

            # 1) VERTICAL STOPPING-CURVE + BLEED-AWARE THROTTLE PID (computed first so gimbal is gain-scheduled!)
            if t_in_burn <= 0.0:
                throttle_cmd = 1.0
            else:
                h_pred, _ = self._predict_stop_alt(h_foot_est, vz_use, mass_est, t_in_burn, self.pc["hoverslam_nom_throttle"])
                h_err = h_foot_est - 0.55
                if h_foot_est > 5.0:
                    throttle_cmd = clamp(self.pc["hoverslam_nom_throttle"] - 0.14 * (h_pred - 0.55), 0.0, 1.0)
                else:
                    v_ref = -clamp(math.sqrt(max(0.0, 2.0 * 3.6 * max(0.0, h_err))), 0.45, 7.5)
                    v_err = v_ref - vz_use
                    self.vert_int_v = clamp(self.vert_int_v + v_err * dt, -3.5, 3.5)
                    a_cmd = G0 + self.pc["vert_kp_v"] * v_err + self.pc["vert_ki_v"] * self.vert_int_v
                    eff_des = (mass_est * a_cmd) / max(10.0, f_raw_est)
                    throttle_cmd = clamp((eff_des - eta_nom) / (1.0 - eta_nom), 0.0, 1.0)

            f_eff_est = max(25.0, f_raw_est * (eta_nom + (1.0 - eta_nom) * throttle_cmd))

            # 2) RHP-ZERO-SAFE ANALYTICAL LQR HOVERSLAM + COOPERATIVE FLAPS!
            # Linearized inverted-pendulum rocket RHP zero at s = +sqrt(g*rpiv*m/I) ~ 3.6 rad/s
            # requires outer velocity-to-tilt gain ~0.14-0.16 rad/(m/s) & overdamped inner loop (zeta ~ 1.25)!
            if h_foot_est > 4.0:
                vh_cap = clamp(0.55 * (h_foot_est - 2.0), 0.0, 8.5)
                des_vx = clamp(0.95 * ex, -vh_cap, vh_cap)
                des_vy = clamp(0.95 * ey, -vh_cap, vh_cap)
            else:
                des_vx = clamp(0.60 * ex, -2.4, 2.4)
                des_vy = clamp(0.60 * ey, -2.4, 2.4)
            evx, evy = des_vx - vx, des_vy - vy

            if -vz_use < 44.0 and t_in_burn > 0.06:
                self.tvc_ivx = clamp(self.tvc_ivx + evx * dt, -3.5, 3.5)
                self.tvc_ivy = clamp(self.tvc_ivy + evy * dt, -3.5, 3.5)
                max_tvc_tilt = clamp(14.0 + 1.1 * h_foot_est, 14.0, 22.0)
                mt = math.sin(math.radians(max_tvc_tilt))
                tx_w = clamp(0.38 * evx + 0.18 * self.tvc_ivx, -mt, mt)
                ty_w = clamp(0.38 * evy + 0.18 * self.tvc_ivy, -mt, mt)
            else:
                mt = 0.0
                tx_w, ty_w = 0.0, 0.0
            nxy = math.hypot(tx_w, ty_w)
            if mt > 0.0 and nxy > mt:
                tx_w *= mt / nxy
                ty_w *= mt / nxy
            tz_w = math.sqrt(max(0.1, 1.0 - tx_w * tx_w - ty_w * ty_w))

            err_b_raw = q_inv_rot_vec(q, v_cross((-b_z[0], -b_z[1], -b_z[2]), (tx_w, ty_w, tz_w)))
            a_att = dt / (0.006 + dt)
            self.ex_att_f += a_att * (err_b_raw[0] - self.ex_att_f)
            self.ey_att_f += a_att * (err_b_raw[1] - self.ey_att_f)
            err_b = (self.ex_att_f, self.ey_att_f, err_b_raw[2])

            r_piv_est = max(0.35, self.rc["z_m2_pivot_m"] - 1.24)
            nm_per_deg = max(0.40, r_piv_est * f_eff_est * math.pi / 180.0)
            gmax = self.rc["tvc_gimbal_max_deg"]

            # Hold TVC smoothly centered during igniter delay (zero pre-ignition thrashing!); ramp cleanly 0.0..0.06 s!
            tvc_arm = clamp(t_in_burn / 0.06, 0.0, 1.0)
            if tvc_arm > 0.0:
                des_tau_x = 225.0 * err_b[0] + 50.0 * self.tvc_att_ix - 86.0 * wx
                des_tau_y = 225.0 * err_b[1] + 50.0 * self.tvc_att_iy - 86.0 * wy
                tvc_pitch_cmd = clamp(tvc_arm * (des_tau_y / nm_per_deg), -gmax, gmax)
                tvc_yaw_cmd = clamp(tvc_arm * (-des_tau_x / nm_per_deg), -gmax, gmax)
            else:
                tvc_pitch_cmd = 0.0
                tvc_yaw_cmd = 0.0
            if t_in_burn > 0.20 and abs(tvc_yaw_cmd) < 0.85 * gmax:
                self.tvc_att_ix = clamp(self.tvc_att_ix + err_b[0] * dt, -0.14, 0.14)
            if t_in_burn > 0.20 and abs(tvc_pitch_cmd) < 0.85 * gmax:
                self.tvc_att_iy = clamp(self.tvc_att_iy + err_b[1] * dt, -0.14, 0.14)

            # Full-authority cooperative aero flaps throughout HOVERSLAM_PID (minimum-phase!):
            flap_blend = clamp((h_foot_est - 1.5) / 2.5, 0.0, 1.0)
            fmax = self.rc["flap_max_deg"] * flap_blend
            flap_x_cmd = clamp(-flap_blend * (160.0 * err_b[1] + 85.0 * self.tvc_att_iy - 45.0 * wy), -fmax, fmax)
            flap_y_cmd = clamp(flap_blend * (160.0 * err_b[0] + 85.0 * self.tvc_att_ix - 45.0 * wx), -fmax, fmax)
            flap_roll_cmd = clamp(-2.5 * wz, -5.0, 5.0)

            if h_foot_est <= 2.40 and t_in_burn > 1.2 and vz_use > -5.5:
                self.state = "TERMINAL_HOVER_SETTLE"
                self.vert_int_v = 0.0
                self.tvc_att_ix = 0.0
                self.tvc_att_iy = 0.0
                self.tvc_ivx = 0.0
                self.tvc_ivy = 0.0
                self.settle_timer = 0.0
            elif pkt.leg_touch_switch and t_in_burn > 0.8:
                self.state = "BLEED_SHUTOFF_SETTLE"
                self.cutoff_t = t

        elif self.state == "TERMINAL_HOVER_SETTLE":
            self.legs_cmd = True
            self.settle_timer += dt
            t_in_burn = (t - self.t_m2_cmd) - self.pc["m2_igniter_delay_s"]
            f_raw_est = self.m2.thrust_at(t_in_burn)
            eta_nom = self.pc["nominal_bleed_est"]
            tilt_now_deg = math.degrees(math.acos(clamp(-b_z[2], -1.0, 1.0)))
            vh_now = math.hypot(vx, vy)
            pad_dist_now = math.hypot(ex, ey)

            # SMOOTH, CONTINUOUS RHP-ZERO-SAFE LQR TERMINAL PROTOCOL (ZERO STEP DISCONTINUITIES!):
            #   • Position-centering weight w_pos smoothly tapers 1 -> 0 over t_burn = 2.30 -> 3.05 s
            #   • Hover-hold until t_burn = 3.30 s (or early if already centered & stopped!)
            #   • Smooth vertical drop t_burn = 3.30 -> 4.15 s (finishing 0.6 s BEFORE K185W tailoff!)
            w_pos = clamp((3.25 - t_in_burn) / 0.75, 0.0, 1.0)
            need_hold = (t_in_burn < 3.45) and ((w_pos > 0.05 and pad_dist_now > 0.7) or vh_now > 0.22 or tilt_now_deg > 3.0)
            if need_hold:
                h_hold = 1.45 if w_pos > 0.2 else 1.20
                v_ref = clamp(-2.0 * (h_foot_est - h_hold), -2.0, 0.50)
            else:
                v_ref = clamp(-1.60 * (h_foot_est - self.pc["settle_alt_m"]) - 0.45, -1.70, 0.05)

            v_err = v_ref - vz_use
            self.vert_int_v = clamp(self.vert_int_v + v_err * dt, -2.5, 2.5)
            a_cmd = max(0.80 * G0, G0 + 4.4 * v_err + 1.6 * self.vert_int_v)
            cos_tilt = max(0.88, -b_z[2])
            eff_des = (mass_est * a_cmd) / max(10.0, f_raw_est * cos_tilt)
            throttle_cmd = clamp((eff_des - eta_nom) / (1.0 - eta_nom), 0.0, 1.0)
            f_eff_est = max(45.0, f_raw_est * (eta_nom + (1.0 - eta_nom) * throttle_cmd))

            # Continuous LQR outer loop (K_v/K_th = 0.135 rad/(m/s) — ZERO step, ZERO limit cycle!)
            des_vx = w_pos * clamp(0.85 * ex, -3.0, 3.0) if h_foot_est > 0.50 else 0.0
            des_vy = w_pos * clamp(0.85 * ey, -3.0, 3.0) if h_foot_est > 0.50 else 0.0
            evx, evy = des_vx - vx, des_vy - vy
            if h_foot_est > 0.25:
                self.tvc_ivx = clamp(self.tvc_ivx + evx * dt, -1.5, 1.5)
                self.tvc_ivy = clamp(self.tvc_ivy + evy * dt, -1.5, 1.5)
                max_st = 13.0 if need_hold else clamp(1.5 + 9.0 * max(0.0, h_foot_est - 0.25), 1.5, 9.0)
                mt = math.sin(math.radians(max_st))
                tx_w = clamp(0.135 * evx + 0.065 * self.tvc_ivx, -mt, mt)
                ty_w = clamp(0.135 * evy + 0.065 * self.tvc_ivy, -mt, mt)
            else:
                mt = 0.0
                tx_w, ty_w = 0.0, 0.0
            nxy = math.hypot(tx_w, ty_w)
            if mt > 0.0 and nxy > mt:
                tx_w *= mt / nxy
                ty_w *= mt / nxy
            tz_w = math.sqrt(max(0.1, 1.0 - tx_w * tx_w - ty_w * ty_w))

            err_b_raw = q_inv_rot_vec(q, v_cross((-b_z[0], -b_z[1], -b_z[2]), (tx_w, ty_w, tz_w)))
            a_att = dt / (0.006 + dt)
            self.ex_att_f += a_att * (err_b_raw[0] - self.ex_att_f)
            self.ey_att_f += a_att * (err_b_raw[1] - self.ey_att_f)
            err_b = (self.ex_att_f, self.ey_att_f, err_b_raw[2])

            r_piv_est = max(0.35, self.rc["z_m2_pivot_m"] - 1.24)
            nm_per_deg = max(0.42, r_piv_est * f_eff_est * math.pi / 180.0)
            gmax = self.rc["tvc_gimbal_max_deg"]
            # Exact LQR overdamped inner loop tuned for 2nd-order loaded VESPER v6.2 servos!
            des_tau_x = 225.0 * err_b[0] + 10.0 * self.tvc_att_ix - 88.0 * wx
            des_tau_y = 225.0 * err_b[1] + 10.0 * self.tvc_att_iy - 88.0 * wy
            tvc_pitch_cmd = clamp(des_tau_y / nm_per_deg, -gmax, gmax)
            tvc_yaw_cmd = clamp(-des_tau_x / nm_per_deg, -gmax, gmax)
            if abs(tvc_yaw_cmd) < 0.80 * gmax:
                self.tvc_att_ix = clamp(self.tvc_att_ix + err_b[0] * dt, -0.06, 0.06)
            if abs(tvc_pitch_cmd) < 0.80 * gmax:
                self.tvc_att_iy = clamp(self.tvc_att_iy + err_b[1] * dt, -0.06, 0.06)

            if (h_foot_est <= self.pc["settle_alt_m"] and vz_use > -1.7 and tilt_now_deg < 3.5 and vh_now < 0.85) or pkt.leg_touch_switch or f_raw_est < mass_est * G0 * 1.06 or self.settle_timer > 3.10:
                self.state = "BLEED_SHUTOFF_SETTLE"
                self.cutoff_t = t

        elif self.state == "BLEED_SHUTOFF_SETTLE":
            self.legs_cmd = True
            # Command 0% throttle (blunt jaws clamped fully shut at +58 deg).
            # While still airborne, vector the 18-20% supersonic bleed thrust upright;
            # once legs bear weight, zero the gimbal so bleed thrust pushes straight down into the pad!
            throttle_cmd = 0.0
            t_in_burn = (t - self.t_m2_cmd) - self.pc["m2_igniter_delay_s"]
            f_bleed_est = max(12.0, self.m2.thrust_at(t_in_burn) * self.pc["nominal_bleed_est"])
            r_piv_est = max(0.35, self.rc["z_m2_pivot_m"] - 1.24)
            nm_per_deg = max(0.22, r_piv_est * f_bleed_est * math.pi / 180.0)
            gmax = self.rc["tvc_gimbal_max_deg"]
            if pkt.leg_touch_switch:
                tvc_pitch_cmd = 0.0
                tvc_yaw_cmd = 0.0
            else:
                err_b = q_inv_rot_vec(q, v_cross((-b_z[0], -b_z[1], -b_z[2]), (0.0, 0.0, 1.0)))
                des_tau_x = 30.0 * err_b[0] - 20.0 * wx
                des_tau_y = 30.0 * err_b[1] - 20.0 * wy
                tvc_pitch_cmd = clamp(des_tau_y / nm_per_deg, -gmax, gmax)
                tvc_yaw_cmd = clamp(-des_tau_x / nm_per_deg, -gmax, gmax)

            if pkt.leg_touch_switch and abs(vz_use) < 0.25 and v_norm((vx, vy, 0.0)) < 0.45 and (t - self.cutoff_t) > 0.65:
                self.state = "LANDED"
                self.landed_t = t

        elif self.state == "LANDED":
            self.legs_cmd = True
            throttle_cmd = 0.0
            tvc_pitch_cmd = 0.0
            tvc_yaw_cmd = 0.0

        return {
            "state": self.state,
            "fire_stage": fire_stage,
            "flap_x_deg": flap_x_cmd,
            "flap_y_deg": flap_y_cmd,
            "flap_roll_deg": flap_roll_cmd,
            "tvc_pitch_deg": tvc_pitch_cmd,
            "tvc_yaw_deg": tvc_yaw_cmd,
            "throttle_cmd": throttle_cmd,
            "legs_cmd": self.legs_cmd,
        }


class ServoActuator2ndOrder:
    """Realistic loaded brushless HV servo + linkage dynamics:
    - Digital PWM command transport lag (12.5 ms)
    - 2nd-order electromechanical spring-damper response (wn, zeta)
    - Finite loaded angular velocity limit AND finite angular acceleration limit!"""

    def __init__(self, x0: float, wn: float, zeta: float, vmax: float, amax: float, delay_steps: int):
        self.x = x0
        self.v = 0.0
        self.wn = wn
        self.zeta = zeta
        self.vmax = vmax
        self.amax = amax
        self.buf = deque([x0] * max(1, delay_steps + 1), maxlen=max(1, delay_steps + 1))

    def step(self, cmd: float, dt: float, lo: float, hi: float) -> float:
        self.buf.append(cmd)
        u = self.buf[0]
        a = clamp(self.wn * self.wn * (u - self.x) - 2.0 * self.zeta * self.wn * self.v, -self.amax, self.amax)
        self.v = clamp(self.v + a * dt, -self.vmax, self.vmax)
        self.x = self.x + self.v * dt
        if self.x < lo:
            self.x = lo
            self.v = max(0.0, self.v)
        elif self.x > hi:
            self.x = hi
            self.v = min(0.0, self.v)
        return self.x


# ==============================================================================
# FULL 6-DOF RIGID-BODY PHYSICS ENGINE (200 Hz PHYSICS / 100 Hz ISOLATED MCU)
# ==============================================================================

def run_nihilo_1_mission(cfg: dict, motors: Dict[str, MotorCurve], seed: Optional[int] = None, record_frames: bool = True):
    env_cfg = cfg["earth_environment"]
    rc = cfg["rocket_inputs"]
    sn = cfg["sensor_noise"]
    pc = cfg["pid_landing_protocol"]
    m1 = motors[rc["launch_motor_id"]]
    m2 = motors[rc["landing_motor_id"]]

    world = HiddenWorldEnvironment(env_cfg, seed=seed)
    sens_rng = random.Random((world.seed * 7919) + 1337)
    mcu = NihiloFlightComputer(rc, pc, m1, m2)

    # Initial pad orientation along launch rail (intentional off-vertical tilt for far horizontal apogee!)
    rail_tilt = math.radians(env_cfg["launch_rail_tilt_deg"])
    rail_az = math.radians(env_cfg["launch_rail_azimuth_deg"])
    # Rotate +Z toward azimuth rail_az by rail_tilt: axis = (-sin(az), cos(az), 0)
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

    m1_attached = True
    fairing_attached = True
    m1_prop = m1.propellant_mass_kg
    m2_prop = m2.propellant_mass_kg
    m1_imp = m1.total_impulse_ns
    m2_imp = m2.total_impulse_ns

    area_ref = math.pi * (0.5 * rc["diameter_m"]) ** 2
    dt = 0.0025
    delay_steps = max(1, int(round(rc.get("servo_delay_s", 0.0125) / dt)))

    # Realistic 2nd-order electromechanical servo actuators (loaded speed, finite accel, 12.5 ms PWM lag!)
    act_tvc_p = ServoActuator2ndOrder(0.0, rc.get("tvc_servo_wn_rads", 38.0), rc.get("tvc_servo_zeta", 0.78),
                                     rc["tvc_gimbal_rate_dps"], rc.get("tvc_gimbal_accel_dps2", 850.0), delay_steps)
    act_tvc_y = ServoActuator2ndOrder(0.0, rc.get("tvc_servo_wn_rads", 38.0), rc.get("tvc_servo_zeta", 0.78),
                                     rc["tvc_gimbal_rate_dps"], rc.get("tvc_gimbal_accel_dps2", 850.0), delay_steps)
    act_thr = ServoActuator2ndOrder(1.0, rc.get("throttle_servo_wn_rads", 34.0), 0.80,
                                   rc["throttle_servo_rate_dps"] / 78.0, rc.get("throttle_servo_accel_dps2", 3600.0) / 78.0, delay_steps)
    act_flx = ServoActuator2ndOrder(0.0, 50.0, 0.80, rc["flap_servo_rate_dps"], rc.get("flap_servo_accel_dps2", 2600.0), delay_steps)
    act_fly = ServoActuator2ndOrder(0.0, 50.0, 0.80, rc["flap_servo_rate_dps"], rc.get("flap_servo_accel_dps2", 2600.0), delay_steps)
    act_flr = ServoActuator2ndOrder(0.0, 50.0, 0.80, rc["flap_servo_rate_dps"], rc.get("flap_servo_accel_dps2", 2600.0), delay_steps)

    flap_x = flap_y = flap_roll = 0.0
    tvc_pitch = tvc_yaw = 0.0
    throttle_act = 1.0  # 1.0 = open (-20 deg), 0.0 = closed (+58 deg)
    leg_deg = LEG_STOWED_DEG
    fairing_body = m1_body = None

    mcu_dt = 1.0 / sn["mcu_hz"]
    next_mcu_t = 0.0
    dt_log = 1.0 / 24.0
    next_log_t = 0.0

    cmd = {
        "state": "LAUNCH", "fire_stage": False,
        "flap_x_deg": 0.0, "flap_y_deg": 0.0, "flap_roll_deg": 0.0,
        "tvc_pitch_deg": 0.0, "tvc_yaw_deg": 0.0, "throttle_cmd": 1.0, "legs_cmd": False,
    }

    t = 0.0
    apogee_m = 0.0
    apogee_xy = (0.0, 0.0)
    max_mach = 0.0
    flip_done_t = -1.0
    touchdown_t = -1.0
    touchdown_vz = 0.0
    touchdown_vh = 0.0
    max_flap_used = 0.0
    max_tvc_used = 0.0
    min_foot_z_ever = 999.0
    max_wind_seen = 0.0
    leg_bearing_weight = False
    last_lidar_h: Optional[float] = None
    lidar_vz_est: Optional[float] = None
    m2_bleed_thrust_at_cutoff = 0.0
    frames: List[Dict] = []

    while t < 180.0:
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

        # ---- DISCRETE 100 Hz ISOLATED MCU TICK (ONLY NOISY SENSORS!) ----
        if t + 1e-9 >= next_mcu_t:
            next_mcu_t += mcu_dt
            b_z_true = q_rot_vec(q, (0.0, 0.0, 1.0))
            lidar_h = None
            if b_z_true[2] < -0.35:
                p_sens = v_add(pos, q_rot_vec(q, (0.0, 0.0, SENSOR_Z_BODY - z_cg)))
                slant = p_sens[2] / (-b_z_true[2])
                if 0.01 <= slant <= sn["lidar_max_range_m"]:
                    true_h = slant * (-b_z_true[2]) - leg_foot_z_offset(leg_deg) * (-b_z_true[2])
                    lidar_h = max(0.0, true_h + sens_rng.gauss(0.0, sn["lidar_sigma_m"]))
                    if last_lidar_h is not None:
                        raw_lvz = (lidar_h - last_lidar_h) / mcu_dt
                        lidar_vz_est = raw_lvz if lidar_vz_est is None else (0.72 * lidar_vz_est + 0.28 * raw_lvz)
                    last_lidar_h = lidar_h
                else:
                    last_lidar_h = None
                    lidar_vz_est = None

            # Inject realistic IMU / GPS / Baro noise
            pos_n = (
                pos[0] + sens_rng.gauss(0.0, sn["gps_pos_sigma_m"]),
                pos[1] + sens_rng.gauss(0.0, sn["gps_pos_sigma_m"]),
                max(0.0, pos[2] + sens_rng.gauss(0.0, sn["baro_alt_sigma_m"])),
            )
            vel_n = (
                vel[0] + sens_rng.gauss(0.0, sn["gps_vel_sigma_ms"]),
                vel[1] + sens_rng.gauss(0.0, sn["gps_vel_sigma_ms"]),
                vel[2] + sens_rng.gauss(0.0, sn["gps_vel_sigma_ms"]),
            )
            dq_n = q_from_axis_angle(
                (sens_rng.gauss(0, 1), sens_rng.gauss(0, 1), sens_rng.gauss(0, 1)),
                math.radians(sens_rng.gauss(0.0, sn["att_sigma_deg"])),
            )
            q_n = q_mul(q, dq_n)
            om_n = (
                omega_b[0] + sens_rng.gauss(0.0, sn["gyro_sigma_rads"]),
                omega_b[1] + sens_rng.gauss(0.0, sn["gyro_sigma_rads"]),
                omega_b[2] + sens_rng.gauss(0.0, sn["gyro_sigma_rads"]),
            )
            pkt = OnboardSensorsPacket(
                t_s=t, pos_est=pos_n, vel_est=vel_n, q_est=q_n, omega_est=om_n,
                lidar_foot_agl=lidar_h, lidar_vz_est=lidar_vz_est, leg_touch_switch=leg_bearing_weight,
            )
            cmd = mcu.update(pkt)

            if cmd["fire_stage"]:
                fairing_attached = False
                m1_attached = False
                bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
                fairing_body = {"pos": v_add(pos, v_scale(bz_w, 1.2)), "vel": v_add(vel, v_scale(bz_w, 5.5)), "q": q, "omega": (0.8, -0.5, 0.3)}
                m1_body = {"pos": v_add(pos, v_scale(bz_w, -1.0)), "vel": v_add(vel, v_scale(bz_w, -4.5)), "q": q, "omega": (-0.4, 0.6, 0.2)}
                omega_b = (omega_b[0] + 0.20, omega_b[1] - 0.14, omega_b[2])

        state = cmd["state"]

        # ---- REAL 2ND-ORDER PHYSICAL ACTUATOR DYNAMICS (LOADED SPEED + ACCEL + PWM LAG) ----
        target_leg_deg = LEG_DEPLOYED_DEG if cmd["legs_cmd"] else LEG_STOWED_DEG
        leg_deg += clamp(target_leg_deg - leg_deg, -110.0 * dt, 110.0 * dt)

        fmax_lim = rc["flap_max_deg"]
        flap_x = act_flx.step(cmd["flap_x_deg"], dt, -fmax_lim, fmax_lim)
        flap_y = act_fly.step(cmd["flap_y_deg"], dt, -fmax_lim, fmax_lim)
        flap_roll = act_flr.step(cmd["flap_roll_deg"], dt, -15.0, 15.0)
        max_flap_used = max(max_flap_used, abs(flap_x), abs(flap_y))

        gmax_lim = rc["tvc_gimbal_max_deg"]
        tvc_pitch = act_tvc_p.step(cmd["tvc_pitch_deg"], dt, -gmax_lim, gmax_lim)
        tvc_yaw = act_tvc_y.step(cmd["tvc_yaw_deg"], dt, -gmax_lim, gmax_lim)
        # Clamp within circular 8.0 deg Cardan gimbal cone
        gm = math.hypot(tvc_pitch, tvc_yaw)
        if gm > gmax_lim:
            tvc_pitch *= gmax_lim / gm
            tvc_yaw *= gmax_lim / gm
            gm = gmax_lim
        max_tvc_used = max(max_tvc_used, gm)

        # Blunt 2-jaw throttle: 2nd-order loaded 360 deg/s jaw (~0.22 s full stroke under plume load!)
        throttle_act = act_thr.step(cmd["throttle_cmd"], dt, 0.0, 1.0)

        # ---- PROPULSION + 18-20% RANDOMIZED CLOSED-PADDLE SUPERSONIC BLEED THRUST ----
        f_m1_raw = 0.0
        f_m2_raw = 0.0
        f_m2_actual_mag = 0.0
        bleed_now = world.sample_bleed_fraction(record=False)
        f_thrust_b = (0.0, 0.0, 0.0)
        tau_thrust_b = (0.0, 0.0, 0.0)

        if state == "LAUNCH":
            f_m1_raw = m1.thrust_at(t)
            if f_m1_raw > 0:
                m1_prop = max(0.0, m1_prop - (f_m1_raw / m1_imp) * m1.propellant_mass_kg * dt)
            f_thrust_b = (0.0, 0.0, f_m1_raw)
        elif mcu.t_m2_cmd >= 0.0 and state != "LANDED":
            t_b = (t - mcu.t_m2_cmd) - pc["m2_igniter_delay_s"]
            f_m2_raw = m2.thrust_at(t_b)
            if f_m2_raw > 0.0:
                m2_prop = max(0.0, m2_prop - (f_m2_raw / m2_imp) * m2.propellant_mass_kg * dt)
                # TRUE SUPERSONIC BLEED MODEL: even at throttle_act = 0.0, 18-20% randomized thrust bleeds through!
                bleed_now = world.sample_bleed_fraction(record=(throttle_act < 0.05))
                eff_axial = bleed_now + (1.0 - bleed_now) * throttle_act
                f_m2_actual_mag = f_m2_raw * eff_axial
                if state == "BLEED_SHUTOFF_SETTLE" and throttle_act <= 0.02 and m2_bleed_thrust_at_cutoff == 0.0:
                    m2_bleed_thrust_at_cutoff = f_m2_actual_mag

                # v6.1 Full-Motor 2-DOF Cardan Gimbal vectors the ENTIRE jet (including bleed thrust!)
                pr = math.radians(tvc_pitch)
                yr = math.radians(tvc_yaw)
                sx, sy = math.sin(pr), math.sin(yr)
                cz = math.sqrt(max(0.1, 1.0 - sx * sx - sy * sy))
                # M2 nozzle points along +Z_body -> thrust pushes along -Z_body!
                f_thrust_b = (f_m2_actual_mag * sx, f_m2_actual_mag * sy, -f_m2_actual_mag * cz)
                # Thrust acts at v6.1 Cardan pivot (z_m2_pivot_m = 1.787 m)
                tau_thrust_b = v_cross((0.0, 0.0, rc["z_m2_pivot_m"] - z_cg), f_thrust_b)

        # ---- REAL 6-DOF AERODYNAMICS + ARTICULATED WING FLAP GLIDE PHYSICS ----
        rho, a_sound = atmosphere(pos[2])
        wind_w = world.wind_at(pos[2])
        max_wind_seen = max(max_wind_seen, math.hypot(wind_w[0], wind_w[1]))
        v_air_b = q_inv_rot_vec(q, v_sub(vel, wind_w))
        v_mag = v_norm(v_air_b)
        mach = v_mag / a_sound
        max_mach = max(max_mach, mach)

        f_aero_b = (0.0, 0.0, 0.0)
        tau_aero_b = (0.0, 0.0, 0.0)
        if v_mag > 0.2 and state != "LANDED":
            q_dyn = 0.5 * rho * v_mag * v_mag
            vz_b = v_air_b[2]

            # Axial drag along body Z-axis (scales with axial velocity squared: 0.5*rho*vz_b*|vz_b|*CdA)
            q_ax = 0.5 * rho * vz_b * vz_b
            if state in ("APOGEE_STAGE_FLIP", "AERO_GLIDE_RETURN", "HOVERSLAM_PID", "TERMINAL_HOVER_SETTLE", "BLEED_SHUTOFF_SETTLE") and vz_b > 0.0:
                cda_ax = rc["descent_drag_cda_m2"] * transonic_cd_factor(mach) + (0.016 if cmd["legs_cmd"] else 0.0)
                f_drag_z = -math.copysign(q_ax * cda_ax, vz_b)
            else:
                cd_ax = (rc["cd_ascent_base"] if vz_b >= 0 else rc["cd_descent_blunt"]) * transonic_cd_factor(mach)
                f_drag_z = -math.copysign(q_ax * area_ref * cd_ax, vz_b)

            # Wing + Body normal forces (real lifting-body glide physics!)
            sin_ax = clamp(v_air_b[0] / v_mag, -1.0, 1.0)
            sin_ay = clamp(v_air_b[1] / v_mag, -1.0, 1.0)
            axial_flow = abs(vz_b / v_mag)

            # 4 composite glide wings + full-span trailing-edge aero flaps (Glauert thin-airfoil camber)
            # Note: wing airfoil lift scales with axial_flow = cos(alpha), leaving pure crossflow drag at 90 deg!
            cl_wing = 3.85
            tau_flap = 0.78
            f_wing_x = -q_dyn * rc["wing_pair_area_m2"] * (cl_wing * sin_ax * axial_flow + 1.15 * sin_ax * abs(sin_ax))
            f_wing_y = -q_dyn * rc["wing_pair_area_m2"] * (cl_wing * sin_ay * axial_flow + 1.15 * sin_ay * abs(sin_ay))
            f_flap_x = q_dyn * rc["wing_pair_area_m2"] * (cl_wing * tau_flap * math.radians(flap_x)) * axial_flow
            f_flap_y = q_dyn * rc["wing_pair_area_m2"] * (cl_wing * tau_flap * math.radians(flap_y)) * axial_flow

            # Textbook Allen & Perkins (1951) slender-body lift (2*A_ref*sin*cos) + cylinder crossflow drag (Cd=0.90*D*L*sin*|sin|)
            body_planform = rc["diameter_m"] * (2.05 if not fairing_attached else 2.65)
            f_body_x = -q_dyn * (2.0 * area_ref * sin_ax * axial_flow + 0.90 * body_planform * sin_ax * abs(sin_ax))
            f_body_y = -q_dyn * (2.0 * area_ref * sin_ay * axial_flow + 0.90 * body_planform * sin_ay * abs(sin_ay))

            f_aero_b = (f_wing_x + f_flap_x + f_body_x, f_wing_y + f_flap_y + f_body_y, f_drag_z)

            r_fin = (0.0, 0.0, rc["z_fins_cp_m"] - z_cg)
            r_bod = (0.0, 0.0, rc["z_body_cp_m"] - z_cg)
            tau_fin = v_cross(r_fin, (f_wing_x + f_flap_x, f_wing_y + f_flap_y, 0.0))
            tau_bod = v_cross(r_bod, (f_body_x, f_body_y, 0.0))
            # Roll control torque from differential flaps + aerodynamic pitch/yaw/roll damping
            tau_roll_ctrl = q_dyn * (2.0 * rc["flap_pair_area_m2"]) * 0.19 * (0.055 * flap_roll) * axial_flow
            c_damp = 0.36 * rho * v_mag * rc["wing_pair_area_m2"] * ((rc["z_fins_cp_m"] - z_cg) ** 2)
            tau_damp = (-c_damp * omega_b[0] - 0.30 * omega_b[0], -c_damp * omega_b[1] - 0.30 * omega_b[1], tau_roll_ctrl - 0.12 * omega_b[2])
            tau_aero_b = v_add(v_add(tau_fin, tau_bod), tau_damp)

        # ---- 4-LEG SPRING-DAMPER PAD CONTACT (EXPLICIT-EULER STABLE, NO BOUNCE/CLIPPING!) ----
        f_contact_w = (0.0, 0.0, 0.0)
        tau_contact_b = (0.0, 0.0, 0.0)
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
                    # Shock-strut spring-damper (5 mm static sag, zeta > 1.2, Euler eigenvalue < 0.6 << 2.0)
                    fn = max(0.0, -5500.0 * pf_w[2] - 380.0 * vf_w[2])
                    total_fn += fn
                    fx = clamp(-200.0 * vf_w[0], -0.65 * fn, 0.65 * fn)
                    fy = clamp(-200.0 * vf_w[1], -0.65 * fn, 0.65 * fn)
                    f_contact_w = v_add(f_contact_w, (fx, fy, fn))
                    tau_contact_b = v_add(tau_contact_b, v_cross(rf_b, q_inv_rot_vec(q, (fx, fy, fn))))
            # Aft hull rim safety contact (prevents sinking if a severe fault tips the vehicle)
            for a in LEG_ANGLES_RAD:
                ra_b = (0.095 * math.cos(a), 0.095 * math.sin(a), 0.0 - z_cg)
                pa_w = v_add(pos, q_rot_vec(q, ra_b))
                if pa_w[2] < 0.0:
                    va_w = v_add(vel, q_rot_vec(q, v_cross(omega_b, ra_b)))
                    fn = max(0.0, -5500.0 * pa_w[2] - 380.0 * va_w[2])
                    fx = clamp(-200.0 * va_w[0], -0.65 * fn, 0.65 * fn)
                    fy = clamp(-200.0 * va_w[1], -0.65 * fn, 0.65 * fn)
                    f_contact_w = v_add(f_contact_w, (fx, fy, fn))
                    tau_contact_b = v_add(tau_contact_b, v_cross(ra_b, q_inv_rot_vec(q, (fx, fy, fn))))

        leg_bearing_weight = (legs_touching >= 1) and (total_fn > 0.15 * mass * G0)
        if leg_bearing_weight and touchdown_t < 0.0:
            touchdown_t = t
            touchdown_vz = vel[2]
            touchdown_vh = math.hypot(vel[0], vel[1])

        # ---- RIGID-BODY INTEGRATION (6.0 m LAUNCH RAIL CONSTRAINT ON LIFTOFF) ----
        f_total_w = v_add(v_add(q_rot_vec(q, v_add(f_thrust_b, f_aero_b)), f_contact_w), (0.0, 0.0, -mass * G0))
        acc_w = v_scale(f_total_w, 1.0 / mass)
        rail_dist = v_norm(pos)
        if t < 4.0 and state == "LAUNCH" and rail_dist < env_cfg["launch_rail_length_m"]:
            bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
            a_along = v_dot(acc_w, bz_w)
            if a_along <= 0.0 and v_norm(vel) < 0.01:
                acc_w = (0.0, 0.0, 0.0)
                vel = (0.0, 0.0, 0.0)
            else:
                acc_w = v_scale(bz_w, max(0.0, a_along))
            tau_total_b = (0.0, 0.0, 0.0)
        else:
            tau_total_b = v_add(v_add(tau_thrust_b, tau_aero_b), tau_contact_b)

        vel = v_add(vel, v_scale(acc_w, dt))
        pos = v_add(pos, v_scale(vel, dt))
        omega_b = v_add(omega_b, (tau_total_b[0] / I_trans * dt, tau_total_b[1] / I_trans * dt, tau_total_b[2] / I_roll * dt))
        dq = q_mul(q, (0.0, 0.5 * omega_b[0] * dt, 0.5 * omega_b[1] * dt, 0.5 * omega_b[2] * dt))
        q = q_norm((q[0] + dq[0], q[1] + dq[1], q[2] + dq[2], q[3] + dq[3]))
        if state == "LANDED":
            omega_b = v_scale(omega_b, 0.990)

        # Jettisoned fairing + spent N2000W casing trajectories
        for sub, sub_cd, sub_area, sub_m in [(fairing_body, 1.1, 0.050, rc["fairing_mass_kg"]), (m1_body, 1.2, 0.042, m1.empty_mass_kg)]:
            if sub is not None and sub["pos"][2] > 0.0:
                sr, _ = atmosphere(sub["pos"][2])
                sv_air = v_sub(sub["vel"], wind_w)
                fd = v_scale(sv_air, -0.5 * sr * sub_cd * sub_area * v_norm(sv_air) / sub_m)
                sub["vel"] = v_add(sub["vel"], v_scale(v_add(fd, (0.0, 0.0, -G0)), dt))
                sub["pos"] = v_add(sub["pos"], v_scale(sub["vel"], dt))
                sdq = q_mul(sub["q"], (0.0, 0.5 * sub["omega"][0] * dt, 0.5 * sub["omega"][1] * dt, 0.5 * sub["omega"][2] * dt))
                sub["q"] = q_norm(tuple(sub["q"][i] + sdq[i] for i in range(4)))
                if sub["pos"][2] < 0.0:
                    sub["pos"] = (sub["pos"][0], sub["pos"][1], 0.0)
                    sub["vel"] = (0.0, 0.0, 0.0)

        if pos[2] > apogee_m:
            apogee_m = pos[2]
            apogee_xy = (pos[0], pos[1])
        if flip_done_t < 0 and state == "AERO_GLIDE_RETURN":
            flip_done_t = t

        if record_frames and (t + 1e-9 >= next_log_t):
            next_log_t += dt_log
            frames.append({
                "t": round(t, 3), "state": state,
                "pos": [round(c, 3) for c in pos],
                "vel": [round(c, 2) for c in vel],
                "q": [round(c, 5) for c in q],
                "bz_z": round(q_rot_vec(q, (0.0, 0.0, 1.0))[2], 3),
                "z_cg": round(z_cg, 3), "mass": round(mass, 3), "mach": round(mach, 3),
                "f_m1": round(f_m1_raw, 1),
                "f_m2_raw": round(f_m2_raw, 1),
                "f_m2_actual": round(f_m2_actual_mag, 1),
                "f_m2_eff": [round(c, 1) for c in f_thrust_b],
                "tvc_deg": [round(tvc_pitch, 2), round(tvc_yaw, 2)],
                "throttle_pct": round(throttle_act * 100.0, 1),
                "bleed_pct": round(bleed_now * 100.0, 2),
                "flaps": [round(flap_x, 1), round(flap_y, 1), round(flap_roll, 1)],
                "wind": [round(wind_w[0], 2), round(wind_w[1], 2)],
                "leg_deg": round(leg_deg, 1),
                "h_foot_agl": round(min_foot_z, 3),
                "fairing": None if fairing_body is None else {"pos": [round(c, 1) for c in fairing_body["pos"]], "q": [round(c, 4) for c in fairing_body["q"]]},
                "m1_case": None if m1_body is None else {"pos": [round(c, 1) for c in m1_body["pos"]], "q": [round(c, 4) for c in m1_body["q"]]},
            })

        if state == "LANDED" and (t - mcu.landed_t) >= 1.5:
            break
        if t > 10.0 and pos[2] < -0.5:
            break
        t += dt

    bz_w = q_rot_vec(q, (0.0, 0.0, 1.0))
    tilt_td_deg = math.degrees(math.acos(clamp(-bz_w[2], -1.0, 1.0)))
    pos_err = math.hypot(pos[0] - pc["target_x_m"], pos[1] - pc["target_y_m"])
    apogee_horiz_m = math.hypot(apogee_xy[0], apogee_xy[1])
    mean_bleed_pct = round(100.0 * (sum(world.bleed_samples) / len(world.bleed_samples)), 2) if world.bleed_samples else round(100.0 * world.bleed_mean, 2)
    burn_used_s = max(0.0, mcu.cutoff_t - mcu.t_m2_cmd - pc["m2_igniter_delay_s"]) if mcu.cutoff_t > 0 else 0.0

    summary = {
        "vehicle": cfg["vehicle_name"],
        "seed": world.seed,
        "rocketpy_atmosphere": ROCKETPY_ACTIVE,
        "m1_motor": f"{m1.name} ({round(m1.total_impulse_ns)} N-s, {m1.burn_time_s:.2f}s)",
        "m2_motor": f"{m2.name} ({round(m2.total_impulse_ns)} N-s, {m2.burn_time_s:.2f}s)",
        "flight_time_s": round(t, 2),
        "apogee_alt_m": round(apogee_m, 1),
        "apogee_horiz_dist_m": round(apogee_horiz_m, 1),
        "apogee_xy_m": [round(apogee_xy[0], 1), round(apogee_xy[1], 1)],
        "max_mach": round(max_mach, 2),
        "stage_time_s": round(mcu.t_stage, 2),
        "flip_done_time_s": round(flip_done_t, 2),
        "m2_ignite_time_s": round(mcu.t_m2_cmd, 2),
        "m2_ignite_alt_m": round(mcu.ignite_alt_m, 2),
        "cutoff_time_s": round(mcu.cutoff_t, 2),
        "burn_used_before_shutoff_s": round(burn_used_s, 2),
        "touchdown_time_s": round(touchdown_t, 2),
        "touchdown_xy_m": [round(pos[0], 2), round(pos[1], 2)],
        "pad_error_m": round(pos_err, 2),
        "touchdown_vz_ms": round(touchdown_vz, 3),
        "touchdown_vhoriz_ms": round(touchdown_vh, 3),
        "touchdown_tilt_deg": round(tilt_td_deg, 2),
        "max_flap_defl_deg": round(max_flap_used, 1),
        "max_tvc_gimbal_deg": round(max_tvc_used, 2),
        "max_wind_ms": round(max_wind_seen, 2),
        "closed_paddle_bleed_mean_pct": mean_bleed_pct,
        "bleed_thrust_at_shutoff_N": round(m2_bleed_thrust_at_cutoff, 1),
        "min_foot_z_m": round(min_foot_z_ever, 4),
        "final_state": state,
        "success": state == "LANDED" and abs(touchdown_vz) <= 2.2 and tilt_td_deg <= 6.0 and pos_err <= 4.0 and min_foot_z_ever >= -0.025,
    }
    return {"summary": summary, "frames": frames}, summary


if __name__ == "__main__":
    import sys
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(root, "config", "nihilo_1_mission.json"), "r", encoding="utf-8") as f:
        cfg = json.load(f)
    motors = load_thrustcurve_motors(os.path.join(root, "data", "nihilo_1_motors.json"))

    data, summary = run_nihilo_1_mission(cfg, motors, seed=cfg["earth_environment"]["seed"], record_frames=True)
    with open(os.path.join(root, "data", "nihilo_1_flight.json"), "w", encoding="utf-8") as f:
        json.dump(data, f)
    with open(os.path.join(root, "data", "nihilo_1_flight_log.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t", "state", "x", "y", "z", "vx", "vy", "vz", "h_foot_agl", "bz_z", "mass", "mach", "f_m1", "f_m2_raw", "f_m2_actual", "throttle_pct", "bleed_pct", "tvc_p", "tvc_y", "flap_x", "flap_y", "wind_x", "wind_y"])
        for fr in data["frames"]:
            w.writerow([fr["t"], fr["state"], *fr["pos"], *fr["vel"], fr["h_foot_agl"], fr["bz_z"], fr["mass"], fr["mach"], fr["f_m1"], fr["f_m2_raw"], fr["f_m2_actual"], fr["throttle_pct"], fr["bleed_pct"], *fr["tvc_deg"], fr["flaps"][0], fr["flaps"][1], *fr["wind"]])

    print("=== NIHILO-1 BASELINE FLIGHT ===")
    for k, v in summary.items():
        print(f"  {k:30s}: {v}")

    if "--monte-carlo" in sys.argv:
        idx = sys.argv.index("--monte-carlo")
        n_runs = int(sys.argv[idx + 1]) if idx + 1 < len(sys.argv) else 10
        base_seed = cfg["earth_environment"]["seed"]
        mc_results = []
        print(f"\n=== NIHILO-1 {n_runs}-SEED MONTE CARLO (ISOLATED GUSTS + 18-20% RANDOM BLEED) ===")
        for i in range(n_runs):
            s = base_seed + i
            _, summ = run_nihilo_1_mission(cfg, motors, seed=s, record_frames=False)
            mc_results.append(summ)
            ok = "PASS" if summ["success"] else "FAIL"
            print(f"  seed={s:2d} [{ok}] apogee={summ['apogee_alt_m']:6.1f}m ({summ['apogee_horiz_dist_m']:6.1f}m away) "
                  f"pad_err={summ['pad_error_m']:4.2f}m vz={summ['touchdown_vz_ms']:6.3f}m/s "
                  f"vh={summ['touchdown_vhoriz_ms']:4.2f}m/s tilt={summ['touchdown_tilt_deg']:4.2f}deg "
                  f"bleed={summ['closed_paddle_bleed_mean_pct']:5.2f}% ({summ['bleed_thrust_at_shutoff_N']:4.1f}N) "
                  f"wind_pk={summ['max_wind_ms']:4.1f}m/s state={summ['final_state']}")
        passed = sum(1 for r in mc_results if r["success"])
        with open(os.path.join(root, "data", "nihilo_1_monte_carlo.json"), "w", encoding="utf-8") as f:
            json.dump({"runs": mc_results, "passed": passed, "total": n_runs}, f, indent=2)
        print(f"=== MONTE CARLO SCORE: {passed}/{n_runs} ({100.0*passed/n_runs:.0f}%) ===")
