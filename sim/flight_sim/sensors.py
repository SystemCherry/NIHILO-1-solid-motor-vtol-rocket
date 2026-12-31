"""Hardware-accurate multi-rate raw sensor suite for NIHILO-1:
- ICM-42688-P IMU @ 200 Hz (thrust-coupled vibration, bias, lever-arm accel, +/-16g & +/-2000 dps saturation)
- BMP390 Barometer @ 50 Hz (ISA static pressure + transonic Mach static-port dip + QNH offset)
- u-blox ZED-F9P RTK-GPS @ 10 Hz (80 ms measurement latency, >8g ascent lockout, configurable dropout)
- TFmini-Plus / SF30-D LiDAR @ 100 Hz (45 m max range, low-alt exhaust-wash noise & outlier spikes)
- Touchdown microswitch OR-bus + 2S HV LiPo voltage sag"""

import math
import random
from collections import deque
from dataclasses import dataclass
from typing import Optional, Tuple

from .environment import G0, atmosphere, clamp


def _v_add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def _v_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def _q_conj(q): return (q[0], -q[1], -q[2], -q[3])
def _q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )
def _q_rot(q, v):
    r = _q_mul(_q_mul(q, (0.0, v[0], v[1], v[2])), _q_conj(q))
    return (r[1], r[2], r[3])
def _q_inv_rot(q, v): return _q_rot(_q_conj(q), v)


@dataclass
class SensorImperfections:
    """Configurable hardware realism & fault-injection knobs."""
    imu_vib_scale: float = 1.0          # Multiplier on thrust-coupled IMU vibration
    gyro_bias_rads: Tuple[float, float, float] = (0.008, -0.006, 0.005)
    accel_bias_ms2: Tuple[float, float, float] = (0.08, -0.06, 0.12)
    gyro_sigma_rads: float = 0.0045
    accel_sigma_ms2: float = 0.06
    imu_z_body_m: float = 1.38          # Avionics bay IMU Z station (lever arm from CG)
    baro_hz: float = 50.0
    baro_sigma_pa: float = 3.0          # ~0.25 m at sea level
    baro_mach_dip_pa: float = 450.0     # Transonic static-port pressure anomaly near Mach 1.0
    gps_hz: float = 10.0
    gps_latency_s: float = 0.08
    gps_pos_sigma_m: float = 0.08
    gps_vel_sigma_ms: float = 0.06
    gps_max_g_lock: float = 8.0         # ZED-F9P loses lock during 17-20 g N2000W burn!
    gps_blackout_window: Optional[Tuple[float, float]] = None  # Optional (t_start, t_end) fault
    lidar_hz: float = 100.0
    lidar_max_range_m: float = 45.0
    lidar_sigma_m: float = 0.015
    lidar_wash_spike_prob: float = 0.04 # Probability of exhaust-wash outlier spike when h < 4.5 m & M2 burning
    lidar_wash_noise_m: float = 0.06    # Extra Gaussian wash noise below 4.5 m during burn
    pad_lat_deg: float = 35.3470        # Reference launch site latitude (Mojave / FAR)
    pad_lon_deg: float = -117.8080
    pad_alt_msl_m: float = 610.0


class RawSensorSuite:
    """Generates hardware-realistic RawSensorFrame dicts for the C++ FlightComputer."""

    def __init__(self, imp: SensorImperfections, seed: int, qnh_offset_pa: float = 0.0):
        self.imp = imp
        self.rng = random.Random(seed)
        self.qnh_offset_pa = qnh_offset_pa

        self.next_baro_t = 0.0
        self.next_gps_t = 0.0
        self.next_lidar_t = 0.0
        self.last_baro_pa = 101325.0 + qnh_offset_pa
        self.last_lidar_slant = -1.0

        # GPS latency pipeline: stores (t_true, pos_w, vel_w, valid)
        self.gps_pipe: deque = deque()
        self.last_gps = (imp.pad_lat_deg, imp.pad_lon_deg, imp.pad_alt_msl_m, (0.0, 0.0, 0.0), True, 14)

    def sample(
        self,
        t_s: float,
        pos_w: Tuple[float, float, float],
        vel_w: Tuple[float, float, float],
        acc_w_true: Tuple[float, float, float],
        q_b2w: Tuple[float, float, float, float],
        omega_b: Tuple[float, float, float],
        alpha_b: Tuple[float, float, float],
        z_cg: float,
        mach: float,
        thrust_n: float,
        m2_burning: bool,
        leg_touch: bool,
        arm_switch: bool,
        servo_load_01: float,
        sensor_z_body: float = 2.050,
    ) -> dict:
        imp = self.imp
        # 1. IMU specific force at IMU mounting station (includes lever-arm centripetal + tangential accel!)
        r_imu_b = (0.0, 0.0, imp.imu_z_body_m - z_cg)
        spec_cg_b = _q_inv_rot(q_b2w, (acc_w_true[0], acc_w_true[1], acc_w_true[2] + G0))
        a_tang = _v_cross(alpha_b, r_imu_b)
        a_cent = _v_cross(omega_b, _v_cross(omega_b, r_imu_b))
        spec_imu_b = _v_add(spec_cg_b, _v_add(a_tang, a_cent))

        # Thrust-coupled structural vibration (elastomer-isolated avionics bay)
        vib_g = imp.imu_vib_scale * (0.0012 * thrust_n)       # ~3.4 m/s^2 RMS at 2800 N, ~0.41 m/s^2 at 340 N
        vib_w = imp.imu_vib_scale * (0.000035 * thrust_n)     # ~0.10 rad/s RMS at 2800 N, ~0.012 rad/s at 340 N

        # ICM-42688-P saturation limits: +/-16 g (+/-156.9 m/s^2), +/-2000 dps (+/-34.9 rad/s)
        acc_max = 16.0 * G0
        gyr_max = math.radians(2000.0)
        ax = clamp(spec_imu_b[0] + imp.accel_bias_ms2[0] + self.rng.gauss(0.0, imp.accel_sigma_ms2 + vib_g), -acc_max, acc_max)
        ay = clamp(spec_imu_b[1] + imp.accel_bias_ms2[1] + self.rng.gauss(0.0, imp.accel_sigma_ms2 + vib_g), -acc_max, acc_max)
        az = clamp(spec_imu_b[2] + imp.accel_bias_ms2[2] + self.rng.gauss(0.0, imp.accel_sigma_ms2 + vib_g), -acc_max, acc_max)

        gx = clamp(omega_b[0] + imp.gyro_bias_rads[0] + self.rng.gauss(0.0, imp.gyro_sigma_rads + vib_w), -gyr_max, gyr_max)
        gy = clamp(omega_b[1] + imp.gyro_bias_rads[1] + self.rng.gauss(0.0, imp.gyro_sigma_rads + vib_w), -gyr_max, gyr_max)
        gz = clamp(omega_b[2] + imp.gyro_bias_rads[2] + self.rng.gauss(0.0, imp.gyro_sigma_rads + vib_w), -gyr_max, gyr_max)

        # 1b. 3-axis Magnetometer (Earth field at ~35 deg N: inclination ~60 deg down, +North +Down)
        mag_earth_w = (0.08, 0.49, -0.868)
        mag_b_true = _q_inv_rot(q_b2w, mag_earth_w)
        # Servo current magnetic disturbance + white noise
        mag_sigma = 0.015 + 0.025 * clamp(servo_load_01, 0.0, 1.0)
        mx = mag_b_true[0] + self.rng.gauss(0.0, mag_sigma)
        my = mag_b_true[1] + self.rng.gauss(0.0, mag_sigma)
        mz = mag_b_true[2] + self.rng.gauss(0.0, mag_sigma)

        # 2. Barometer @ 50 Hz (ISA pressure + QNH + transonic Mach static-port dip)
        baro_new = 0
        if t_s + 1e-9 >= self.next_baro_t:
            self.next_baro_t += 1.0 / imp.baro_hz
            baro_new = 1
            _, _, p_true = atmosphere(pos_w[2])
            # Multiplicative meteorological QNH scaling + transonic static-port dip near Mach 0.98
            qnh_scale = (101325.0 + self.qnh_offset_pa) / 101325.0
            mach_dip = imp.baro_mach_dip_pa * math.exp(-((mach - 0.98) / 0.14) ** 2)
            self.last_baro_pa = max(1000.0, p_true * qnh_scale - mach_dip + self.rng.gauss(0.0, imp.baro_sigma_pa))

        # 3. RTK-GPS @ 10 Hz with 80 ms latency, >8g ascent lockout, and optional blackout fault
        g_total = math.sqrt(spec_cg_b[0]**2 + spec_cg_b[1]**2 + spec_cg_b[2]**2) / G0
        in_blackout = (
            imp.gps_blackout_window is not None
            and imp.gps_blackout_window[0] <= t_s <= imp.gps_blackout_window[1]
        )
        gps_ok_now = (g_total <= imp.gps_max_g_lock) and (not in_blackout)
        self.gps_pipe.append((t_s, pos_w, vel_w, gps_ok_now))
        while len(self.gps_pipe) > 1 and (t_s - self.gps_pipe[0][0]) > imp.gps_latency_s:
            self.gps_pipe.popleft()

        gps_new = 0
        if t_s + 1e-9 >= self.next_gps_t:
            self.next_gps_t += 1.0 / imp.gps_hz
            gps_new = 1
            _, p_del, v_del, ok_del = self.gps_pipe[0]
            if ok_del:
                r_earth = 6378137.0
                nx = p_del[0] + self.rng.gauss(0.0, imp.gps_pos_sigma_m)
                ny = p_del[1] + self.rng.gauss(0.0, imp.gps_pos_sigma_m)
                nz = p_del[2] + self.rng.gauss(0.0, imp.gps_pos_sigma_m * 1.4)
                lat = imp.pad_lat_deg + math.degrees(ny / r_earth)
                lon = imp.pad_lon_deg + math.degrees(nx / (r_earth * math.cos(math.radians(imp.pad_lat_deg))))
                alt = imp.pad_alt_msl_m + nz
                vn = (
                    v_del[0] + self.rng.gauss(0.0, imp.gps_vel_sigma_ms),
                    v_del[1] + self.rng.gauss(0.0, imp.gps_vel_sigma_ms),
                    v_del[2] + self.rng.gauss(0.0, imp.gps_vel_sigma_ms * 1.2),
                )
                self.last_gps = (lat, lon, alt, vn, True, 14)
            else:
                self.last_gps = (self.last_gps[0], self.last_gps[1], self.last_gps[2], self.last_gps[3], False, 2)

        # 4. Downward LiDAR @ 100 Hz with low-altitude K185W exhaust-wash noise & spikes
        lidar_new = 0
        if t_s + 1e-9 >= self.next_lidar_t:
            self.next_lidar_t += 1.0 / imp.lidar_hz
            lidar_new = 1
            bz = _q_rot(q_b2w, (0.0, 0.0, 1.0))
            if bz[2] < -0.35:
                p_sens = _v_add(pos_w, _q_rot(q_b2w, (0.0, 0.0, sensor_z_body - z_cg)))
                slant = p_sens[2] / (-bz[2])
                if 0.02 <= slant <= imp.lidar_max_range_m:
                    sigma = imp.lidar_sigma_m
                    if m2_burning and slant < 4.5:
                        sigma += imp.lidar_wash_noise_m
                        if self.rng.random() < imp.lidar_wash_spike_prob:
                            # Exhaust plume / dust return spike!
                            slant = max(0.05, slant + self.rng.choice([-1.0, 1.0]) * self.rng.uniform(0.8, 6.0))
                    self.last_lidar_slant = max(0.02, slant + self.rng.gauss(0.0, sigma))
                else:
                    self.last_lidar_slant = -1.0
            else:
                self.last_lidar_slant = -1.0

        # 5. 2S HV LiPo bus voltage with realistic load sag
        vbat = 8.25 - 0.55 * clamp(servo_load_01, 0.0, 1.0) + self.rng.gauss(0.0, 0.015)

        lat, lon, alt, v_gps, g_val, g_sats = self.last_gps
        return {
            "t_s": t_s,
            "accel_b": (ax, ay, az),
            "gyro_b": (gx, gy, gz),
            "mag_b": (mx, my, mz),
            "baro_pa": self.last_baro_pa,
            "baro_new": baro_new,
            "gps_new": gps_new,
            "gps_valid": 1 if g_val else 0,
            "gps_sats": g_sats,
            "gps_lat_deg": lat,
            "gps_lon_deg": lon,
            "gps_alt_msl_m": alt,
            "gps_vel_enu": v_gps,
            "lidar_slant_m": self.last_lidar_slant,
            "lidar_new": lidar_new,
            "leg_touch": 1 if leg_touch else 0,
            "arm_switch": 1 if arm_switch else 0,
            "bench_mode_req": 0,
            "vbat_v": vbat,
        }
