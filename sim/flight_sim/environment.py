"""Strictly isolated world environment: RocketPy USSA76 atmosphere, wind shear, OU gusts, and bleed."""

import math
import random
from typing import List, Optional, Tuple

try:
    from rocketpy import Environment as _RpEnv
    _RP_ENV = _RpEnv(latitude=0.0, longitude=0.0, elevation=0.0)
    _RP_ENV.set_atmospheric_model(type="standard_atmosphere")
    ROCKETPY_ACTIVE = True
except Exception:
    _RP_ENV = None
    ROCKETPY_ACTIVE = False

G0 = 9.80665
P0_PA = 101325.0


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


# Pre-tabulate ISA / RocketPy USSA76 atmosphere (0..12000 m every 50 m): (rho, speed_of_sound, pressure_pa)
_ATMO_STEP = 50.0
_ATMO_N = 241
_ATMO_TABLE: List[Tuple[float, float, float]] = []
for _i in range(_ATMO_N):
    _z = _i * _ATMO_STEP
    _T = 288.15 - 0.0065 * min(_z, 11000.0)
    _p_isa = P0_PA * ((_T / 288.15) ** (G0 / (287.05 * 0.0065)))
    if ROCKETPY_ACTIVE:
        _rho = float(_RP_ENV.density(_z))
        _cs = float(_RP_ENV.speed_of_sound(_z))
        try:
            _p = float(_RP_ENV.pressure(_z))
        except Exception:
            _p = _p_isa
    else:
        _rho = 1.225 * (_T / 288.15) ** (G0 / (287.05 * 0.0065) - 1.0)
        _cs = math.sqrt(1.4 * 287.05 * _T)
        _p = _p_isa
    _ATMO_TABLE.append((_rho, _cs, _p))


def atmosphere(z_m: float) -> Tuple[float, float, float]:
    """Returns (density_kg_m3, speed_of_sound_ms, static_pressure_pa)."""
    z = clamp(z_m, 0.0, 12000.0)
    idx = z / _ATMO_STEP
    i0 = min(_ATMO_N - 2, int(idx))
    f = idx - i0
    r0, c0, p0 = _ATMO_TABLE[i0]
    r1, c1, p1 = _ATMO_TABLE[i0 + 1]
    return r0 + f * (r1 - r0), c0 + f * (c1 - c0), p0 + f * (p1 - p0)


class HiddenWorldEnvironment:
    """Strictly isolated from the onboard flight computer!
    Owns altitude-sheared wind, continuous Ornstein-Uhlenbeck gusts,
    and randomized 18-20% supersonic closed-paddle bleed thrust."""

    def __init__(self, env_cfg: dict, seed: Optional[int] = None,
                 wind_scale: float = 1.0, gust_scale: float = 1.0):
        self.cfg = env_cfg
        self.seed = env_cfg["seed"] if seed is None else seed
        self.wind_scale = wind_scale
        self.gust_scale = gust_scale
        self.rng = random.Random(self.seed)

        self.gust_x = 0.0
        self.gust_y = 0.0
        self.gust_z = 0.0

        lo, hi = env_cfg["closed_paddle_bleed_mean_range"]
        self.bleed_mean = self.rng.uniform(lo, hi)
        self.bleed_jitter_std = env_cfg["closed_paddle_bleed_jitter_std"]
        self.bleed_live = self.bleed_mean
        self.bleed_samples: List[float] = []

        # Realistic pad QNH barometer offset (e.g., ±1200 Pa weather variation)
        self.pad_qnh_offset_pa = self.rng.gauss(0.0, 400.0)

    def step(self, dt: float) -> None:
        tau = max(0.2, self.cfg["gust_tau_s"])
        alpha = math.exp(-dt / tau)
        s_xy = self.cfg["gust_sigma_xy_ms"] * self.gust_scale * math.sqrt(max(0.0, 1.0 - alpha * alpha))
        s_z = self.cfg["gust_sigma_z_ms"] * self.gust_scale * math.sqrt(max(0.0, 1.0 - alpha * alpha))
        self.gust_x = alpha * self.gust_x + s_xy * self.rng.gauss(0.0, 1.0)
        self.gust_y = alpha * self.gust_y + s_xy * self.rng.gauss(0.0, 1.0)
        self.gust_z = alpha * self.gust_z + s_z * self.rng.gauss(0.0, 1.0)

        # Supersonic exhaust attachment bleed around closed jaws fluctuates rapidly (tau = 0.12 s)
        ab = math.exp(-dt / 0.12)
        sb = self.bleed_jitter_std * math.sqrt(max(0.0, 1.0 - ab * ab))
        self.bleed_live = clamp(
            self.bleed_mean + ab * (self.bleed_live - self.bleed_mean) + sb * self.rng.gauss(0.0, 1.0),
            0.165, 0.215,
        )

    def wind_at(self, z_m: float) -> Tuple[float, float, float]:
        f = clamp(z_m / 3500.0, 0.0, 1.0) ** 0.85
        bl = clamp((max(0.4, z_m) / 15.0) ** 0.22, 0.48, 1.0)
        ws = self.wind_scale
        wx = (ws * (self.cfg["wind_surface_x_ms"] + f * (self.cfg["wind_aloft_x_ms"] - self.cfg["wind_surface_x_ms"])) + self.gust_x) * bl
        wy = (ws * (self.cfg["wind_surface_y_ms"] + f * (self.cfg["wind_aloft_y_ms"] - self.cfg["wind_surface_y_ms"])) + self.gust_y) * bl
        wz = self.gust_z * clamp(z_m / 25.0, 0.0, 1.0)
        return (wx, wy, wz)

    def sample_bleed_fraction(self, record: bool = False) -> float:
        if record:
            self.bleed_samples.append(self.bleed_live)
        return self.bleed_live
