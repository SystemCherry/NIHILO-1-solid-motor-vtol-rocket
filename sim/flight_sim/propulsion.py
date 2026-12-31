"""Solid-motor thrust curve loader & realistic batch dispersion / misalignment models."""

import json
import math
from dataclasses import dataclass
from typing import Dict, List, Tuple


@dataclass
class MotorCurve:
    name: str
    loaded_mass_kg: float
    propellant_mass_kg: float
    points: List[Tuple[float, float]]
    impulse_scale: float = 1.0
    burn_rate_scale: float = 1.0
    thrust_misalign_x_deg: float = 0.0
    thrust_misalign_y_deg: float = 0.0
    roll_swirl_nm_per_n: float = 0.0

    @property
    def burn_time_s(self) -> float:
        return self.points[-1][0] / max(0.5, self.burn_rate_scale)

    @property
    def empty_mass_kg(self) -> float:
        return self.loaded_mass_kg - self.propellant_mass_kg

    @property
    def total_impulse_ns(self) -> float:
        base = sum(0.5 * (f0 + f1) * (t1 - t0) for (t0, f0), (t1, f1) in zip(self.points[:-1], self.points[1:]))
        return base * self.impulse_scale

    def thrust_at(self, t: float) -> float:
        t_scaled = t * self.burn_rate_scale
        if t_scaled <= 0.0 or t_scaled >= self.points[-1][0]:
            return 0.0
        for (t0, f0), (t1, f1) in zip(self.points[:-1], self.points[1:]):
            if t0 <= t_scaled <= t1:
                f_nom = f1 if t1 == t0 else f0 + ((t_scaled - t0) / (t1 - t0)) * (f1 - f0)
                return f_nom * self.impulse_scale * self.burn_rate_scale
        return 0.0

    def with_dispersion(self, impulse_scale: float = 1.0, burn_rate_scale: float = 1.0,
                        misalign_x_deg: float = 0.0, misalign_y_deg: float = 0.0,
                        roll_swirl_nm_per_n: float = 0.0) -> "MotorCurve":
        return MotorCurve(
            name=self.name,
            loaded_mass_kg=self.loaded_mass_kg,
            propellant_mass_kg=self.propellant_mass_kg,
            points=self.points,
            impulse_scale=impulse_scale,
            burn_rate_scale=burn_rate_scale,
            thrust_misalign_x_deg=misalign_x_deg,
            thrust_misalign_y_deg=misalign_y_deg,
            roll_swirl_nm_per_n=roll_swirl_nm_per_n,
        )


def load_thrustcurve_motors(path: str) -> Dict[str, MotorCurve]:
    with open(path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    out: Dict[str, MotorCurve] = {}
    for k, d in raw.items():
        hdr = d["header"]
        prop_kg = float(hdr[4])
        wet_kg = float(hdr[5])
        pts = [(float(p[0]), float(p[1])) for p in d["points"]]
        out[k] = MotorCurve(
            name=f"AeroTech {hdr[0]}",
            loaded_mass_kg=wet_kg,
            propellant_mass_kg=prop_kg,
            points=pts,
        )
    return out
