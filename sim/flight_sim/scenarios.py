"""Standardized fault-injection & stress-test scenarios for NIHILO-1 / VESPER TVC v6.2."""

from typing import Dict, Tuple
from .plant import PlantOverrides
from .sensors import SensorImperfections


def get_stress_scenarios() -> Dict[str, Tuple[int, PlantOverrides]]:
    """Returns dict of scenario_name -> (seed, PlantOverrides)."""
    return {
        "nominal_seed42": (
            42,
            PlantOverrides(),
        ),
        "gust_storm_seed43": (
            43,
            PlantOverrides(),
        ),
        "heavy_backlash_1deg": (
            42,
            PlantOverrides(tvc_backlash_deg=1.0, tvc_resolution_deg=0.25),
        ),
        "imu_vibration_3x": (
            42,
            PlantOverrides(sensors=SensorImperfections(imu_vib_scale=3.0)),
        ),
        "lidar_heavy_washout": (
            42,
            PlantOverrides(sensors=SensorImperfections(lidar_wash_spike_prob=0.25, lidar_wash_noise_m=0.18)),
        ),
        "gps_blackout_descent_10s": (
            42,
            PlantOverrides(sensors=SensorImperfections(gps_blackout_window=(55.0, 65.0))),
        ),
        "motor_cold_low_impulse": (
            42,
            PlantOverrides(m2_impulse_scale=0.94, m2_burn_rate_scale=0.95, m2_igniter_delay_s=0.22),
        ),
        "motor_hot_high_impulse": (
            42,
            PlantOverrides(m2_impulse_scale=1.06, m2_burn_rate_scale=1.05, m2_igniter_delay_s=0.10),
        ),
        "thrust_misalign_and_roll": (
            42,
            PlantOverrides(m2_misalign_x_deg=0.4, m2_misalign_y_deg=-0.35, m2_roll_swirl_nm_per_n=0.002, fin_cant_deg=0.6),
        ),
    }
