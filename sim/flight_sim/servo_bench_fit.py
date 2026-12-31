"""Bench Servo Step-Response Verification Tool (inspired by AeroVECTOR Servo.test).
Simulates and plots the loaded AGFRC A50BHL servo + linkage backlash/quantization model
for step sizes (5 deg, 15 deg, 40 deg horn = 1 deg, 3 deg, 8 deg gimbal) so you can match
physical bench test videos/encoder logs 1:1."""

import json
import os
import sys

_SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _SIM_DIR not in sys.path:
    sys.path.insert(0, _SIM_DIR)

from flight_sim.actuators import HardwareServoModel


def run_step_characterization(step_deg: float = 40.0, backlash_deg: float = 0.25, resolution_deg: float = 0.15):
    root = os.path.dirname(_SIM_DIR)
    with open(os.path.join(root, "config", "nihilo_1_mission.json"), "r", encoding="utf-8") as f:
        rc = json.load(f)["rocket_inputs"]

    dt = 0.001
    delay_steps = max(1, int(round(rc.get("servo_delay_s", 0.008) / dt)))
    horn_vmax = rc["tvc_gimbal_rate_dps"] * 5.0
    horn_amax = rc.get("tvc_gimbal_accel_dps2", 2200.0) * 5.0

    srv = HardwareServoModel(
        x0=0.0,
        wn=rc.get("tvc_servo_wn_rads", 52.0),
        zeta=rc.get("tvc_servo_zeta", 0.80),
        vmax=horn_vmax,
        amax=horn_amax,
        delay_steps=delay_steps,
        resolution=resolution_deg,
        backlash_half=backlash_deg,
        pwm_period_s=1.0 / 333.0,
    )

    t10 = t90 = None
    peak = 0.0
    for i in range(400):
        t = i * dt
        cmd = step_deg if t >= 0.02 else 0.0
        y = srv.step(cmd, dt, -52.0, 52.0, vbat_scale=1.0)
        peak = max(peak, y)
        if t10 is None and y >= 0.10 * step_deg:
            t10 = t - 0.02
        if t90 is None and y >= 0.90 * step_deg:
            t90 = t - 0.02

    overshoot_pct = max(0.0, 100.0 * (peak - step_deg) / max(1e-6, step_deg))
    print(f"Step {step_deg:4.1f} deg horn (~{step_deg/5.0:3.1f} deg gimbal) | "
          f"t10={1000*(t10 or 0):5.1f} ms | t90={1000*(t90 or 0):5.1f} ms | "
          f"rise={1000*((t90 or 0)-(t10 or 0)):5.1f} ms | overshoot={overshoot_pct:4.1f}% | "
          f"steady={y:5.2f} deg (backlash=+-{backlash_deg} deg)")


if __name__ == "__main__":
    print("=== AGFRC A50BHL Loaded VESPER v6.2 Horn Step Characterization ===")
    for deg in (5.0, 15.0, 40.0):
        run_step_characterization(step_deg=deg)
