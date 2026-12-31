"""NIHILO-1 / VESPER TVC v6.2 — One-Stop Flight Test Simulator CLI (SIL + HIL + Monte Carlo).

Usage:
  py sim/flight_sim/run_sim.py                     # Baseline flight (exact C++17 firmware SIL)
  py sim/flight_sim/run_sim.py --monte-carlo 20    # 20-seed Monte Carlo
  py sim/flight_sim/run_sim.py --stress-suite      # Full fault-injection & hardware stress suite
  py sim/flight_sim/run_sim.py --hil COM5          # Live Hardware-in-the-Loop on real ESP32-S3
"""

import argparse
import json
import os
import sys
import time

# Allow running as `py sim/flight_sim/run_sim.py` from repo root
_SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _SIM_DIR not in sys.path:
    sys.path.insert(0, _SIM_DIR)

from flight_sim.fc_bridge import ESP32SerialHIL, ensure_sil_dll
from flight_sim.plant import PlantOverrides, run_flight_test
from flight_sim.propulsion import load_thrustcurve_motors
from flight_sim.scenarios import get_stress_scenarios


def main():
    parser = argparse.ArgumentParser(description="NIHILO-1 6-DOF Flight Test Simulator (C++17 SIL / ESP32 HIL)")
    parser.add_argument("--seed", type=int, default=None, help="Random seed (defaults to mission config)")
    parser.add_argument("--monte-carlo", type=int, default=0, help="Run N-seed Monte Carlo sweep")
    parser.add_argument("--stress-suite", action="store_true", help="Run standardized hardware/fault stress suite")
    parser.add_argument("--hil", type=str, default=None, help="Run live Serial HIL on ESP32-S3 COM port (e.g. COM5)")
    parser.add_argument("--baud", type=int, default=921600, help="HIL USB-Serial baud rate")
    parser.add_argument("--rebuild-sil", action="store_true", help="Force recompile of C++17 SIL DLL")
    args = parser.parse_args()

    root = os.path.dirname(_SIM_DIR)
    with open(os.path.join(root, "config", "nihilo_1_mission.json"), "r", encoding="utf-8") as f:
        cfg = json.load(f)
    motors = load_thrustcurve_motors(os.path.join(root, "data", "nihilo_1_motors.json"))

    # Auto-compile C++17 firmware core DLL if needed
    ensure_sil_dll(force_rebuild=args.rebuild_sil)

    if args.hil:
        print(f"=== NIHILO-1 LIVE ESP32-S3 SERIAL HIL ({args.hil} @ {args.baud} baud) ===")
        hil = ESP32SerialHIL(args.hil, baud=args.baud)
        try:
            data, summ = run_flight_test(cfg, motors, seed=args.seed, fc_bridge=hil, record_frames=True)
        finally:
            hil.close()
        _print_summary("ESP32-S3 HIL FLIGHT", summ)
        return

    if args.stress_suite:
        scenarios = get_stress_scenarios()
        print(f"\n=== NIHILO-1 HARDWARE & FAULT STRESS SUITE ({len(scenarios)} SCENARIOS, C++17 SIL) ===")
        results = {}
        passed = 0
        upright = 0
        for name, (sc_seed, ov) in scenarios.items():
            t0 = time.perf_counter()
            _, s = run_flight_test(cfg, motors, seed=sc_seed, overrides=ov, record_frames=False)
            dt_wall = time.perf_counter() - t0
            results[name] = s
            if s["success"]:
                passed += 1
            if s["upright"]:
                upright += 1
            tag = "PASS" if s["success"] else ("UPRIGHT" if s["upright"] else "FAIL")
            print(
                f"  {name:26s} [{tag:7s}] pad={s['pad_error_m']:5.2f}m vz={s['touchdown_vz_ms']:6.2f}m/s "
                f"vh={s['touchdown_vhoriz_ms']:4.2f}m/s tilt={s['touchdown_tilt_deg']:5.2f}deg "
                f"est_pos={s['est_pos_rmse_m']:4.2f}m est_att={s['est_att_rmse_deg']:4.2f}deg "
                f"lid_rej={s['lidar_spikes_rejected']:2d} state={s['final_state']:13s} ({dt_wall:.2f}s)"
            )
        print(f"=== STRESS SUITE: {passed}/{len(scenarios)} BULLSEYE PASS, {upright}/{len(scenarios)} UPRIGHT ===")
        out_path = os.path.join(root, "data", "nihilo_1_sil_stress_suite.json")
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump({"passed": passed, "upright": upright, "total": len(scenarios), "scenarios": results}, f, indent=2)
        return

    if args.monte_carlo > 0:
        n_runs = args.monte_carlo
        base_seed = cfg["earth_environment"]["seed"] if args.seed is None else args.seed
        print(f"\n=== NIHILO-1 {n_runs}-SEED MONTE CARLO (EXACT C++17 FIRMWARE SIL + RAW SENSORS + BACKLASH) ===")
        runs = []
        t_all = time.perf_counter()
        for i in range(n_runs):
            s_id = base_seed + i
            _, s = run_flight_test(cfg, motors, seed=s_id, overrides=PlantOverrides(), record_frames=False)
            runs.append(s)
            tag = "PASS" if s["success"] else ("UPRIGHT" if s["upright"] else "FAIL")
            print(
                f"  seed={s_id:3d} [{tag:7s}] apogee={s['apogee_alt_m']:6.1f}m pad={s['pad_error_m']:5.2f}m "
                f"vz={s['touchdown_vz_ms']:6.2f}m/s vh={s['touchdown_vhoriz_ms']:4.2f}m/s "
                f"tilt={s['touchdown_tilt_deg']:5.2f}deg wind={s['max_wind_ms']:4.1f}m/s "
                f"est_pos={s['est_pos_rmse_m']:4.2f}m state={s['final_state']}"
            )
        passed = sum(1 for r in runs if r["success"])
        upright = sum(1 for r in runs if r["upright"])
        print(
            f"=== MONTE CARLO SCORE: {passed}/{n_runs} ({100.0*passed/n_runs:.0f}%) BULLSEYE | "
            f"{upright}/{n_runs} ({100.0*upright/n_runs:.0f}%) UPRIGHT | wall={time.perf_counter()-t_all:.1f}s ==="
        )
        out_path = os.path.join(root, "data", "nihilo_1_sil_monte_carlo.json")
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump({"passed": passed, "upright": upright, "total": n_runs, "runs": runs}, f, indent=2)
        return

    # Single baseline flight
    t0 = time.perf_counter()
    data, summ = run_flight_test(cfg, motors, seed=args.seed, overrides=PlantOverrides(), record_frames=True)
    dt_wall = time.perf_counter() - t0
    _print_summary(f"NIHILO-1 BASELINE C++17 SIL FLIGHT ({dt_wall:.2f}s wall)", summ)
    out_path = os.path.join(root, "data", "nihilo_1_sil_flight.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(data, f)


def _print_summary(title: str, summ: dict) -> None:
    print(f"\n=== {title} ===")
    for k, v in summ.items():
        print(f"  {k:30s}: {v}")


if __name__ == "__main__":
    main()
