import json
import math
import os

# Propellant & gas constants (AP/HTPB/5% Al representative, MIT AIAA paper Table 1)
GAMMA = 1.20
R_GAS = 315.0        # J / (kg*K)
TC_K = 2366.0        # K
PC_PEAK_PA = 5.8e6   # Pa
PC_AVG_PA = 4.74e6   # Pa
PA_PA = 101325.0     # Pa

# Motor targets (AeroTech J275W, RMS-54/852)
F_PEAK_N = 336.4
F_AVG_N = 275.0
F_HOVER_N = 105.6

# Single-throat 54 mm graphite De Laval nozzle geometry
DT_MM = 7.00
DE_MM = 19.50
R_EXIT_MM = DE_MM / 2.0
HALF_ANGLE_DEG = 15.0

# 4-Paddle compound clamshell geometry
R_HINGE_MM = 18.0
Z_HINGE_MM = 2.0      # downstream of nozzle exit plane
R_HORN_PADDLE_MM = 24.0
R_HORN_SERVO_MM = 14.0
PUSHROD_LEN_MM = 58.0
PUSHROD_CORE_D_MM = 2.50  # M3 minor thread root diameter (conservative)
HINGE_PIN_D_MM = 4.00     # M4 316-SS double-shear shoulder bolt
CURTAIN_H_MM = 11.5       # open radial escape gap height when paddles clamp shut
CURTAIN_ETA = 0.82        # blockage factor from 4 narrow clevis forks
CLOSE_ANGLE_DEG = 58.0

# Vehicle & servo parameters
ROCKET_MASS_KG = 10.6
I_TRANS_KG_M2 = 4.10
NOZZLE_TO_CG_M = 0.78
HULL_ID_MM = 186.0
MOTOR_OD_MM = 54.0
COLLAR_WALL_MM = 4.0
SERVO_DEPTH_MM = 38.5
DS3235_PRO_74V_NM = 4.02   # 41 kg-cm @ 7.4 V
DS3235_PRO_84V_NM = 4.41   # 45 kg-cm @ 8.4 V


def compute_nozzle():
    me = math.sqrt((2.0 / (GAMMA - 1.0)) * ((PC_PEAK_PA / PA_PA) ** ((GAMMA - 1.0) / GAMMA) - 1.0))
    te = TC_K / (1.0 + 0.5 * (GAMMA - 1.0) * me * me)
    ve = me * math.sqrt(GAMMA * R_GAS * te)
    cf = math.sqrt(
        (2.0 * GAMMA ** 2 / (GAMMA - 1.0))
        * (2.0 / (GAMMA + 1.0)) ** ((GAMMA + 1.0) / (GAMMA - 1.0))
        * (1.0 - (PA_PA / PC_PEAK_PA) ** ((GAMMA - 1.0) / GAMMA))
    ) * 0.96
    at_mm2 = math.pi * (DT_MM * 0.5) ** 2
    ae_mm2 = math.pi * (DE_MM * 0.5) ** 2
    eps = ae_mm2 / at_mm2
    eps_ideal = (1.0 / me) * ((2.0 / (GAMMA + 1.0)) * (1.0 + 0.5 * (GAMMA - 1.0) * me * me)) ** ((GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)))
    div_len_mm = (R_EXIT_MM - DT_MM * 0.5) / math.tan(math.radians(HALF_ANGLE_DEG))
    curtain_mm2 = 2.0 * math.pi * R_EXIT_MM * CURTAIN_H_MM * CURTAIN_ETA
    return {
        "mach_exit": round(me, 2),
        "temp_exit_k": round(te, 1),
        "vel_exit_ms": round(ve, 1),
        "cf_peak": round(cf, 3),
        "throat_d_mm": DT_MM,
        "exit_d_mm": DE_MM,
        "throat_area_mm2": round(at_mm2, 2),
        "exit_area_mm2": round(ae_mm2, 2),
        "expansion_ratio": round(eps, 2),
        "expansion_ratio_ideal": round(eps_ideal, 2),
        "diverging_length_mm": round(div_len_mm, 2),
        "curtain_escape_area_mm2": round(curtain_mm2, 1),
        "curtain_to_throat_ratio": round(curtain_mm2 / at_mm2, 2),
        "curtain_to_exit_ratio": round(curtain_mm2 / ae_mm2, 2),
    }


def flat_cone_comparison():
    return {str(deg): round(math.cos(math.radians(deg)), 3) for deg in (45, 65, 80, 90, 92, 98)}


def single_paddle_tvc_sweep(f_raw: float):
    rows = []
    for theta in (0, 10, 20, 30, 38, 48, 58):
        if theta <= 38:
            # Zone 1: 22 deg tip oblique-shock ramp enters supersonic plume boundary
            u = theta / 38.0
            frac_jet = 0.52 * (u ** 1.15)
            turn_deg = 22.0 + 30.0 * u
            f_side = f_raw * frac_jet * math.sin(math.radians(turn_deg)) * 0.90
            f_axial = f_raw * (1.0 - frac_jet + frac_jet * math.cos(math.radians(turn_deg)))
            eff_gimbal = math.degrees(math.atan2(f_side, max(1e-6, f_axial)))
        else:
            # Zone 2: Concave R=14.5mm radial diverter bowl turns flow past 90 deg
            u = (theta - 38.0) / 20.0
            frac_jet = 0.52 + 0.48 * u
            turn_deg = 52.0 + 40.0 * u
            f_side = f_raw * (1.0 - u) * 0.52 * math.sin(math.radians(52.0)) * 0.90
            f_axial = f_raw * max(0.0, (1.0 - frac_jet) + frac_jet * math.cos(math.radians(turn_deg)))
            eff_gimbal = math.degrees(math.atan2(f_side, max(1.0, f_axial))) if f_axial > 2.0 else 0.0
        rows.append({
            "paddle_deg": theta,
            "jet_intercepted_pct": round(100.0 * frac_jet, 1),
            "flow_turn_deg": round(turn_deg, 1),
            "f_side_n": round(f_side, 1),
            "f_axial_n": round(f_axial, 1),
            "axial_pct": round(100.0 * f_axial / f_raw, 1),
            "eff_gimbal_deg": round(eff_gimbal, 1),
        })
    return rows


def recovery_and_structural_checks():
    # TVC recovery from 95 deg knockdown using conservative 85 N & 105 N side force
    recovery = {}
    for fs in (55.0, 85.0, 105.0, 120.0):
        alpha = (fs * NOZZLE_TO_CG_M) / I_TRANS_KG_M2
        t_95 = 2.0 * math.sqrt(math.radians(95.0) / alpha)
        recovery[f"{int(fs)}N"] = {
            "alpha_deg_s2": round(math.degrees(alpha), 1),
            "time_95deg_s": round(t_95, 2),
        }

    # Worst-case full-clamp load at F_peak = 336.4 N (1/4 jet per paddle, turned 92 deg)
    fz_p = (F_PEAK_N / 4.0) * (1.0 - math.cos(math.radians(92.0)))
    fr_out = 28.0
    m_hinge_peak = fz_p * (0.0180 - 0.0075) + fr_out * 0.0110
    m_hinge_hover = m_hinge_peak * (F_HOVER_N / F_PEAK_N)

    ma = R_HORN_PADDLE_MM / R_HORN_SERVO_MM
    tau_servo_peak = m_hinge_peak / ma
    tau_servo_hover = m_hinge_hover / ma
    f_rod_peak = m_hinge_peak / (R_HORN_PADDLE_MM * 0.001)

    # M3 304-SS pushrod Euler buckling (conservative 2.5 mm root diameter, pin-pin K=1.0)
    e_ss = 193e9
    i_rod = math.pi * ((PUSHROD_CORE_D_MM * 0.001) ** 4) / 64.0
    f_euler = (math.pi ** 2 * e_ss * i_rod) / ((PUSHROD_LEN_MM * 0.001) ** 2)

    # M4 316-SS double-shear hinge pin
    a_shear = 2.0 * math.pi * ((HINGE_PIN_D_MM * 0.0005) ** 2)
    tau_pin_mpa = (math.hypot(fz_p + f_rod_peak, fr_out) / a_shear) / 1e6

    # Radial clearance inside 186 mm hull ID
    r_servo_outer = MOTOR_OD_MM * 0.5 + COLLAR_WALL_MM + SERVO_DEPTH_MM
    hull_clearance = HULL_ID_MM * 0.5 - r_servo_outer

    # Kinematics: 58 deg paddle travel at 1.714:1 lever ratio
    servo_stroke_deg = CLOSE_ANGLE_DEG * ma
    slew_time_s = (servo_stroke_deg / 60.0) * 0.095  # DS3235 PRO @ 8.4V

    return {
        "recovery_from_95deg": recovery,
        "fz_per_paddle_peak_n": round(fz_p, 1),
        "m_hinge_peak_nm": round(m_hinge_peak, 3),
        "m_hinge_hover_nm": round(m_hinge_hover, 3),
        "mechanical_advantage": round(ma, 3),
        "servo_stroke_deg": round(servo_stroke_deg, 1),
        "full_close_time_s": round(slew_time_s, 3),
        "tau_servo_peak_nm": round(tau_servo_peak, 3),
        "tau_servo_hover_nm": round(tau_servo_hover, 3),
        "servo_fos_peak_74v": round(DS3235_PRO_74V_NM / tau_servo_peak, 2),
        "servo_fos_peak_84v": round(DS3235_PRO_84V_NM / tau_servo_peak, 2),
        "servo_fos_hover_74v": round(DS3235_PRO_74V_NM / tau_servo_hover, 1),
        "pushrod_force_peak_n": round(f_rod_peak, 1),
        "pushrod_euler_crit_n": round(f_euler, 0),
        "pushrod_buckling_fos": round(f_euler / f_rod_peak, 1),
        "hinge_pin_shear_mpa": round(tau_pin_mpa, 1),
        "hinge_pin_fos": round(170.0 / tau_pin_mpa, 1),
        "servo_outer_radius_mm": round(r_servo_outer, 1),
        "hull_radial_clearance_mm": round(hull_clearance, 1),
    }


def main():
    report = {
        "nozzle": compute_nozzle(),
        "flat_cone_axial_remaining": flat_cone_comparison(),
        "tvc_sweep_peak_336N": single_paddle_tvc_sweep(F_PEAK_N),
        "tvc_sweep_avg_275N": single_paddle_tvc_sweep(F_AVG_N),
        "checks": recovery_and_structural_checks(),
    }
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_path = os.path.join(root, "data", "tvc_paddle_analysis.json")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
