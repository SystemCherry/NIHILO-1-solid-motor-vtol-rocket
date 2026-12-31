"""High-AoA nonlinear low-aspect-ratio (LAR/ULAR) wing/flap + slender-body aerodynamics.
Informed by AeroVECTOR wind-tunnel low-AR curves (0..90 deg AoA) and Allen & Perkins (1951)."""

import math
from typing import Tuple
from .environment import clamp


def transonic_cd_factor(mach: float) -> float:
    if mach < 0.78:
        return 1.0
    if mach < 1.08:
        x = (mach - 0.78) / 0.30
        return 1.0 + 0.90 * x * x
    if mach < 1.65:
        return 1.90 - 0.45 * ((mach - 1.08) / 0.57)
    return 1.45


def lar_wing_normal_coeff(alpha_rad: float, cl_slope: float = 3.85) -> float:
    """Nonlinear normal-force coefficient C_N(alpha) for low-aspect-ratio composite wings
    across 0..90 deg AoA (smoothly captures vortex-lift peak around 35-40 deg and
    flat-plate post-stall plateau C_D_max ~ 1.18 at 90 deg, matching wind-tunnel data)."""
    a = abs(alpha_rad)
    s = math.sin(a)
    c = math.cos(a)
    # Attached potential lift + vortex-lift transition + crossflow flat-plate drag
    cn_attached = cl_slope * s * c
    # Smooth stall blend peaking near 38 deg (0.66 rad)
    stall_blend = 0.5 * (1.0 + math.tanh((a - 0.66) / 0.18))
    cn_vortex = 1.22 * math.sin(2.0 * min(a, 0.5 * math.pi)) * 0.55 + 1.18 * s * s
    cn = (1.0 - stall_blend) * (cn_attached + 0.35 * s * s) + stall_blend * cn_vortex
    return math.copysign(cn, alpha_rad)


def compute_aero_forces_torques(
    rc: dict,
    v_air_b: Tuple[float, float, float],
    omega_b: Tuple[float, float, float],
    rho: float,
    a_sound: float,
    z_cg: float,
    flap_x_deg: float,
    flap_y_deg: float,
    flap_roll_deg: float,
    fairing_attached: bool,
    legs_deployed: bool,
    descending_attitude: bool,
    fin_cant_deg: float = 0.0,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], float]:
    """Returns (f_aero_b, tau_aero_b, mach)."""
    vx, vy, vz = v_air_b
    v_mag = math.sqrt(vx * vx + vy * vy + vz * vz)
    mach = v_mag / max(1.0, a_sound)
    if v_mag < 0.2:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), mach

    area_ref = math.pi * (0.5 * rc["diameter_m"]) ** 2
    q_dyn = 0.5 * rho * v_mag * v_mag
    q_ax = 0.5 * rho * vz * vz

    # Axial drag
    if descending_attitude and vz > 0.0:
        cda_ax = rc["descent_drag_cda_m2"] * transonic_cd_factor(mach) + (0.016 if legs_deployed else 0.0)
        f_drag_z = -math.copysign(q_ax * cda_ax, vz)
    else:
        cd_ax = (rc["cd_ascent_base"] if vz >= 0.0 else rc["cd_descent_blunt"]) * transonic_cd_factor(mach)
        f_drag_z = -math.copysign(q_ax * area_ref * cd_ax, vz)

    # True local angles of attack in X and Y planes
    v_axial = max(0.1, abs(vz))
    alpha_x = math.atan2(vx, v_axial)
    alpha_y = math.atan2(vy, v_axial)
    axial_flow = abs(vz / v_mag)

    # Nonlinear high-AoA wing normal force + Glauert flap camber effectiveness (fades smoothly past stall)
    cn_wx = lar_wing_normal_coeff(alpha_x, cl_slope=3.85)
    cn_wy = lar_wing_normal_coeff(alpha_y, cl_slope=3.85)
    flap_eff = clamp(axial_flow * (1.0 - 0.35 * max(0.0, abs(alpha_x) - 0.55)), 0.15, 1.0)
    flap_eff_y = clamp(axial_flow * (1.0 - 0.35 * max(0.0, abs(alpha_y) - 0.55)), 0.15, 1.0)

    tau_flap = 0.78
    f_wing_x = -q_dyn * rc["wing_pair_area_m2"] * cn_wx
    f_wing_y = -q_dyn * rc["wing_pair_area_m2"] * cn_wy
    f_flap_x = q_dyn * rc["wing_pair_area_m2"] * (3.85 * tau_flap * math.radians(flap_x_deg)) * flap_eff
    f_flap_y = q_dyn * rc["wing_pair_area_m2"] * (3.85 * tau_flap * math.radians(flap_y_deg)) * flap_eff_y

    # Allen & Perkins (1951) slender-body normal force + crossflow cylinder drag
    sin_ax = clamp(vx / v_mag, -1.0, 1.0)
    sin_ay = clamp(vy / v_mag, -1.0, 1.0)
    body_planform = rc["diameter_m"] * (2.05 if not fairing_attached else 2.65)
    f_body_x = -q_dyn * (2.0 * area_ref * sin_ax * axial_flow + 0.90 * body_planform * sin_ax * abs(sin_ax))
    f_body_y = -q_dyn * (2.0 * area_ref * sin_ay * axial_flow + 0.90 * body_planform * sin_ay * abs(sin_ay))

    f_aero_b = (f_wing_x + f_flap_x + f_body_x, f_wing_y + f_flap_y + f_body_y, f_drag_z)

    # Torques about current CG
    r_fin_z = rc["z_fins_cp_m"] - z_cg
    r_bod_z = rc["z_body_cp_m"] - z_cg
    tx_fin = -r_fin_z * (f_wing_y + f_flap_y)
    ty_fin =  r_fin_z * (f_wing_x + f_flap_x)
    tx_bod = -r_bod_z * f_body_y
    ty_bod =  r_bod_z * f_body_x

    # Differential roll flaps + optional manufacturing fin-cant roll disturbance + aero damping
    tau_roll_ctrl = q_dyn * (2.0 * rc["flap_pair_area_m2"]) * 0.19 * (0.055 * (flap_roll_deg + fin_cant_deg)) * axial_flow
    c_damp = 0.36 * rho * v_mag * rc["wing_pair_area_m2"] * (r_fin_z * r_fin_z)
    tau_x = tx_fin + tx_bod - c_damp * omega_b[0] - 0.30 * omega_b[0]
    tau_y = ty_fin + ty_bod - c_damp * omega_b[1] - 0.30 * omega_b[1]
    tau_z = tau_roll_ctrl - 0.12 * omega_b[2]

    return f_aero_b, (tau_x, tau_y, tau_z), mach
