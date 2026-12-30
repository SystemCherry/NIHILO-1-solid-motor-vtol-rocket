import json
import math
import os
import sys
from build123d import *

ROOT = r"c:\Cherry's projects\Solid Motor VTOL Rocket"
OUT_DIR = os.path.join(ROOT, "cad", "nihilo_1")
os.makedirs(OUT_DIR, exist_ok=True)

if os.path.join(ROOT, "sim") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "sim"))

import build_vesper_tvc_v6_2_cad as v62

# ==============================================================================
# NIHILO-1 — Full Mother Rocket Integration (Ø190 mm OD x 2,850 mm Launch Stack)
#   • Aft Booster Bay (Z = 0..1046 mm): Upsized AeroTech N2000W (Ø98 x 1046 mm, 13,263 N-s)
#   • 4x High-Authority Glide Wings + Articulated Trailing-Edge Aero Control Flaps
#   • Mid Avionics Core (Z = 1140..1560 mm): Flight Computer + IMU/Baro/RTK-GPS + HV Servo Pack
#   • Forward M2 Landing TVC Bay (Z = 1759..2050 mm): EXACT 44-part VESPER TVC v6.2
#     Rigid Fixed Servos + M5 Steel Heim-Joint Pushrods + 2-DOF Cardan + 2-Jaw Blunt Throttle
#   • 4x Hinged Carbon Landing Legs (Z_hinge = 2060 mm, L = 480 mm, 58 deg deploy)
#   • Ejectable Tangent-Ogive Payload Fairing (Z = 2050..2850 mm, Ø190 mm base)
# ==============================================================================

HULL_R_OUT = 95.0
HULL_R_IN = 93.0
CORE_Z_TOP = 2050.0
FAIRING_Z_TOP = 2850.0

# Exact rigid placement of VESPER TVC v6.2 bay inside NIHILO-1 (flipped +Z upward so nozzle exit = 2050 mm!)
V62_PIVOT_Z = CORE_Z_TOP - abs(v62.NOZZLE_EXIT_Z)   # 2050 - 263 = 1787.0 mm

# Upsized AeroTech N2000W (Ø98 mm x 1046 mm)
M1_R = 49.0
M1_LEN = 1046.0

# High-authority glide wings + trailing-edge aero control surfaces (4x at 0, 90, 180, 270 deg)
FIN_ROOT_Z0 = 65.0
FIN_ROOT_Z1 = 415.0
FIN_SPAN = 185.0        # R = 95 -> 280 mm
FIN_TIP_Z0 = 65.0
FIN_TIP_Z1 = 230.0
FIN_THICK = 7.0
FLAP_CHORD = 62.0       # Z = 2..62 mm trailing-edge control surface (3 mm hinge gap to fin)
FLAP_SPAN = 176.0       # R = 100..276 mm
FLAP_THICK = 8.0

# Landing legs (4x at 45, 135, 225, 315 deg — hinge cleanly above Z=2050 hull rim!)
LEG_R_HINGE = 80.0
LEG_Z_HINGE = 2060.0
LEG_LEN = 480.0
LEG_R = 7.5

# Material palette
COL_HULL = Color(0.84, 0.87, 0.90)
COL_CARBON = Color(0.14, 0.16, 0.19)
COL_FIN = Color(0.76, 0.80, 0.85)
COL_FLAP = Color(0.92, 0.44, 0.14)
COL_M1 = Color(0.58, 0.18, 0.14)
COL_M1_NOZ = Color(0.18, 0.19, 0.22)
COL_AVIONICS = Color(0.10, 0.46, 0.28)
COL_LEG = Color(0.20, 0.22, 0.26)
COL_FOOT = Color(0.85, 0.62, 0.16)
COL_FAIRING = Color(0.92, 0.94, 0.97)


def build_nihilo_hull_with_window():
    """Full 2,050 mm aluminum hull (Ø190 OD / Ø186 ID) with forward TVC inspection window
    exposing the v6.1 swivel-turret gimbal bay (-18 deg .. +118 deg, Z = 1760..2045 mm)."""
    with BuildPart() as p:
        with Locations((0, 0, CORE_Z_TOP / 2.0)):
            Cylinder(HULL_R_OUT, CORE_Z_TOP)
            Cylinder(HULL_R_IN, CORE_Z_TOP + 4.0, mode=Mode.SUBTRACT)
        # Forward TVC viewing window exposing the entire v6.1 bay (Z = 1762..2038 mm)
        with BuildSketch(Plane.XY.offset(1762.0)):
            Polygon([
                (0.0, 0.0),
                (125.0 * math.cos(math.radians(-18.0)), 125.0 * math.sin(math.radians(-18.0))),
                (135.0, 135.0),
                (125.0 * math.cos(math.radians(118.0)), 125.0 * math.sin(math.radians(118.0))),
            ], align=None)
        extrude(amount=276.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "nihilo_1_hull_190mm"
    s.color = COL_HULL
    return s


def build_internal_carbon_rings():
    """Structural carbon bulkhead rings along the lower/mid core (clear of the v6.1 TVC bay)."""
    solids = []
    ring_specs = [
        (55.0, M1_R + 1.0, "carbon_ring_aft"),
        (540.0, M1_R + 1.0, "carbon_ring_m1_mid"),
        (1060.0, 56.0, "carbon_ring_m1_fwd"),
        (1580.0, 56.0, "carbon_ring_av_top"),
    ]
    for zr, rin, lbl in ring_specs:
        with BuildPart() as p:
            with Locations((0, 0, zr)):
                Cylinder(HULL_R_IN - 0.3, 18.0)
                Cylinder(rin, 22.0, mode=Mode.SUBTRACT)
        s = p.part
        s.label = lbl
        s.color = COL_CARBON
        solids.append(s)
    return solids


def build_m1_n2000w_booster():
    """Upsized AeroTech N2000W (Ø98 mm x 1,046 mm) launch motor + graphite aft nozzle."""
    solids = []
    with BuildPart() as p:
        with Locations((0, 0, M1_LEN / 2.0 + 4.0)):
            Cylinder(M1_R, M1_LEN)
    c = p.part
    c.label = "m1_aerotech_n2000w_98mm"
    c.color = COL_M1
    solids.append(c)

    with BuildPart() as pn:
        with BuildSketch(Plane.XZ):
            Polygon([
                (14.0, 4.0), (42.0, 4.0), (42.0, -10.0),
                (38.0, -58.0), (32.0, -58.0), (14.0, -10.0),
            ], align=None)
        revolve(axis=Axis.Z)
    n = pn.part
    n.label = "m1_n2000w_nozzle"
    n.color = COL_M1_NOZ
    solids.append(n)
    return solids


def build_avionics_core():
    """Avionics bay stack: ESP32-S3 flight computer, dual IMU/Baro, RTK-GPS, HV LiPo servo pack."""
    with BuildPart() as p:
        with Locations((0, 0, 1345.0)):
            Cylinder(52.0, 410.0)
    s = p.part
    s.label = "nihilo_1_avionics_bay"
    s.color = COL_AVIONICS
    return s


def build_wings_and_flaps(flap_x_deg=0.0, flap_y_deg=0.0):
    """4x composite glide wings + 4x articulated trailing-edge aero control flaps."""
    solids = []
    with BuildPart() as fp:
        with BuildSketch(Plane.XZ):
            Polygon([
                (HULL_R_OUT + 0.2, FIN_ROOT_Z0),
                (HULL_R_OUT + FIN_SPAN, FIN_TIP_Z0),
                (HULL_R_OUT + FIN_SPAN, FIN_TIP_Z1),
                (HULL_R_OUT + 0.2, FIN_ROOT_Z1),
            ], align=None)
        extrude(amount=FIN_THICK / 2.0, both=True)
    fin_base = fp.part

    with BuildPart() as flp:
        with Locations((HULL_R_OUT + 5.0 + FLAP_SPAN / 2.0, 0.0, -FLAP_CHORD / 2.0)):
            Box(FLAP_SPAN, FLAP_THICK, FLAP_CHORD)
    flap_base = flp.part

    # Fin/flap stations: 0 & 180 deg control Y-force/pitch (flap_y_deg); 90 & 270 deg control X-force/yaw (flap_x_deg)
    flaps_def = [
        (0.0, flap_y_deg, 1),
        (90.0, flap_x_deg, 2),
        (180.0, -flap_y_deg, 3),
        (270.0, -flap_x_deg, 4),
    ]
    for az, defl, idx in flaps_def:
        fin = fin_base.rotate(Axis.Z, az)
        fin.label = f"glide_wing_{idx}"
        fin.color = COL_FIN
        solids.append(fin)

        fl = flap_base.rotate(Axis.X, defl).translate(Vector(0.0, 0.0, FIN_ROOT_Z0 - 3.0)).rotate(Axis.Z, az)
        fl.label = f"aero_flap_{idx}"
        fl.color = COL_FLAP
        solids.append(fl)
    return solids


def build_landing_legs(leg_deg=-6.0):
    """4x hinged carbon landing legs at 45, 135, 225, 315 deg (stowed inside fairing or deployed 42 deg)."""
    solids = []
    with BuildPart() as lp:
        with Locations((0.0, 0.0, LEG_LEN / 2.0)):
            Cylinder(LEG_R, LEG_LEN)
        with Locations((0.0, 0.0, LEG_LEN)):
            Cylinder(16.0, 8.0)
    leg_base = lp.part

    for idx, az in enumerate((45.0, 135.0, 225.0, 315.0), start=1):
        # Positive leg_deg swings leg radially outward (+X in local frame -> rotate +Y)
        lg = leg_base.rotate(Axis.Y, leg_deg).translate(Vector(LEG_R_HINGE, 0.0, LEG_Z_HINGE)).rotate(Axis.Z, az)
        lg.label = f"landing_leg_{idx}"
        lg.color = COL_LEG
        solids.append(lg)
    return solids


def build_tangent_ogive_fairing(cutaway=False):
    """800 mm tangent-ogive ejectable nose fairing (Z = 2050..2850 mm, Ø190 mm base)."""
    L = FAIRING_Z_TOP - CORE_Z_TOP
    R = HULL_R_OUT
    rho = (R * R + L * L) / (2.0 * R)
    pts_out = []
    pts_in = []
    n = 28
    for i in range(n + 1):
        x = L * (i / n)  # 0 at tip, L at base
        r = max(0.0, math.sqrt(rho * rho - (L - x) ** 2) + R - rho)
        z = FAIRING_Z_TOP - x
        pts_out.append((r, z))
        if i > 1:
            pts_in.append((max(0.5, r - 3.0), z))
    pts = pts_out + list(reversed(pts_in)) + [(0.0, FAIRING_Z_TOP - 12.0)]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(pts, align=None)
        revolve(axis=Axis.Z)
        if cutaway:
            with BuildSketch(Plane.XY.offset(CORE_Z_TOP - 5.0)):
                Polygon([
                    (0.0, 0.0),
                    (125.0 * math.cos(math.radians(-18.0)), 125.0 * math.sin(math.radians(-18.0))),
                    (135.0, 135.0),
                    (125.0 * math.cos(math.radians(118.0)), 125.0 * math.sin(math.radians(118.0))),
                ], align=None)
            extrude(amount=L + 20.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "ejectable_nose_fairing"
    s.color = COL_FAIRING
    return s


def build_nihilo_1_assembly(mode="launch"):
    """mode='launch': full launch stack (M1 N2000W + stowed legs + cutaway nose fairing + Vesper v6.2 bay neutral)
       mode='landing': staged landing config (M1 & fairing ejected, legs deployed 58 deg, Vesper v6.2 8 deg diag + shutoff, flaps deflected)."""
    solids = [build_nihilo_hull_with_window(), build_avionics_core()]
    solids.extend(build_internal_carbon_rings())

    if mode == "launch":
        solids.extend(build_m1_n2000w_booster())
        solids.extend(build_wings_and_flaps(0.0, 0.0))
        solids.extend(build_landing_legs(leg_deg=-5.5))
        solids.append(build_tangent_ogive_fairing(cutaway=True))
        v62_solids, v62_info = v62.build_vesper_v6_2_assembly(0.0, 0.0, v62.THROTTLE_OPEN_DEG, include_hull=False)
    else:
        solids.extend(build_wings_and_flaps(flap_x_deg=14.0, flap_y_deg=-10.0))
        solids.extend(build_landing_legs(leg_deg=58.0))
        v62_solids, v62_info = v62.build_vesper_v6_2_assembly(5.66, 5.66, v62.THROTTLE_CLOSE_DEG, include_hull=False)

    # Mount the EXACT 43-part VESPER TVC v6.2 assembly inside NIHILO-1 (flipped +Z upward, pivot at Z = 1787 mm!)
    for s in v62_solids:
        t_s = s.rotate(Axis.X, 180.0).translate(Vector(0.0, 0.0, V62_PIVOT_Z))
        t_s.label = f"v62_{s.label}"
        t_s.color = s.color
        solids.append(t_s)

    return solids, v62_info


if __name__ == "__main__":
    sol_launch, info_l = build_nihilo_1_assembly("launch")
    sol_land, info_d = build_nihilo_1_assembly("landing")

    comp_launch = Compound(label="nihilo_1_launch_stack", children=sol_launch)
    comp_land = Compound(label="nihilo_1_landing_config", children=sol_land)

    export_step(comp_launch, os.path.join(OUT_DIR, "nihilo_1_launch_stack.step"))
    export_stl(comp_launch, os.path.join(OUT_DIR, "nihilo_1_launch_stack.stl"))
    export_step(comp_land, os.path.join(OUT_DIR, "nihilo_1_landing_config.step"))
    export_stl(comp_land, os.path.join(OUT_DIR, "nihilo_1_landing_config.stl"))

    part = comp_launch
    print(json.dumps({
        "vehicle": "NIHILO-1",
        "v62_pivot_z_mm": V62_PIVOT_Z,
        "launch_solids": len(sol_launch),
        "landing_solids": len(sol_land),
        "launch_m1": "AeroTech N2000W (98x1046 mm)",
        "landing_m2": "AeroTech K185W (54x437 mm) + VESPER TVC v6.2 Fixed-Servo M5 Heim Cardan Gimbal",
    }))
