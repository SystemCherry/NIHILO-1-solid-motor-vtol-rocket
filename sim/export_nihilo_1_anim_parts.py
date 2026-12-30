import json
import math
import os
import sys
from build123d import *

ROOT = r"c:\Cherry's projects\Solid Motor VTOL Rocket"
ANIM_DIR = os.path.join(ROOT, "cad", "nihilo_1", "anim_parts")
os.makedirs(ANIM_DIR, exist_ok=True)

if os.path.join(ROOT, "sim") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "sim"))

import build_tvc_v6_1_cad as v61
import build_nihilo_1_cad as n1


def save_stl(shape, name, tol=0.25, ang=0.35):
    path = os.path.join(ANIM_DIR, f"{name}.stl")
    export_stl(shape, path, tolerance=tol, angular_tolerance=ang)
    return path


# 1. Airframe fixed sub-parts (body mm frame, Z=0 aft -> Z=2050 forward)
save_stl(n1.build_nihilo_hull_with_window(), "nihilo_hull", tol=0.4)
save_stl(Compound(children=n1.build_internal_carbon_rings()), "nihilo_carbon_rings", tol=0.4)
save_stl(n1.build_avionics_core(), "nihilo_avionics", tol=0.4)

# 4x composite glide wings (without flaps)
with BuildPart() as fp:
    with BuildSketch(Plane.XZ):
        Polygon([
            (n1.HULL_R_OUT + 0.2, n1.FIN_ROOT_Z0),
            (n1.HULL_R_OUT + n1.FIN_SPAN, n1.FIN_TIP_Z0),
            (n1.HULL_R_OUT + n1.FIN_SPAN, n1.FIN_TIP_Z1),
            (n1.HULL_R_OUT + 0.2, n1.FIN_ROOT_Z1),
        ], align=None)
    extrude(amount=n1.FIN_THICK / 2.0, both=True)
wings = Compound(children=[fp.part.rotate(Axis.Z, az) for az in (0.0, 90.0, 180.0, 270.0)])
save_stl(wings, "nihilo_wings", tol=0.4)

# Single articulated trailing-edge aero flap in its hinge frame (origin = hinge line, rotates around X)
with BuildPart() as flp:
    with Locations((n1.HULL_R_OUT + 5.0 + n1.FLAP_SPAN / 2.0, 0.0, -n1.FLAP_CHORD / 2.0)):
        Box(n1.FLAP_SPAN, n1.FLAP_THICK, n1.FLAP_CHORD)
save_stl(flp.part, "nihilo_flap_unit", tol=0.3)

# Single carbon landing leg + footpad in its hinge frame (origin = hinge pivot, rotates around Y)
with BuildPart() as lp:
    with Locations((0.0, 0.0, n1.LEG_LEN / 2.0)):
        Cylinder(n1.LEG_R, n1.LEG_LEN)
save_stl(lp.part, "nihilo_leg_strut_unit", tol=0.3)
with BuildPart() as fpd:
    with Locations((0.0, 0.0, n1.LEG_LEN)):
        Cylinder(16.0, 8.0)
save_stl(fpd.part, "nihilo_leg_foot_unit", tol=0.3)

# Full sleek ejectable tangent-ogive nose fairing (non-cutaway for real flight!)
save_stl(n1.build_tangent_ogive_fairing(cutaway=False), "nihilo_fairing", tol=0.4)
# Ejectable AeroTech N2000W booster + aft nozzle
m1_sols = n1.build_m1_n2000w_booster()
save_stl(m1_sols[0], "nihilo_m1_casing", tol=0.4)
save_stl(m1_sols[1], "nihilo_m1_nozzle", tol=0.4)

# 2. v6.1 TVC bay fixed sub-parts (v6.1 local mm frame: origin = Cardan pivot, -Z = nozzle exit -263 mm)
save_stl(v61.build_thrust_bulkhead(), "v61_bulkhead", tol=0.2)
save_stl(v61.build_cardan_upper_yoke(), "v61_upper_yoke", tol=0.15)
save_stl(v61.build_tvc_bearing_ring(), "v61_tvc_ring", tol=0.2)
save_stl(Compound(children=[v61.build_swivel_bearing_local(0.0, 1), v61.build_swivel_bearing_local(90.0, 2)]), "v61_bearings", tol=0.15)

# 3. v6.1 Cardan spider & full gimballing motor assembly
save_stl(v61.build_cardan_spider(), "v61_cardan_spider", tol=0.15)

# Motor sub-groups by material color for ultra-crisp Blender PBR rendering!
save_stl(v61.build_full_rms54_motor(), "v61_motor_casing", tol=0.2)
save_stl(v61.build_nozzle_local(), "v61_nozzle", tol=0.15)
crown_px = v61.build_throttle_crown_half()
crown_nx = crown_px.rotate(Axis.Z, 180.0)
save_stl(Compound(children=[v61.build_cardan_lower_yoke(), crown_px, crown_nx]), "v61_motor_alu_hardware", tol=0.2)

saddle_px = v61.build_throttle_saddle_half()
saddle_nx = saddle_px.rotate(Axis.Z, 180.0)
vpin1 = v61.build_pin_axis((v61.TVC_LUG_R, 0.0, v61.TVC_COLLAR_Z), v61.TVC_VPIN_R, 25.0, (0, 0, 0), "vp1")
vpin2 = v61.build_pin_axis((0.0, v61.TVC_LUG_R, v61.TVC_COLLAR_Z), v61.TVC_VPIN_R, 25.0, (0, 0, 0), "vp2")
save_stl(Compound(children=[
    v61.build_tvc_gimbal_collar_half(True),
    v61.build_tvc_gimbal_collar_half(False),
    saddle_px, saddle_nx, vpin1, vpin2,
]), "v61_motor_gold_hardware", tol=0.2)

th_servos = [
    v61.build_servo_box(
        v61.TH_SERVO_X_MIN, v61.TH_SERVO_THICK_X, v61.TH_SERVO_Y_MIN, v61.TH_SERVO_H_Y,
        v61.TH_SERVO_Z_BOT, v61.TH_SERVO_LEN_Z, v61.TH_SHAFT_X, v61.TH_SHAFT_Z,
        v61.COL_TH_SERVO, f"th_s_{i}", az,
    )
    for i, az in enumerate((0.0, 180.0), start=1)
]
save_stl(Compound(children=th_servos), "v61_th_servos", tol=0.2)

# 4. v6.1 Free-bearing swivel turret + servo + CNC double-shear horn + 800N flat rod + 3-pin collar swivel
save_stl(v61.build_swivel_turret_cradle_local(), "v61_turret_cradle", tol=0.15)
save_stl(v61.build_swivel_servo_local(), "v61_turret_servo", tol=0.15)
save_stl(v61.build_double_shear_tvc_horn_local(), "v61_tvc_horn", tol=0.15)
# Heavy 800N rod + its 2 M4 pins in rod local frame (origin = horn pin (0,0,0), extends +X to TVC_ROD_LEN)
rod_with_pins = Compound(children=[
    v61.build_heavy_1dof_link_bar(),
    v61.build_pin_axis((0.0, v61.TVC_V_HORN, 0.0), v61.TVC_PIN_R, 10.0, (90, 0, 0), "p1"),
    v61.build_pin_axis((v61.TVC_ROD_LEN, v61.TVC_V_HORN, 0.0), v61.TVC_PIN_R, 10.0, (90, 0, 0), "p2"),
])
save_stl(rod_with_pins, "v61_tvc_rod", tol=0.15)
save_stl(v61.build_collar_swivel_block_local(), "v61_swivel_block", tol=0.15)
save_stl(v61.build_collar_clevis_fork_local(), "v61_swivel_fork", tol=0.15)

# 5. v6.1 Blunt ceramic throttle jaw + red horn + pushrod in local hinge/shaft frames
save_stl(v61.build_blunt_throttle_paddle_local(), "v61_th_jaw", tol=0.15)
# Throttle horn in local shaft frame (origin = (0,0,0), extends +X to TH_HORN_R along y = -4.2)
th_horn = v61.build_link_bar_2d((0.0, 0.0), (v61.TH_HORN_R, 0.0), 7.6, 3.0, v61.LINK_PIN_R, -4.2, v61.COL_TH_HORN, "th_horn", 0.0)
save_stl(th_horn, "v61_th_horn", tol=0.15)
# Throttle rod in local frame (origin = (0,0,0), extends +X to TH_ROD_LEN along y = 0.0)
th_rod = v61.build_link_bar_2d((0.0, 0.0), (v61.TH_ROD_LEN, 0.0), 6.2, v61.TH_ROD_THICK, v61.LINK_PIN_R, 0.0, v61.COL_TVC_ROD, "th_rod", 0.0)
save_stl(th_rod, "v61_th_rod", tol=0.15)

part = wings  # Satisfy build123d runner check
print(json.dumps({"exported_dir": ANIM_DIR, "count": len(os.listdir(ANIM_DIR)), "th_rod_len_mm": v61.TH_ROD_LEN}))
