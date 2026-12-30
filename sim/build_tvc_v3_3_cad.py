import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\tvc_v3_3"
os.makedirs(OUT_DIR, exist_ok=True)

CASING_R = 27.0
CLOSURE_R = 28.6
NOZZLE_OD_R = 25.2
NOZZLE_THROAT_R = 3.5
NOZZLE_EXIT_R = 9.75
NOZZLE_DIV_L = 23.33

HULL_R_IN = 93.0
HULL_R_OUT = 95.0

# Lowered, outward hinge anchor eliminates the thin dogleg bend
HINGE_X = 25.5
HINGE_Z = 3.5
HINGE_PIN_R = 2.0
LINK_PIN_R = 1.5

# Linkage pin raised & farther outward in 58-deg closed pose at (41.0, +10.0)
# Angled tail (~140 deg) lets the servo actively pull paddles wide open to -20 deg
PIN_CLOSED_DX = 15.5
PIN_CLOSED_DZ = 6.5
_c58 = math.cos(math.radians(58.0))
_s58 = math.sin(math.radians(58.0))
PIN_DX = PIN_CLOSED_DX * _c58 + PIN_CLOSED_DZ * _s58
PIN_DZ = -PIN_CLOSED_DX * _s58 + PIN_CLOSED_DZ * _c58

SERVO_X_MIN = 30.0
SERVO_THICK_X = 20.0
SERVO_LEN_Z = 40.0
SERVO_H_Y = 38.5
SERVO_Z_TOP = -44.0
SERVO_Z_BOT = SERVO_Z_TOP - SERVO_LEN_Z
SERVO_SHAFT_X = SERVO_X_MIN + SERVO_THICK_X / 2.0
SERVO_SHAFT_Z = SERVO_Z_TOP - 10.0
HORN_R = 12.0
ROD_THICK_Y = 4.0
SLOT_WIDTH_Y = 4.8

COL_MOTOR = Color(0.18, 0.20, 0.24)
COL_NOZZLE = Color(0.24, 0.25, 0.28)
COL_CROWN = Color(0.72, 0.76, 0.80)
COL_SADDLE = Color(0.80, 0.64, 0.28)
COL_HULL = Color(0.82, 0.85, 0.88)
COL_SERVO = Color(0.12, 0.36, 0.68)
COL_HORN = Color(0.78, 0.18, 0.18)
COL_ROD = Color(0.82, 0.85, 0.88)
COL_PADDLE = Color(0.30, 0.32, 0.36)
COL_PIN = Color(0.55, 0.58, 0.62)


def rot_y(px, pz, deg):
    a = math.radians(-deg)
    c, s = math.cos(a), math.sin(a)
    return px * c + pz * s, -px * s + pz * c


def paddle_pin_xz(theta_deg):
    rx, rz = rot_y(PIN_DX, PIN_DZ, theta_deg)
    return HINGE_X + rx, HINGE_Z + rz


def solve_horn_angle(theta_deg, rod_len):
    px, pz = paddle_pin_xz(theta_deg)
    dx, dz = px - SERVO_SHAFT_X, pz - SERVO_SHAFT_Z
    d = math.hypot(dx, dz)
    raw_val = (HORN_R**2 + d**2 - rod_len**2) / (2.0 * HORN_R * d)
    val = max(-1.0, min(1.0, raw_val))
    base = math.atan2(dz, dx)
    ang = base - math.acos(val)
    hx = SERVO_SHAFT_X + HORN_R * math.cos(ang)
    hz = SERVO_SHAFT_Z + HORN_R * math.sin(ang)
    return math.degrees(ang), (hx, hz), (px, pz), d, raw_val


def build_nozzle():
    pts = [
        (NOZZLE_THROAT_R, -NOZZLE_DIV_L - 8.0),
        (NOZZLE_OD_R, -NOZZLE_DIV_L - 8.0),
        (NOZZLE_OD_R, -4.0),
        (NOZZLE_EXIT_R + 4.5, -4.0),
        (NOZZLE_EXIT_R + 3.0, 0.0),
        (NOZZLE_EXIT_R, 0.0),
        (NOZZLE_THROAT_R, -NOZZLE_DIV_L),
        (NOZZLE_THROAT_R + 2.5, -NOZZLE_DIV_L - 5.0),
    ]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(pts, align=None)
        revolve(axis=Axis.Z)
    sol = p.part
    sol.label = "single_throat_nozzle"
    sol.color = COL_NOZZLE
    return sol


def build_motor_aft():
    with BuildPart() as p:
        with Locations((0, 0, -68.0)):
            Cylinder(CASING_R, 92.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        with Locations((0, 0, -13.0)):
            Cylinder(CLOSURE_R, 18.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        with Locations((0, 0, -30.0)):
            Cylinder(NOZZLE_OD_R + 0.1, 60.0, mode=Mode.SUBTRACT)
    sol = p.part
    sol.label = "motor_aft_section"
    sol.color = COL_MOTOR
    return sol


def build_hull_section():
    with BuildPart() as p:
        with Locations((0, 0, -61.0)):
            Cylinder(HULL_R_OUT, 106.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            Cylinder(HULL_R_IN, 108.0, mode=Mode.SUBTRACT)
        with Locations((55.0, 55.0, -61.0)):
            Box(110.0, 110.0, 120.0, mode=Mode.SUBTRACT)
    sol = p.part
    sol.label = "hull_section_190mm"
    sol.color = COL_HULL
    return sol


def build_hinge_crown_4x():
    # Clamp ring sits at Z = -22.5..-11.5 mm, R_out = 31.8 mm (3.05 mm thick wall).
    # Leaves full swing clearance for the lowered rear hood and linkage rod at 0 deg open.
    # Straight-up 6.0 mm gusseted clevis forks rise directly to (HINGE_X=25.5, HINGE_Z=+3.5) with zero thin bend.
    with BuildPart() as ring_p:
        with Locations((0, 0, -17.0)):
            Cylinder(CLOSURE_R + 3.2, 11.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            Cylinder(CLOSURE_R + 0.15, 14.0, mode=Mode.SUBTRACT)
    crown = ring_p.part

    for az in (0.0, 90.0, 180.0, 270.0):
        with BuildPart() as fork_p:
            for y_center in (-11.0, 11.0):
                with BuildSketch(Plane.XZ.offset(-y_center)):
                    Polygon([
                        (CLOSURE_R + 0.15, -22.5),
                        (CLOSURE_R + 3.2, -22.5),
                        (CLOSURE_R + 3.2, -3.5),
                        (HINGE_X + 6.0, HINGE_Z - 1.5),
                        (HINGE_X + 6.0, HINGE_Z + 5.0),
                        (HINGE_X - 5.0, HINGE_Z + 5.0),
                        (HINGE_X - 5.0, -2.5),
                        (CLOSURE_R + 0.15, -3.8),
                    ], align=None)
                extrude(amount=3.0, both=True)
            with Locations((HINGE_X, 0, HINGE_Z)):
                Cylinder(HINGE_PIN_R + 0.1, 36.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        crown = crown + fork_p.part.rotate(Axis.Z, az)

    crown.label = "hinge_crown_clamp_4x"
    crown.color = COL_CROWN
    return crown


def build_servo_saddle_4x():
    with BuildPart() as sleeve_p:
        with Locations((0, 0, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Cylinder(CASING_R + 3.0, 56.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    saddle = sleeve_p.part

    for az in (0.0, 90.0, 180.0, 270.0):
        with BuildPart() as pad_p:
            with Locations((SERVO_X_MIN - 2.2, -25.25, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
                Box(4.4, 39.5, 56.0)
            for z_boss in (SERVO_Z_TOP + 3.0, SERVO_Z_BOT - 3.0):
                with Locations((SERVO_X_MIN + SERVO_THICK_X / 2.0, -25.5, z_boss)):
                    Box(SERVO_THICK_X, 26.0, 5.0)
                for x_hole in (SERVO_X_MIN + 5.0, SERVO_X_MIN + 15.0):
                    with Locations((x_hole, -25.5, z_boss)):
                        Cylinder(1.6, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        saddle = saddle + pad_p.part.rotate(Axis.Z, az)

    with BuildPart() as bore_p:
        with Locations((0, 0, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Cylinder(CASING_R + 0.15, 62.0)
    saddle = saddle - bore_p.part
    saddle.label = "servo_saddle_bracket_4x"
    saddle.color = COL_SADDLE
    return saddle


def build_servo(label, az):
    y_min = -45.0
    y_max = y_min + SERVO_H_Y
    with BuildPart() as p:
        with Locations((SERVO_X_MIN + SERVO_THICK_X / 2.0, (y_min + y_max) / 2.0, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Box(SERVO_THICK_X, SERVO_H_Y, SERVO_LEN_Z)
        with Locations((SERVO_SHAFT_X, y_max + 0.4, SERVO_SHAFT_Z)):
            Cylinder(3.0, 0.8, rotation=(90, 0, 0))
    sol = p.part.rotate(Axis.Z, az)
    sol.label = label
    sol.color = COL_SERVO
    return sol


def build_paddle_local():
    # Built directly in the 58-deg closed world pose:
    # - Concave-upward inner vault sits high above nozzle exit (Z_ceiling = 17.0 mm, Z_apex = 16.0 mm)
    # - Rear linkage tail bent upward/outward around (41.0, +10.0) so servo can pull wide open to -20 deg
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (0.15, 16.0),
                (4.5, 17.0),
                (10.5, 16.2),
                (16.0, 13.5),
                (20.5, 9.8),
                (22.0, 3.0),
                (25.5, 0.2),
                (33.0, 6.0),
                (44.8, 7.2),
                (44.8, 15.2),
                (36.5, 16.4),
                (27.5, 16.5),
                (19.0, 18.8),
                (11.5, 20.8),
                (4.2, 20.2),
            ], align=None)
        extrude(amount=7.6, both=True)
    paddle_closed = p.part

    # Exact 45-deg miter cuts in closed pose so all 4 domes meet cleanly at +-0.15 mm
    with BuildPart() as cutters:
        with BuildSketch(Plane.XY.offset(-20.0)):
            Polygon([
                (0.15, 0.0),
                (12.0, 11.85),
                (12.0, 25.0),
                (-20.0, 25.0),
                (-20.0, 0.0),
            ], align=None)
            Polygon([
                (0.15, 0.0),
                (-20.0, 0.0),
                (-20.0, -25.0),
                (12.0, -25.0),
                (12.0, -11.85),
            ], align=None)
        extrude(amount=80.0)
    paddle_closed = paddle_closed - cutters.part

    # Deeper downward-opening central linkage slot (Z = 3.3..13.9, solid hood roof Z = 13.9..16.4)
    with BuildPart() as cuts:
        with Locations((39.2, 0.0, 8.6)):
            Box(14.0, SLOT_WIDTH_Y, 10.6)
        with Locations((HINGE_X, 0.0, HINGE_Z)):
            Cylinder(HINGE_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
        with Locations((HINGE_X + PIN_CLOSED_DX, 0.0, HINGE_Z + PIN_CLOSED_DZ)):
            Cylinder(LINK_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
    paddle_closed = paddle_closed - cuts.part

    # Transform back to local 0-deg open hinge frame
    return paddle_closed.translate(Vector(-HINGE_X, 0.0, -HINGE_Z)).rotate(Axis.Y, 58.0)


def build_link_bar(p1, p2, width, thick, pin_r, y_center, color, label, az):
    x1, z1 = p1
    x2, z2 = p2
    dx, dz = x2 - x1, z2 - z1
    length = math.hypot(dx, dz)
    ang = math.degrees(math.atan2(dz, dx))
    with BuildPart() as p:
        with BuildSketch(Plane.XZ.offset(-y_center)):
            SlotOverall(length + width, width)
        extrude(amount=thick / 2.0, both=True)
        for sx in (-length / 2.0, length / 2.0):
            with Locations((sx, y_center, 0.0)):
                Cylinder(pin_r + 0.1, thick + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    sol = p.part.rotate(Axis.Y, -ang).translate(Vector((x1 + x2) / 2.0, 0.0, (z1 + z2) / 2.0)).rotate(Axis.Z, az)
    sol.label = label
    sol.color = color
    return sol


def build_pin(xz, radius, length, y_center, label, az):
    x, z = xz
    with BuildPart() as p:
        with Locations((x, y_center, z)):
            Cylinder(radius, length, rotation=(90, 0, 0))
    sol = p.part.rotate(Axis.Z, az)
    sol.label = label
    sol.color = COL_PIN
    return sol


def build_full_assembly(theta_deg, rod_len, include_context=True):
    ang_deg, (hx, hz), (px, pz), dist, raw_val = solve_horn_angle(theta_deg, rod_len)
    paddle_base = build_paddle_local().rotate(Axis.Y, -theta_deg).translate(Vector(HINGE_X, 0.0, HINGE_Z))

    solids = []
    if include_context:
        solids.append(build_motor_aft())
        solids.append(build_nozzle())
        solids.append(build_hull_section())
    solids.append(build_hinge_crown_4x())
    solids.append(build_servo_saddle_4x())

    for idx, az in enumerate((0.0, 90.0, 180.0, 270.0), start=1):
        solids.append(build_servo(f"ds3235_pro_servo_{idx}", az))
        solids.append(build_link_bar((SERVO_SHAFT_X, SERVO_SHAFT_Z), (hx, hz), 8.0, 3.2, LINK_PIN_R, -4.0, COL_HORN, f"servo_horn_25t_{idx}", az))
        solids.append(build_link_bar((hx, hz), (px, pz), 6.5, ROD_THICK_Y, LINK_PIN_R, 0.0, COL_ROD, f"linkage_rod_{idx}", az))
        pad = paddle_base.rotate(Axis.Z, az)
        pad.label = f"paddle_diverter_{idx}"
        pad.color = COL_PADDLE
        solids.append(pad)
        solids.append(build_pin((HINGE_X, HINGE_Z), HINGE_PIN_R, 30.0, 0.0, f"hinge_pin_m4_{idx}", az))
        solids.append(build_pin((px, pz), LINK_PIN_R, 17.0, 0.0, f"linkage_pin_paddle_m3_{idx}", az))
        solids.append(build_pin((hx, hz), LINK_PIN_R, 9.0, -1.7, f"linkage_pin_servo_m3_{idx}", az))

    return solids, {
        "theta_deg": theta_deg,
        "horn_angle_deg": round(ang_deg, 2),
        "horn_tip_xz": [round(hx, 2), round(hz, 2)],
        "paddle_pin_xz": [round(px, 2), round(pz, 2)],
        "rod_len_mm": round(rod_len, 2),
        "servo_to_pin_dist_mm": round(dist, 2),
        "cos_law_val": round(raw_val, 4),
        "solid_count": len(solids),
    }


p_wide = paddle_pin_xz(-20.0)
p58 = paddle_pin_xz(58.0)
d_wide = math.hypot(p_wide[0] - SERVO_SHAFT_X, p_wide[1] - SERVO_SHAFT_Z)
d_58 = math.hypot(p58[0] - SERVO_SHAFT_X, p58[1] - SERVO_SHAFT_Z)
ROD_LEN = round((d_wide + d_58) / 2.0 - 0.1, 1)

solids_wide, info_wide = build_full_assembly(-20.0, ROD_LEN, include_context=True)
solids_open, info_open = build_full_assembly(0.0, ROD_LEN, include_context=True)
solids_closed, info_closed = build_full_assembly(58.0, ROD_LEN, include_context=True)
solids_tvc_only, info_tvc_only = build_full_assembly(0.0, ROD_LEN, include_context=False)
paddle_cfd = build_paddle_local()
paddle_cfd.label = "paddle_diverter_v3_3"
paddle_cfd.color = COL_PADDLE

comp_wide = Compound(label="m2_tvc_v3_3_wide_open_m20deg", children=solids_wide)
comp_open = Compound(label="m2_tvc_v3_3_open_0deg", children=solids_open)
comp_closed = Compound(label="m2_tvc_v3_3_closed_58deg", children=solids_closed)
comp_tvc_only = Compound(label="m2_tvc_v3_3_tvc_only", children=solids_tvc_only)

export_step(comp_wide, os.path.join(OUT_DIR, "m2_tvc_v3_3_wide_open_m20deg.step"))
export_stl(comp_wide, os.path.join(OUT_DIR, "m2_tvc_v3_3_wide_open_m20deg.stl"))
export_step(comp_open, os.path.join(OUT_DIR, "m2_tvc_v3_3_open_0deg.step"))
export_stl(comp_open, os.path.join(OUT_DIR, "m2_tvc_v3_3_open_0deg.stl"))
export_step(comp_closed, os.path.join(OUT_DIR, "m2_tvc_v3_3_closed_58deg.step"))
export_stl(comp_closed, os.path.join(OUT_DIR, "m2_tvc_v3_3_closed_58deg.stl"))
export_step(comp_tvc_only, os.path.join(OUT_DIR, "m2_tvc_v3_3_tvc_only.step"))
export_stl(comp_tvc_only, os.path.join(OUT_DIR, "m2_tvc_v3_3_tvc_only.stl"))
export_step(paddle_cfd, os.path.join(OUT_DIR, "single_paddle_v3_3.step"))
export_stl(paddle_cfd, os.path.join(OUT_DIR, "single_paddle_v3_3.stl"))

part = comp_wide
print(json.dumps({"rod_len_mm": ROD_LEN, "hinge_xz_mm": [HINGE_X, HINGE_Z], "wide_open": info_wide, "open": info_open, "closed": info_closed, "tvc_only": info_tvc_only}))
