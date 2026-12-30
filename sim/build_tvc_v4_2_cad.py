import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\tvc_v4_2"
os.makedirs(OUT_DIR, exist_ok=True)

CASING_R = 27.0
CLOSURE_R = 28.6
NOZZLE_OD_R = 25.2
NOZZLE_THROAT_R = 3.5
NOZZLE_EXIT_R = 9.75
NOZZLE_DIV_L = 23.33
HULL_R_IN = 93.0
HULL_R_OUT = 95.0

# Cardinal throttle/TVC paddles (0, 90, 180, 270 deg) — inverted 1-post shielded anchor
HINGE_T_X = 25.5
HINGE_T_Z = 3.5
HINGE_PIN_R = 2.0
LINK_PIN_R = 1.5
PIN_T_CLOSED_DX = 15.5
PIN_T_CLOSED_DZ = 6.5
_c58, _s58 = math.cos(math.radians(58.0)), math.sin(math.radians(58.0))
PIN_T_DX = PIN_T_CLOSED_DX * _c58 + PIN_T_CLOSED_DZ * _s58
PIN_T_DZ = -PIN_T_CLOSED_DX * _s58 + PIN_T_CLOSED_DZ * _c58

SERVO_T_X_MIN = 30.0
SERVO_T_THICK_X = 20.0
SERVO_T_LEN_Z = 40.0
SERVO_T_H_Y = 38.5
SERVO_T_Z_TOP = -44.0
SERVO_T_Z_BOT = SERVO_T_Z_TOP - SERVO_T_LEN_Z
SERVO_T_SHAFT_X = SERVO_T_X_MIN + SERVO_T_THICK_X / 2.0
SERVO_T_SHAFT_Z = SERVO_T_Z_TOP - 10.0
HORN_T_R = 12.0
ROD_T_THICK = 4.0
SLOT_T_W = 4.8

# Diagonal corner sunflower TVC-only paddles (45, 135, 225, 315 deg) — lowered 2-post anchor
HINGE_C_U = 34.5
HINGE_C_Z = -4.5
PIN_C_LEN = 11.5
PIN_C_ANG0 = 61.0
PIN_C_DX = PIN_C_LEN * math.cos(math.radians(PIN_C_ANG0))
PIN_C_DZ = PIN_C_LEN * math.sin(math.radians(PIN_C_ANG0))

SERVO_C_U_MIN = 62.5
SERVO_C_THICK_U = 20.0
SERVO_C_LEN_Z = 40.0
SERVO_C_H_V = 26.5   # Low-profile HV metal-gear servo (AGFRC B44BLS / Savox SC-1251MG class)
SERVO_C_Z_TOP = -44.0
SERVO_C_Z_BOT = SERVO_C_Z_TOP - SERVO_C_LEN_Z
SERVO_C_SHAFT_U = SERVO_C_U_MIN + SERVO_C_THICK_U / 2.0
SERVO_C_SHAFT_Z = SERVO_C_Z_TOP - 10.0
HORN_C_R = 14.0
ROD_C_THICK = 3.2
SLOT_C_W = 4.0

COL_MOTOR = Color(0.18, 0.20, 0.24)
COL_NOZZLE = Color(0.24, 0.25, 0.28)
COL_CROWN = Color(0.72, 0.76, 0.80)
COL_SADDLE = Color(0.80, 0.64, 0.28)
COL_HULL = Color(0.82, 0.85, 0.88)
COL_SERVO_T = Color(0.12, 0.36, 0.68)
COL_HORN_T = Color(0.78, 0.18, 0.18)
COL_ROD = Color(0.82, 0.85, 0.88)
COL_PADDLE_T = Color(0.26, 0.28, 0.32)
COL_SERVO_C = Color(0.10, 0.56, 0.58)
COL_HORN_C = Color(0.90, 0.48, 0.12)
COL_PADDLE_C = Color(0.56, 0.48, 0.40)
COL_PIN = Color(0.55, 0.58, 0.62)


def rot_y(px, pz, deg):
    a = math.radians(-deg)
    c, s = math.cos(a), math.sin(a)
    return px * c + pz * s, -px * s + pz * c


def pin_xz(hx, hz, pdx, pdz, deg):
    rx, rz = rot_y(pdx, pdz, deg)
    return hx + rx, hz + rz


def solve_ik(hx, hz, pdx, pdz, sx, sz, horn_r, rod_len, deg):
    px, pz = pin_xz(hx, hz, pdx, pdz, deg)
    dx, dz = px - sx, pz - sz
    d = math.hypot(dx, dz)
    raw = (horn_r**2 + d**2 - rod_len**2) / (2.0 * horn_r * d)
    v = max(-1.0, min(1.0, raw))
    ang = math.atan2(dz, dx) - math.acos(v)
    hx_t = sx + horn_r * math.cos(ang)
    hz_t = sz + horn_r * math.sin(ang)
    return math.degrees(ang), (hx_t, hz_t), (px, pz), d, raw


# Compute matched rod lengths over full travel ranges
_pt_w = pin_xz(HINGE_T_X, HINGE_T_Z, PIN_T_DX, PIN_T_DZ, -20.0)
_pt_c = pin_xz(HINGE_T_X, HINGE_T_Z, PIN_T_DX, PIN_T_DZ, 58.0)
ROD_T_LEN = round((math.hypot(_pt_w[0] - SERVO_T_SHAFT_X, _pt_w[1] - SERVO_T_SHAFT_Z) + math.hypot(_pt_c[0] - SERVO_T_SHAFT_X, _pt_c[1] - SERVO_T_SHAFT_Z)) / 2.0 - 0.1, 1)

_pc_s = pin_xz(HINGE_C_U, HINGE_C_Z, PIN_C_DX, PIN_C_DZ, -90.0)
_pc_t = pin_xz(HINGE_C_U, HINGE_C_Z, PIN_C_DX, PIN_C_DZ, 38.0)
ROD_C_LEN = round((math.hypot(_pc_s[0] - SERVO_C_SHAFT_U, _pc_s[1] - SERVO_C_SHAFT_Z) + math.hypot(_pc_t[0] - SERVO_C_SHAFT_U, _pc_t[1] - SERVO_C_SHAFT_Z)) / 2.0, 1)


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
    s = p.part
    s.label = "single_throat_nozzle"
    s.color = COL_NOZZLE
    return s


def build_motor_aft():
    with BuildPart() as p:
        with Locations((0, 0, -68.0)):
            Cylinder(CASING_R, 92.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        with Locations((0, 0, -13.0)):
            Cylinder(CLOSURE_R, 18.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        with Locations((0, 0, -30.0)):
            Cylinder(NOZZLE_OD_R + 0.1, 60.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "motor_aft_section"
    s.color = COL_MOTOR
    return s


def build_hull_section():
    with BuildPart() as p:
        with Locations((0, 0, -61.0)):
            Cylinder(HULL_R_OUT, 106.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            Cylinder(HULL_R_IN, 108.0, mode=Mode.SUBTRACT)
        with Locations((55.0, 55.0, -61.0)):
            Box(110.0, 110.0, 120.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "hull_section_190mm"
    s.color = COL_HULL
    return s


def build_hinge_crown_8x():
    with BuildPart() as ring_p:
        with Locations((0, 0, -17.0)):
            Cylinder(CLOSURE_R + 3.2, 11.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            Cylinder(CLOSURE_R + 0.15, 14.0, mode=Mode.SUBTRACT)
    crown = ring_p.part

    # 4 cardinal inverted 1-post anchors (5.4 mm thick at y = 0, hidden inside paddle hood)
    for az in (0.0, 90.0, 180.0, 270.0):
        with BuildPart() as post:
            with BuildSketch(Plane.XZ):
                Polygon([
                    (CLOSURE_R + 0.45, -22.5),
                    (CLOSURE_R + 3.2, -22.5),
                    (CLOSURE_R + 3.2, -3.5),
                    (HINGE_T_X + 3.8, HINGE_T_Z),
                    (HINGE_T_X - 2.6, HINGE_T_Z - 2.8),
                    (CLOSURE_R + 0.45, -3.5),
                ], align=None)
            extrude(amount=2.7, both=True)
            with Locations((HINGE_T_X, 0.0, HINGE_T_Z)):
                Cylinder(3.8, 5.4, rotation=(90, 0, 0))
            with Locations((HINGE_T_X, 0.0, HINGE_T_Z)):
                Cylinder(HINGE_PIN_R + 0.1, 10.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        crown = crown + post.part.rotate(Axis.Z, az)

    # 4 diagonal lowered sunflower forks (3.6 mm ears at v = +-5.4, top strictly at Z = -0.5 mm < 0)
    for az in (45.0, 135.0, 225.0, 315.0):
        with BuildPart() as fk:
            for vc in (-5.4, 5.4):
                with BuildSketch(Plane.XZ.offset(-vc)):
                    Polygon([
                        (CLOSURE_R + 0.45, -22.5),
                        (CLOSURE_R + 3.2, -22.5),
                        (HINGE_C_U + 4.8, -11.5),
                        (HINGE_C_U + 4.8, HINGE_C_Z + 4.0),
                        (HINGE_C_U - 4.4, HINGE_C_Z + 4.0),
                        (HINGE_C_U - 4.4, -7.0),
                        (CLOSURE_R + 0.45, -11.5),
                    ], align=None)
                extrude(amount=1.8, both=True)
            with Locations((HINGE_C_U, 0.0, HINGE_C_Z)):
                Cylinder(HINGE_PIN_R + 0.1, 20.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        crown = crown + fk.part.rotate(Axis.Z, az)

    crown.label = "hinge_crown_clamp_8x"
    crown.color = COL_CROWN
    return crown


def build_servo_saddle_8x():
    with BuildPart() as sleeve_p:
        with Locations((0, 0, SERVO_T_Z_TOP - SERVO_T_LEN_Z / 2.0)):
            Cylinder(CASING_R + 3.0, 56.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    saddle = sleeve_p.part

    # 4 inner cardinal DS3235 mounts (0, 90, 180, 270 deg)
    for az in (0.0, 90.0, 180.0, 270.0):
        with BuildPart() as pad_p:
            with Locations((SERVO_T_X_MIN - 2.2, -25.25, SERVO_T_Z_TOP - SERVO_T_LEN_Z / 2.0)):
                Box(4.4, 39.5, 56.0)
            for z_boss in (SERVO_T_Z_TOP + 3.0, SERVO_T_Z_BOT - 3.0):
                with Locations((SERVO_T_X_MIN + SERVO_T_THICK_X / 2.0, -25.5, z_boss)):
                    Box(SERVO_T_THICK_X, 26.0, 5.0)
                for xh in (SERVO_T_X_MIN + 5.0, SERVO_T_X_MIN + 15.0):
                    with Locations((xh, -25.5, z_boss)):
                        Cylinder(1.6, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        saddle = saddle + pad_p.part.rotate(Axis.Z, az)

    # 4 outer diagonal low-profile servo cradles (45, 135, 225, 315 deg)
    for az in (45.0, 135.0, 225.0, 315.0):
        with BuildPart() as cp:
            with Locations((46.0, -19.5, -88.75)):
                Box(38.0, 22.0, 6.5)
            with Locations((SERVO_C_U_MIN - 1.8, -19.5, SERVO_C_Z_TOP - SERVO_C_LEN_Z / 2.0)):
                Box(3.6, 27.0, 56.0)
            for z_boss in (SERVO_C_Z_TOP + 3.0, SERVO_C_Z_BOT - 3.0):
                with Locations((SERVO_C_U_MIN + SERVO_C_THICK_U / 2.0, -19.5, z_boss)):
                    Box(SERVO_C_THICK_U, 22.0, 5.0)
                for uh in (SERVO_C_U_MIN + 5.0, SERVO_C_U_MIN + 15.0):
                    with Locations((uh, -19.5, z_boss)):
                        Cylinder(1.6, 26.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        saddle = saddle + cp.part.rotate(Axis.Z, az)

    with BuildPart() as bore_p:
        with Locations((0, 0, SERVO_T_Z_TOP - SERVO_T_LEN_Z / 2.0)):
            Cylinder(CASING_R + 0.15, 62.0)
    saddle = saddle - bore_p.part
    saddle.label = "servo_saddle_bracket_8x"
    saddle.color = COL_SADDLE
    return saddle


def build_servo_box(x_min, thick_x, y_min, h_y, z_top, len_z, shaft_x, shaft_z, color, label, az):
    with BuildPart() as p:
        with Locations((x_min + thick_x / 2.0, y_min + h_y / 2.0, z_top - len_z / 2.0)):
            Box(thick_x, h_y, len_z)
        with Locations((shaft_x, y_min + h_y + 0.4, shaft_z)):
            Cylinder(3.0, 0.8, rotation=(90, 0, 0))
    s = p.part.rotate(Axis.Z, az)
    s.label = label
    s.color = color
    return s


def build_throttle_paddle_local():
    # v4.2: Inverted 1-post shielded hinge pocket (blind front/top exhaust shield, twin 4.4 mm side cheeks)
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (0.15, 16.0),
                (4.5, 17.0),
                (10.5, 16.2),
                (16.0, 13.5),
                (20.5, 9.8),
                (19.6, 4.5),
                (21.2, -1.0),
                (26.0, -1.4),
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
    pc = p.part

    with BuildPart() as cutters:
        with BuildSketch(Plane.XY.offset(-20.0)):
            Polygon([(0.15, 0.0), (12.0, 11.85), (12.0, 25.0), (-20.0, 25.0), (-20.0, 0.0)], align=None)
            Polygon([(0.15, 0.0), (-20.0, 0.0), (-20.0, -25.0), (12.0, -25.0), (12.0, -11.85)], align=None)
        extrude(amount=80.0)
    pc = pc - cutters.part

    # Blind central hinge pocket (Y in [-3.2, +3.2]) opening downward/rearward across -20..+58 deg
    # Front (-X) and top (+Z) faces remain completely solid ceramic shielding the anchor post
    with BuildPart() as pocket:
        with Locations((HINGE_T_X, 0.0, HINGE_T_Z)):
            Cylinder(4.4, 6.4, rotation=(90, 0, 0))
        with BuildSketch(Plane.XZ):
            Polygon([
                (24.5, 3.5),
                (24.5, -3.0),
                (45.5, -9.0),
                (45.5, 12.2),
                (31.5, 12.2),
                (25.5, 7.6),
            ], align=None)
        extrude(amount=3.2, both=True)
    pc = pc - pocket.part

    with BuildPart() as cuts:
        with Locations((39.2, 0.0, 8.6)):
            Box(14.0, SLOT_T_W, 10.6)
        with Locations((HINGE_T_X, 0.0, HINGE_T_Z)):
            Cylinder(HINGE_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
        with Locations((HINGE_T_X + PIN_T_CLOSED_DX, 0.0, HINGE_T_Z + PIN_T_CLOSED_DZ)):
            Cylinder(LINK_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
    pc = pc - cuts.part
    return pc.translate(Vector(-HINGE_T_X, 0.0, -HINGE_T_Z)).rotate(Axis.Y, 58.0)


def build_corner_paddle_local():
    # v4.2: Taller "90-degree pinched cylinder" lofted paddle matching lowered pivot (u=34.5, Z=-4.5)
    # Maintains same +38 deg plume angle of attack while folding flat (-90 deg) below Z=0
    with BuildPart() as blade_p:
        with BuildSketch(Plane.XY.offset(4.0)):
            RectangleRounded(7.0, 5.8, 1.5)
        with BuildSketch(Plane.XY.offset(13.5)):
            with Locations((-0.8, 0.0)):
                Circle(4.2)
        with BuildSketch(Plane.XY.offset(24.0)):
            with Locations((-2.2, 0.0)):
                RectangleRounded(4.2, 12.6, 1.4)
        with BuildSketch(Plane.XY.offset(33.5)):
            with Locations((-3.6, 0.0)):
                RectangleRounded(3.2, 16.0, 1.0)
        loft()

    # Narrow 6.4 mm hinge hub fused cleanly into the blade root
    with BuildPart() as hub_p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (-3.5, -3.5),
                (3.6, -3.5),
                (4.2, 5.0),
                (-3.5, 5.0),
            ], align=None)
        extrude(amount=3.2, both=True)

    # Stepped linkage boss strictly outside the clevis forks (r >= 6.8 mm) so it clears v=+-3.6 fork ears
    with BuildPart() as arm_p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (3.0, 5.2),
                (9.6, 9.0),
                (8.8, 14.2),
                (2.5, 14.2),
                (0.5, 6.2),
            ], align=None)
        extrude(amount=4.8, both=True)

    paddle = blade_p.part + hub_p.part + arm_p.part

    # Cut hinge bore, pin bore, and deep central twin-box slot for 3.2 mm pushrod across -90..+38 deg
    with BuildPart() as cuts:
        with Locations((0.0, 0.0, 0.0)):
            Cylinder(HINGE_PIN_R + 0.1, 16.0, rotation=(90, 0, 0))
        with Locations((PIN_C_DX, 0.0, PIN_C_DZ)):
            Cylinder(LINK_PIN_R + 0.1, 16.0, rotation=(90, 0, 0))
        with Locations((6.6, 0.0, 9.8)):
            Box(12.0, SLOT_C_W, 12.2)
        with Locations((7.5, 0.0, 0.2)):
            Box(10.6, SLOT_C_W, 10.4)
    paddle = paddle - cuts.part
    return paddle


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
    s = p.part.rotate(Axis.Y, -ang).translate(Vector((x1 + x2) / 2.0, 0.0, (z1 + z2) / 2.0)).rotate(Axis.Z, az)
    s.label = label
    s.color = color
    return s


def build_pin(xz, radius, length, y_center, label, az):
    x, z = xz
    with BuildPart() as p:
        with Locations((x, y_center, z)):
            Cylinder(radius, length, rotation=(90, 0, 0))
    s = p.part.rotate(Axis.Z, az)
    s.label = label
    s.color = COL_PIN
    return s


def build_v4_2_assembly(t_degs, c_degs, include_context=True):
    pad_t_local = build_throttle_paddle_local()
    pad_c_local = build_corner_paddle_local()
    solids = []
    if include_context:
        solids.append(build_motor_aft())
        solids.append(build_nozzle())
        solids.append(build_hull_section())
    solids.append(build_hinge_crown_8x())
    solids.append(build_servo_saddle_8x())

    stats_t, stats_c = [], []
    # 4 cardinal throttle/TVC channels
    for idx, (az, deg) in enumerate(zip((0.0, 90.0, 180.0, 270.0), t_degs), start=1):
        ha, (hx, hz), (px, pz), dist, cv = solve_ik(HINGE_T_X, HINGE_T_Z, PIN_T_DX, PIN_T_DZ, SERVO_T_SHAFT_X, SERVO_T_SHAFT_Z, HORN_T_R, ROD_T_LEN, deg)
        stats_t.append({"ch": f"T{idx}", "deg": deg, "horn_deg": round(ha, 2), "cos_val": round(cv, 3)})
        solids.append(build_servo_box(SERVO_T_X_MIN, SERVO_T_THICK_X, -45.0, SERVO_T_H_Y, SERVO_T_Z_TOP, SERVO_T_LEN_Z, SERVO_T_SHAFT_X, SERVO_T_SHAFT_Z, COL_SERVO_T, f"servo_throttle_{idx}", az))
        solids.append(build_link_bar((SERVO_T_SHAFT_X, SERVO_T_SHAFT_Z), (hx, hz), 8.0, 3.2, LINK_PIN_R, -4.0, COL_HORN_T, f"horn_throttle_{idx}", az))
        solids.append(build_link_bar((hx, hz), (px, pz), 6.5, ROD_T_THICK, LINK_PIN_R, 0.0, COL_ROD, f"rod_throttle_{idx}", az))
        pt = pad_t_local.rotate(Axis.Y, -deg).translate(Vector(HINGE_T_X, 0.0, HINGE_T_Z)).rotate(Axis.Z, az)
        pt.label = f"paddle_throttle_{idx}"
        pt.color = COL_PADDLE_T
        solids.append(pt)
        solids.append(build_pin((HINGE_T_X, HINGE_T_Z), HINGE_PIN_R, 16.4, 0.0, f"pin_hinge_t_{idx}", az))
        solids.append(build_pin((px, pz), LINK_PIN_R, 17.0, 0.0, f"pin_paddle_t_{idx}", az))
        solids.append(build_pin((hx, hz), LINK_PIN_R, 9.0, -1.7, f"pin_servo_t_{idx}", az))

    # 4 diagonal corner sunflower TVC-only channels
    for idx, (az, deg) in enumerate(zip((45.0, 135.0, 225.0, 315.0), c_degs), start=1):
        ha, (hx, hz), (px, pz), dist, cv = solve_ik(HINGE_C_U, HINGE_C_Z, PIN_C_DX, PIN_C_DZ, SERVO_C_SHAFT_U, SERVO_C_SHAFT_Z, HORN_C_R, ROD_C_LEN, deg)
        stats_c.append({"ch": f"C{idx}", "deg": deg, "horn_deg": round(ha, 2), "cos_val": round(cv, 3)})
        solids.append(build_servo_box(SERVO_C_U_MIN, SERVO_C_THICK_U, -32.5, SERVO_C_H_V, SERVO_C_Z_TOP, SERVO_C_LEN_Z, SERVO_C_SHAFT_U, SERVO_C_SHAFT_Z, COL_SERVO_C, f"servo_corner_{idx}", az))
        solids.append(build_link_bar((SERVO_C_SHAFT_U, SERVO_C_SHAFT_Z), (hx, hz), 7.4, 2.8, LINK_PIN_R, -3.5, COL_HORN_C, f"horn_corner_{idx}", az))
        solids.append(build_link_bar((hx, hz), (px, pz), 5.6, ROD_C_THICK, LINK_PIN_R, 0.0, COL_ROD, f"rod_corner_{idx}", az))
        pc = pad_c_local.rotate(Axis.Y, -deg).translate(Vector(HINGE_C_U, 0.0, HINGE_C_Z)).rotate(Axis.Z, az)
        pc.label = f"paddle_corner_{idx}"
        pc.color = COL_PADDLE_C
        solids.append(pc)
        solids.append(build_pin((HINGE_C_U, HINGE_C_Z), HINGE_PIN_R, 15.5, 0.0, f"pin_hinge_c_{idx}", az))
        solids.append(build_pin((px, pz), LINK_PIN_R, 11.2, 0.0, f"pin_paddle_c_{idx}", az))
        solids.append(build_pin((hx, hz), LINK_PIN_R, 8.6, -1.7, f"pin_servo_c_{idx}", az))

    return solids, {"solid_count": len(solids), "throttle": stats_t, "corner": stats_c}


if __name__ == "__main__":
    solids_shut, info_shut = build_v4_2_assembly([58, 58, 58, 58], [-90, -90, -90, -90], True)
    solids_diag, info_diag = build_v4_2_assembly([0, 0, -20, -20], [-90, -90, 38, -90], True)
    solids_neut, info_neut = build_v4_2_assembly([0, 0, 0, 0], [-90, -90, -90, -90], True)

    throttle_single = build_throttle_paddle_local()
    throttle_single.label = "paddle_throttle_v4_2"
    throttle_single.color = COL_PADDLE_T

    corner_single = build_corner_paddle_local()
    corner_single.label = "corner_pinched_paddle_v4_2"
    corner_single.color = COL_PADDLE_C

    comp_shut = Compound(label="m2_tvc_v4_2_shutoff_sunflower", children=solids_shut)
    comp_diag = Compound(label="m2_tvc_v4_2_diag_tvc", children=solids_diag)
    comp_neut = Compound(label="m2_tvc_v4_2_neutral", children=solids_neut)

    export_step(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v4_2_shutoff_sunflower.step"))
    export_stl(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v4_2_shutoff_sunflower.stl"))
    export_step(comp_diag, os.path.join(OUT_DIR, "m2_tvc_v4_2_diag_tvc.step"))
    export_stl(comp_diag, os.path.join(OUT_DIR, "m2_tvc_v4_2_diag_tvc.stl"))
    export_step(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v4_2_neutral.step"))
    export_stl(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v4_2_neutral.stl"))
    export_step(throttle_single, os.path.join(OUT_DIR, "paddle_throttle_v4_2.step"))
    export_stl(throttle_single, os.path.join(OUT_DIR, "paddle_throttle_v4_2.stl"))
    export_step(corner_single, os.path.join(OUT_DIR, "corner_pinched_paddle_v4_2.step"))
    export_stl(corner_single, os.path.join(OUT_DIR, "corner_pinched_paddle_v4_2.stl"))

    part = comp_diag
    print(json.dumps({
        "rod_t_len_mm": ROD_T_LEN,
        "rod_c_len_mm": ROD_C_LEN,
        "hinge_c": [HINGE_C_U, HINGE_C_Z],
        "shutoff": info_shut,
        "diag": info_diag,
    }))
