import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\tvc_v2"
os.makedirs(OUT_DIR, exist_ok=True)

CASING_R = 27.0
CLOSURE_R = 28.6
NOZZLE_OD_R = 25.2
NOZZLE_THROAT_R = 3.5
NOZZLE_EXIT_R = 9.75
NOZZLE_DIV_L = 23.33

HINGE_X = 18.0
HINGE_Z = 4.5
HINGE_PIN_R = 2.0
LINK_PIN_R = 1.5

PIN_DX = 18.5
PIN_DZ = -4.0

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
    val = (HORN_R**2 + d**2 - rod_len**2) / (2.0 * HORN_R * d)
    val = max(-1.0, min(1.0, val))
    base = math.atan2(dz, dx)
    ang = base - math.acos(val)
    hx = SERVO_SHAFT_X + HORN_R * math.cos(ang)
    hz = SERVO_SHAFT_Z + HORN_R * math.sin(ang)
    return math.degrees(ang), (hx, hz), (px, pz), d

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
    return sol

def build_hinge_crown():
    with BuildPart() as p2:
        # Clamp ring sits around Ø57.2 mm aft closure (Z = -18..-5 mm, R_in = 28.75, R_out = 31.4 mm)
        with Locations((0, 0, -11.5)):
            Cylinder(CLOSURE_R + 2.8, 13.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
            Cylinder(CLOSURE_R + 0.15, 15.0, mode=Mode.SUBTRACT)
        # Double-shear clevis forks step cleanly ABOVE the nozzle/closure (Z >= +0.8 mm)
        for y_center in (-10.0, 10.0):
            with BuildSketch(Plane.XZ.offset(-y_center)):
                Polygon([
                    (CLOSURE_R + 0.6, -18.0),
                    (CLOSURE_R + 2.8, -18.0),
                    (CLOSURE_R + 2.8, 0.5),
                    (HINGE_X + 5.0, HINGE_Z + 4.8),
                    (HINGE_X - 3.8, HINGE_Z + 4.8),
                    (HINGE_X - 3.8, HINGE_Z - 3.5),
                    (CLOSURE_R + 0.6, 0.8),
                ], align=None)
            extrude(amount=2.0, both=True)
        with Locations((HINGE_X, 0, HINGE_Z)):
            Cylinder(HINGE_PIN_R + 0.1, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    sol = p2.part
    sol.label = "hinge_crown_clamp"
    return sol

def build_servo_saddle():
    # Saddle collar around Ø54 mm motor casing with flat tangential pad at X = 30.0 mm
    with BuildPart() as p:
        with Locations((0, 0, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Cylinder(CASING_R + 3.0, 56.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        with Locations((SERVO_X_MIN - 2.2, -25.25, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Box(4.4, 39.5, 56.0)
        # Mounting ear bosses sit cleanly outside servo body ends (Z = -44.. -84)
        for z_boss in (SERVO_Z_TOP + 3.0, SERVO_Z_BOT - 3.0):
            with Locations((SERVO_X_MIN + SERVO_THICK_X / 2.0, -25.5, z_boss)):
                Box(SERVO_THICK_X, 26.0, 5.0)
            for x_hole in (SERVO_X_MIN + 5.0, SERVO_X_MIN + 15.0):
                with Locations((x_hole, -25.5, z_boss)):
                    Cylinder(1.6, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        # Bore out motor casing OD with 0.15 mm slip/bond clearance
        with Locations((0, 0, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Cylinder(CASING_R + 0.15, 62.0, mode=Mode.SUBTRACT)
    sol = p.part
    sol.label = "servo_saddle_bracket"
    return sol

def build_servo():
    # Flat tangential mount: broad 40 x 38.5 mm face rests parallel to X = 30.0 mm flat
    # 25T spline points along +Y (parallel to paddle hinge axis -> pure 2D planar linkage!)
    y_min = -45.0
    y_max = y_min + SERVO_H_Y  # -6.5 mm
    with BuildPart() as p:
        with Locations((SERVO_X_MIN + SERVO_THICK_X / 2.0, (y_min + y_max) / 2.0, SERVO_Z_TOP - SERVO_LEN_Z / 2.0)):
            Box(SERVO_THICK_X, SERVO_H_Y, SERVO_LEN_Z)
        # Spline boss stops at Y = -5.7 mm (0.1 mm clearance before horn at Y = -5.6 mm)
        with Locations((SERVO_SHAFT_X, y_max + 0.4, SERVO_SHAFT_Z)):
            Cylinder(3.0, 0.8, rotation=(90, 0, 0))
    sol = p.part
    sol.label = "ds3235_pro_servo"
    return sol

def build_paddle_local():
    # Compact, stout, BPS.space-style tapered paddle with exact 45-deg mitered 90-deg-sector wedge.
    # Hinge at local (0, 0, 0), open pose (theta = 0 deg).
    # Closed (58 deg, -58 deg about +Y) puts pointed apex at world (0.15, 0, 16.5) mm.
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (-3.2, 1.5),
                (-4.8, 7.5),
                (-4.5, 14.5),
                (-2.0, 19.5),
                (0.72, 21.50),
                (5.5, 20.5),
                (10.5, 14.5),
                (16.5, 6.5),
                (22.5, 0.5),
                (22.5, -7.5),
                (12.5, -7.5),
                (5.5, -3.5),
                (-3.2, -2.5),
            ], align=None)
        extrude(amount=7.6, both=True)
    paddle = p.part

    # Cut exact 45-deg mitered flanks in the 58-deg closed world pose so all 4 paddles meet at X=0.15
    paddle_closed = paddle.rotate(Axis.Y, -58.0).translate(Vector(HINGE_X, 0.0, HINGE_Z))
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
    paddle = paddle_closed.translate(Vector(-HINGE_X, 0.0, -HINGE_Z)).rotate(Axis.Y, 58.0)

    # Cut central rear slot (open at bottom/rear) and hinge/linkage bores in local 0-deg frame
    with BuildPart() as cuts:
        with Locations((18.5, 0.0, -2.5)):
            Box(15.0, SLOT_WIDTH_Y, 13.5)
        with Locations((0.0, 0.0, 0.0)):
            Cylinder(HINGE_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
        with Locations((PIN_DX, 0.0, PIN_DZ)):
            Cylinder(LINK_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
    sol = paddle - cuts.part
    sol.label = "paddle_diverter"
    return sol

def build_link_bar(p1, p2, width=7.0, thick=ROD_THICK_Y, pin_r=LINK_PIN_R, y_center=0.0, label="link"):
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
    sol = p.part.rotate(Axis.Y, -ang).translate(Vector((x1 + x2) / 2.0, 0.0, (z1 + z2) / 2.0))
    sol.label = label
    return sol

def build_pin(xz, radius, length, y_center=0.0, label="pin"):
    x, z = xz
    with BuildPart() as p:
        with Locations((x, y_center, z)):
            Cylinder(radius, length, rotation=(90, 0, 0))
    sol = p.part
    sol.label = label
    return sol

def build_pose(theta_deg, rod_len, include_motor=True):
    ang_deg, (hx, hz), (px, pz), dist = solve_horn_angle(theta_deg, rod_len)
    solids = []
    if include_motor:
        solids.append(build_motor_aft())
        solids.append(build_nozzle())
    solids.append(build_hinge_crown())
    solids.append(build_servo_saddle())
    solids.append(build_servo())
    paddle = build_paddle_local().rotate(Axis.Y, -theta_deg).translate(Vector(HINGE_X, 0.0, HINGE_Z))
    paddle.label = "paddle_diverter"
    solids.append(paddle)
    horn = build_link_bar((SERVO_SHAFT_X, SERVO_SHAFT_Z), (hx, hz), width=8.0, thick=3.2, pin_r=LINK_PIN_R, y_center=-4.0, label="servo_horn_25t")
    rod = build_link_bar((hx, hz), (px, pz), width=6.5, thick=ROD_THICK_Y, pin_r=LINK_PIN_R, y_center=0.0, label="linkage_rod")
    solids.append(horn)
    solids.append(rod)
    solids.append(build_pin((HINGE_X, HINGE_Z), HINGE_PIN_R, 25.0, 0.0, "hinge_pin_m4"))
    solids.append(build_pin((px, pz), LINK_PIN_R, 17.0, 0.0, "linkage_pin_paddle_m3"))
    solids.append(build_pin((hx, hz), LINK_PIN_R, 9.0, -1.7, "linkage_pin_servo_m3"))
    return solids, {
        "theta_deg": theta_deg,
        "horn_angle_deg": round(ang_deg, 2),
        "horn_tip_xz": [round(hx, 2), round(hz, 2)],
        "paddle_pin_xz": [round(px, 2), round(pz, 2)],
        "rod_len_mm": round(rod_len, 2),
        "servo_to_pin_dist_mm": round(dist, 2),
    }

# Choose rod length near mid-stroke so transmission angle stays healthy across 0..58 deg
p0 = paddle_pin_xz(0)
p58 = paddle_pin_xz(58)
mid_dist = math.hypot((p0[0] + p58[0]) / 2.0 - SERVO_SHAFT_X, (p0[1] + p58[1]) / 2.0 - SERVO_SHAFT_Z)
ROD_LEN = round(mid_dist - 1.5, 1)

solids_open, info_open = build_pose(0.0, ROD_LEN, include_motor=True)
solids_tvc, info_tvc = build_pose(38.0, ROD_LEN, include_motor=True)
solids_closed, info_closed = build_pose(58.0, ROD_LEN, include_motor=True)
solids_only, _ = build_pose(0.0, ROD_LEN, include_motor=False)
paddle_cfd = build_paddle_local()
paddle_closed_single = paddle_cfd.rotate(Axis.Y, -58.0).translate(Vector(HINGE_X, 0.0, HINGE_Z))
paddles_4x_closed = []
for idx, az in enumerate((0.0, 90.0, 180.0, 270.0)):
    pc = paddle_closed_single.rotate(Axis.Z, az)
    pc.label = f"paddle_closed_{idx+1}"
    paddles_4x_closed.append(pc)

# Exports
export_step(Compound(solids_open), os.path.join(OUT_DIR, "tvc_1of4_open_0deg.step"))
export_stl(Compound(solids_open), os.path.join(OUT_DIR, "tvc_1of4_open_0deg.stl"))
export_step(Compound(solids_closed), os.path.join(OUT_DIR, "tvc_1of4_closed_58deg.step"))
export_stl(Compound(solids_closed), os.path.join(OUT_DIR, "tvc_1of4_closed_58deg.stl"))
export_step(Compound(solids_only), os.path.join(OUT_DIR, "tvc_only_standalone.step"))
export_stl(Compound(solids_only), os.path.join(OUT_DIR, "tvc_only_standalone.stl"))
export_step(paddle_cfd, os.path.join(OUT_DIR, "single_paddle_cfd.step"))
export_stl(paddle_cfd, os.path.join(OUT_DIR, "single_paddle_cfd.stl"))
export_step(Compound(paddles_4x_closed), os.path.join(OUT_DIR, "paddles_4x_closed_check.step"))
export_stl(Compound(paddles_4x_closed), os.path.join(OUT_DIR, "paddles_4x_closed_check.stl"))

# Quick report for script output
kinematics = {"rod_len_mm": ROD_LEN, "poses": [info_open, info_tvc, info_closed]}
with open(os.path.join(OUT_DIR, "tvc_kinematics.json"), "w") as f:
    json.dump(kinematics, f, indent=2)

# Return open 1-of-4 assembly as `part` for GemCAD interference audit & render
part = Compound(solids_open)
print(json.dumps(kinematics))
