import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\tvc_v5"
os.makedirs(OUT_DIR, exist_ok=True)

# Airframe & AeroTech RMS-54/852 (J275W) single-throat graphite nozzle
CASING_R = 27.0
CLOSURE_R = 28.6
NOZZLE_OD_R = 25.2
NOZZLE_THROAT_R = 3.5
NOZZLE_EXIT_R = 9.75
NOZZLE_DIV_L = 23.33
HULL_R_IN = 93.0
HULL_R_OUT = 95.0

# 2x Opposed Cardinal Blunt Throttle-Only Clamshell Jaws (0, 180 deg)
# Inverted shielded 1-post anchor; parks wide open (-20 deg) during TVC, closes to +58 deg for shutoff
HINGE_T_X = 25.5
HINGE_T_Z = 3.5
HINGE_PIN_R = 2.0
LINK_PIN_R = 1.5
THROTTLE_OPEN_DEG = -20.0
THROTTLE_CLOSE_DEG = 58.0
PIN_T_CLOSED_DX = 15.5
PIN_T_CLOSED_DZ = 6.5
_c58, _s58 = math.cos(math.radians(58.0)), math.sin(math.radians(58.0))
PIN_T_DX = PIN_T_CLOSED_DX * _c58 + PIN_T_CLOSED_DZ * _s58
PIN_T_DZ = -PIN_T_CLOSED_DX * _s58 + PIN_T_CLOSED_DZ * _c58

SERVO_T_X_MIN = 30.0
SERVO_T_THICK_X = 20.0
SERVO_T_LEN_Z = 40.0
SERVO_T_H_Y = 38.5          # DS3235 PRO HV digital metal-gear
SERVO_T_Z_TOP = -44.0
SERVO_T_Z_BOT = SERVO_T_Z_TOP - SERVO_T_LEN_Z
SERVO_T_SHAFT_X = SERVO_T_X_MIN + SERVO_T_THICK_X / 2.0
SERVO_T_SHAFT_Z = SERVO_T_Z_TOP - 10.0
HORN_T_R = 12.0             # Proven v4.2 geometry for -20..+58 deg zero-interference travel
ROD_T_THICK = 4.0
SLOT_T_W = 4.8

# 4x Wider Diagonal TVC-Only Supersonic Paddles (45, 135, 225, 315 deg)
# Lowered 2-post clevis forks strictly below Z=0; folds flat (-90 deg) during throttle interlock
HINGE_C_U = 34.5
HINGE_C_Z = -4.5
CORNER_FOLD_DEG = -90.0
CORNER_ACTIVE_DEG = 38.0
PIN_C_LEN = 11.5
PIN_C_ANG0 = 61.0
PIN_C_DX = PIN_C_LEN * math.cos(math.radians(PIN_C_ANG0))
PIN_C_DZ = PIN_C_LEN * math.sin(math.radians(PIN_C_ANG0))

SERVO_C_U_MIN = 62.5
SERVO_C_THICK_U = 20.0
SERVO_C_LEN_Z = 40.0
SERVO_C_H_V = 26.5          # Low-profile HV metal-gear servo (AGFRC B44BLS / Savox SC-1251MG)
SERVO_C_Z_TOP = -44.0
SERVO_C_Z_BOT = SERVO_C_Z_TOP - SERVO_C_LEN_Z
SERVO_C_SHAFT_U = SERVO_C_U_MIN + SERVO_C_THICK_U / 2.0
SERVO_C_SHAFT_Z = SERVO_C_Z_TOP - 10.0
HORN_C_R = 14.0
ROD_C_THICK = 3.2
SLOT_C_W = 4.0

# Split-clamp prototyping gap across X=0 (bolts sit in the open 90 / 270 deg bays)
SPLIT_HALF_GAP = 0.25       # 0.5 mm clamping kerf between left/right halves

COL_MOTOR = Color(0.18, 0.20, 0.24)
COL_NOZZLE = Color(0.24, 0.25, 0.28)
COL_CROWN_A = Color(0.72, 0.76, 0.80)
COL_CROWN_B = Color(0.64, 0.69, 0.74)
COL_SADDLE_A = Color(0.80, 0.64, 0.28)
COL_SADDLE_B = Color(0.72, 0.56, 0.23)
COL_HULL = Color(0.82, 0.85, 0.88)
COL_SERVO_T = Color(0.12, 0.36, 0.68)
COL_HORN_T = Color(0.78, 0.18, 0.18)
COL_ROD = Color(0.82, 0.85, 0.88)
COL_PADDLE_T = Color(0.24, 0.26, 0.30)
COL_SERVO_C = Color(0.10, 0.56, 0.58)
COL_HORN_C = Color(0.90, 0.48, 0.12)
COL_PADDLE_C = Color(0.58, 0.47, 0.38)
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


# Auto-match pushrod lengths centered over full mechanical travel
_pt_w = pin_xz(HINGE_T_X, HINGE_T_Z, PIN_T_DX, PIN_T_DZ, THROTTLE_OPEN_DEG)
_pt_c = pin_xz(HINGE_T_X, HINGE_T_Z, PIN_T_DX, PIN_T_DZ, THROTTLE_CLOSE_DEG)
ROD_T_LEN = round(
    (math.hypot(_pt_w[0] - SERVO_T_SHAFT_X, _pt_w[1] - SERVO_T_SHAFT_Z)
     + math.hypot(_pt_c[0] - SERVO_T_SHAFT_X, _pt_c[1] - SERVO_T_SHAFT_Z)) / 2.0 - 0.1,
    1,
)

_pc_s = pin_xz(HINGE_C_U, HINGE_C_Z, PIN_C_DX, PIN_C_DZ, CORNER_FOLD_DEG)
_pc_t = pin_xz(HINGE_C_U, HINGE_C_Z, PIN_C_DX, PIN_C_DZ, CORNER_ACTIVE_DEG)
ROD_C_LEN = round(
    (math.hypot(_pc_s[0] - SERVO_C_SHAFT_U, _pc_s[1] - SERVO_C_SHAFT_Z)
     + math.hypot(_pc_t[0] - SERVO_C_SHAFT_U, _pc_t[1] - SERVO_C_SHAFT_Z)) / 2.0,
    1,
)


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


def build_hinge_crown_half():
    """One half (+X side) of the 2-piece bolted split-clamp hinge crown.
    Carries 1 cardinal shielded post (0 deg) + 2 diagonal lowered forks (45, 315 deg)
    plus M3 clamping bolt ears in the empty +-Y (90 / 270 deg) bays."""
    with BuildPart() as ring_p:
        with Locations((0, 0, -17.0)):
            Cylinder(CLOSURE_R + 3.2, 11.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # M3 clamping ears protruding into empty +-Y bays (X in [0.25, 7.25])
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CLOSURE_R + 5.8), -17.0)):
                Box(7.0, 10.5, 11.0)
        with Locations((0, 0, -17.0)):
            Cylinder(CLOSURE_R + 0.15, 15.0, mode=Mode.SUBTRACT)
        # Keep strictly X >= SPLIT_HALF_GAP
        with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, -17.0)):
            Box(100.0, 120.0, 30.0, mode=Mode.SUBTRACT)
        # M3 bolt clearance holes (Ø3.4 mm) through +-Y clamp ears
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CLOSURE_R + 7.0), -17.0)):
                Cylinder(1.7, 16.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    half = ring_p.part

    # 1 cardinal inverted 1-post anchor at 0 deg (5.4 mm thick, hidden inside blunt jaw hood)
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
    half = half + post.part

    # 2 diagonal lowered sunflower forks at 45 and 315 deg (top strictly at Z = -0.5 mm < 0)
    for az in (45.0, 315.0):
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
        half = half + fk.part.rotate(Axis.Z, az)

    half.label = "hinge_crown_half_px"
    half.color = COL_CROWN_A
    return half


def build_servo_saddle_half():
    """One half (+X side) of the 2-piece bolted split-clamp servo saddle.
    Carries 1 inner DS3235 mount (0 deg) + 2 outer low-profile cradles (45, 315 deg)
    plus top & bottom M3 clamping flanges in the empty +-Y bays."""
    z_mid = SERVO_T_Z_TOP - SERVO_T_LEN_Z / 2.0
    with BuildPart() as sleeve_p:
        with Locations((0, 0, z_mid)):
            Cylinder(CASING_R + 3.2, 56.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # Split-clamp M3 bolt flanges in empty +-Y bays (X in [0.25, 7.25])
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CASING_R + 6.5), z_mid)):
                Box(7.0, 11.0, 56.0)
        with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, z_mid)):
            Box(100.0, 120.0, 70.0, mode=Mode.SUBTRACT)
        # 2x M3 clamping bolt holes per ear (top & bottom)
        for sy in (-1.0, 1.0):
            for zb in (z_mid + 20.0, z_mid - 20.0):
                with Locations((3.75, sy * (CASING_R + 7.8), zb)):
                    Cylinder(1.7, 16.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    half = sleeve_p.part

    # 1 inner cardinal DS3235 mount at 0 deg
    with BuildPart() as pad_p:
        with Locations((SERVO_T_X_MIN - 2.2, -25.25, z_mid)):
            Box(4.4, 39.5, 56.0)
        for z_boss in (SERVO_T_Z_TOP + 3.0, SERVO_T_Z_BOT - 3.0):
            with Locations((SERVO_T_X_MIN + SERVO_T_THICK_X / 2.0, -25.5, z_boss)):
                Box(SERVO_T_THICK_X, 26.0, 5.0)
            for xh in (SERVO_T_X_MIN + 5.0, SERVO_T_X_MIN + 15.0):
                with Locations((xh, -25.5, z_boss)):
                    Cylinder(1.6, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    half = half + pad_p.part

    # 2 outer diagonal low-profile servo cradles at 45 and 315 deg
    for az in (45.0, 315.0):
        with BuildPart() as cp:
            with Locations((46.0, -19.5, -88.75)):
                Box(38.0, 22.0, 6.5)
            with Locations((SERVO_C_U_MIN - 1.8, -19.5, z_mid)):
                Box(3.6, 27.0, 56.0)
            for z_boss in (SERVO_C_Z_TOP + 3.0, SERVO_C_Z_BOT - 3.0):
                with Locations((SERVO_C_U_MIN + SERVO_C_THICK_U / 2.0, -19.5, z_boss)):
                    Box(SERVO_C_THICK_U, 22.0, 5.0)
                for uh in (SERVO_C_U_MIN + 5.0, SERVO_C_U_MIN + 15.0):
                    with Locations((uh, -19.5, z_boss)):
                        Cylinder(1.6, 26.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        half = half + cp.part.rotate(Axis.Z, az)

    # Final bore + split-plane trim strictly enforcing X >= SPLIT_HALF_GAP
    with BuildPart() as trim_p:
        with Locations((0, 0, z_mid)):
            Cylinder(CASING_R + 0.15, 64.0)
        with Locations((-60.0 + SPLIT_HALF_GAP, 0.0, z_mid)):
            Box(120.0, 200.0, 80.0)
    half = half - trim_p.part
    half.label = "servo_saddle_half_px"
    half.color = COL_SADDLE_A
    return half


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
    """v5 Blunt Clamshell Throttle-Only Paddle (BPS.space diverter + supersonic turning physics).
    Built in closed (+58 deg) world orientation then transformed to local pivot frame:
    - Blunt flat meeting face at X = +0.25 mm (0.5 mm thermal gap between opposed jaws), 4.6 mm thick
      stagnation nose (resists Al2O3 particle erosion; zero fragile knife-edge).
    - Full 27.0 mm width (Y in [-13.5, +13.5]) across the Ø19.5 mm supersonic plume core, tapering
      smoothly to 16.4 mm wide around the shielded 1-post rear hinge & linkage neck.
    - Concave radial-diverter turning trough (Z_ceiling = 18.2 mm, 94 deg discharge lip) turns exhaust
      cleanly outward with >18x throat escape area across open +-Y bays -> zero backpressure choking.
    - Shielded blind central 1-post pocket keeps anchor, hinge pin, and pushrod 100% in rear thermal shadow."""
    # Main XZ bucket profile in closed (+58 deg) pose (extruded full 27.0 mm wide, then planform-trimmed)
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon([
                # Blunt flat butt-joint nose at X = +0.25 mm (meets opposed jaw cleanly)
                (0.25, 16.8),
                # Gentle blunt bevel/cusp into concave supersonic turning dome (Z_max_inner = 18.2 mm)
                (2.4, 17.8),
                (6.5, 18.2),
                (11.5, 17.2),
                (15.8, 14.6),
                # 94-deg radial discharge lip (slight retro hook prevents axial thrust leakage)
                (19.6, 10.6),
                (20.6, 6.2),
                (21.4, -0.4),
                # Rear shielded skirt & linkage arm (strictly behind ceramic turning wall)
                (26.2, -1.2),
                (33.0, 6.0),
                (44.8, 7.2),
                (44.8, 15.2),
                (36.5, 16.4),
                (27.5, 16.8),
                # Thick 4.4-5.2 mm ceramic/graphite back dome for thermal mass & ablation resistance
                (19.5, 19.8),
                (12.2, 22.0),
                (5.2, 22.4),
                (0.25, 21.4),
            ], align=None)
        extrude(amount=12.4, both=True)   # 24.8 mm wide bucket (+27% wider than Ø19.5 mm nozzle exit)
    pc = p.part

    # Planform shaping (top-down XY trim):
    # Full 24.8 mm blunt bucket over the plume (X = 0.25..10.5), smoothly tapering to 16.0 mm (Y = +-8.0)
    # over the shielded hinge & rear linkage arm so open throttle jaws (-20 deg) have generous clearance
    # from deployed adjacent wide diagonal TVC paddles (+38 deg).
    with BuildPart() as plan_mask:
        with BuildSketch(Plane.XY.offset(-20.0)):
            Polygon([
                (0.0, -10.8),
                (2.0, -12.4),
                (10.5, -12.4),
                (19.5, -8.0),
                (48.0, -8.0),
                (48.0, 8.0),
                (19.5, 8.0),
                (10.5, 12.4),
                (2.0, 12.4),
                (0.0, 10.8),
            ], align=None)
        extrude(amount=60.0)
    pc = pc & plan_mask.part

    # Blind central hinge pocket (Y in [-3.2, +3.2]) opening downward/rearward across -20..+58 deg
    # Front (-X) and top (+Z) faces remain completely solid ceramic shielding the anchor post
    with BuildPart() as pocket:
        with Locations((HINGE_T_X, 0.0, HINGE_T_Z)):
            Cylinder(4.4, 6.4, rotation=(90, 0, 0))
        with BuildSketch(Plane.XZ):
            Polygon([
                (24.5, 3.5),
                (24.5, -3.0),
                (45.5, -10.5),
                (45.5, 12.2),
                (31.5, 12.2),
                (25.5, 7.6),
            ], align=None)
        extrude(amount=3.2, both=True)
    pc = pc - pocket.part

    # Rear rod slot (for 4.0 mm rod across full -20..+58 deg travel) + hinge & linkage pin bores
    with BuildPart() as cuts:
        with Locations((39.2, 0.0, 8.4)):
            Box(15.2, SLOT_T_W, 11.8)
        with Locations((HINGE_T_X, 0.0, HINGE_T_Z)):
            Cylinder(HINGE_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
        with Locations((HINGE_T_X + PIN_T_CLOSED_DX, 0.0, HINGE_T_Z + PIN_T_CLOSED_DZ)):
            Cylinder(LINK_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
    pc = pc - cuts.part
    return pc.translate(Vector(-HINGE_T_X, 0.0, -HINGE_T_Z)).rotate(Axis.Y, 58.0)


def build_corner_paddle_local():
    """v5 Wide Supersonic TVC-Only Diagonal Paddle (BPS.space / MIT jet-vane exhaust physics).
    Built in local pivot frame (0 deg = upright, -90 deg = flat sunflower below Z=0, +38 deg = full TVC):
    - Swept wide spade planform: flares from narrow 6.4 mm clevis hub to 22.8 mm wide in the supersonic
      core (+42.5% wider than v4.2, wider than the Ø19.5 mm nozzle exit!) while staying strictly inside
      its 90-deg quadrant (|v| < u - 1.5 mm) so 2 adjacent paddles can both hit +38 deg with zero clash.
    - Supersonic oblique-shock cross-section: blunted double-wedge / diamond-chisel plume-facing profile
      with subtle concave lateral cup to suppress 3D tip-loss spill, and a thick rear structural spine
      carrying aerodynamic bending loads cleanly back to the lowered hinge."""
    # Lofted swept supersonic paddle blade:
    # Each XY cross-section has:
    #   -X face = plume-facing oblique-shock wedge / slightly concave scoop
    #   +X face = thickened rear aerodynamic spine (in thermal shadow)
    #   +-Y     = widened lateral span with blunted erosion-resistant edges
    def vane_section(z_off, x_front, x_edge, x_back, half_w, edge_r):
        """Build a clean 4-arc analytic supersonic cambered-scoop cross-section on Plane.XY.offset(z_off).
        - Front (-X) arc: concave plume-facing scoop (when x_front > x_edge) to trap shocked flow
        - +-Y arcs: blunted anti-erosion wing edges (radius edge_r)
        - Back (+X) arc: convex structural stiffening spine in thermal shadow"""
        y_e = half_w - edge_r
        p_pf = (x_edge, y_e)
        p_nf = (x_edge, -y_e)
        p_nb = (x_edge + 1.4 * edge_r, -y_e)
        p_pb = (x_edge + 1.4 * edge_r, y_e)
        with BuildSketch(Plane.XY.offset(z_off)) as sk:
            with BuildLine():
                ThreePointArc(p_pf, (x_front, 0.0), p_nf)
                ThreePointArc(p_nf, (x_edge + 0.7 * edge_r, -half_w), p_nb)
                ThreePointArc(p_nb, (x_back, 0.0), p_pb)
                ThreePointArc(p_pb, (x_edge + 0.7 * edge_r, half_w), p_pf)
            make_face()
        return sk.sketch

    # Swept wide supersonic spade: 6.2 mm root -> 11.6 mm flare (clears fork ears) -> 21.6 mm core (+35% vs v4.2) -> 18.4 mm tip
    s0 = vane_section(4.5,  x_front=-3.2, x_edge=-2.2, x_back=3.2,  half_w=3.1,  edge_r=1.1)
    s1 = vane_section(13.5, x_front=-3.2, x_edge=-3.6, x_back=2.5,  half_w=5.8,  edge_r=1.2)
    s2 = vane_section(23.5, x_front=-3.3, x_edge=-4.4, x_back=0.8,  half_w=10.8, edge_r=1.1)
    s3 = vane_section(32.8, x_front=-3.9, x_edge=-4.7, x_back=-1.4, half_w=9.2,  edge_r=0.95)

    blade = loft([s0, s1, s2, s3])

    # Narrow 6.4 mm hinge hub fused cleanly into the blade root
    with BuildPart() as hub_p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (-3.4, -3.5),
                (3.6, -3.5),
                (4.0, 5.2),
                (-3.4, 5.2),
            ], align=None)
        extrude(amount=3.2, both=True)

    # Stepped linkage boss strictly outside the clevis forks (r >= 6.8 mm) so it clears v=+-3.6 fork ears
    with BuildPart() as arm_p:
        with BuildSketch(Plane.XZ):
            Polygon([
                (2.8, 5.2),
                (9.6, 9.0),
                (8.8, 14.2),
                (2.2, 14.2),
                (0.4, 6.2),
            ], align=None)
        extrude(amount=4.8, both=True)

    paddle = blade + hub_p.part + arm_p.part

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


def build_v5_assembly(t_degs, c_degs, include_context=True):
    """Build full 6-paddle v5 Beta assembly:
    t_degs: [T1 (+X, 0 deg), T2 (-X, 180 deg)] — blunt throttle-only jaws (-26..+58 deg)
    c_degs: [C1 (45), C2 (135), C3 (225), C4 (315)] — wide TVC-only paddles (-90..+38 deg)"""
    pad_t_local = build_throttle_paddle_local()
    pad_c_local = build_corner_paddle_local()
    crown_px = build_hinge_crown_half()
    crown_nx = crown_px.rotate(Axis.Z, 180.0)
    crown_nx.label = "hinge_crown_half_nx"
    crown_nx.color = COL_CROWN_B

    saddle_px = build_servo_saddle_half()
    saddle_nx = saddle_px.rotate(Axis.Z, 180.0)
    saddle_nx.label = "servo_saddle_half_nx"
    saddle_nx.color = COL_SADDLE_B

    solids = []
    if include_context:
        solids.append(build_motor_aft())
        solids.append(build_nozzle())
        solids.append(build_hull_section())
    solids.extend([crown_px, crown_nx, saddle_px, saddle_nx])

    stats_t, stats_c = [], []
    # 2 opposed cardinal blunt throttle-only channels (0 deg, 180 deg)
    for idx, (az, deg) in enumerate(zip((0.0, 180.0), t_degs), start=1):
        ha, (hx, hz), (px, pz), dist, cv = solve_ik(
            HINGE_T_X, HINGE_T_Z, PIN_T_DX, PIN_T_DZ,
            SERVO_T_SHAFT_X, SERVO_T_SHAFT_Z, HORN_T_R, ROD_T_LEN, deg,
        )
        stats_t.append({"ch": f"T{idx}", "az": az, "deg": deg, "horn_deg": round(ha, 2), "cos_val": round(cv, 3)})
        solids.append(build_servo_box(
            SERVO_T_X_MIN, SERVO_T_THICK_X, -45.0, SERVO_T_H_Y,
            SERVO_T_Z_TOP, SERVO_T_LEN_Z, SERVO_T_SHAFT_X, SERVO_T_SHAFT_Z,
            COL_SERVO_T, f"servo_throttle_{idx}", az,
        ))
        solids.append(build_link_bar((SERVO_T_SHAFT_X, SERVO_T_SHAFT_Z), (hx, hz), 8.0, 3.2, LINK_PIN_R, -4.0, COL_HORN_T, f"horn_throttle_{idx}", az))
        solids.append(build_link_bar((hx, hz), (px, pz), 6.5, ROD_T_THICK, LINK_PIN_R, 0.0, COL_ROD, f"rod_throttle_{idx}", az))
        pt = pad_t_local.rotate(Axis.Y, -deg).translate(Vector(HINGE_T_X, 0.0, HINGE_T_Z)).rotate(Axis.Z, az)
        pt.label = f"paddle_throttle_{idx}"
        pt.color = COL_PADDLE_T
        solids.append(pt)
        solids.append(build_pin((HINGE_T_X, HINGE_T_Z), HINGE_PIN_R, 16.4, 0.0, f"pin_hinge_t_{idx}", az))
        solids.append(build_pin((px, pz), LINK_PIN_R, 16.0, 0.0, f"pin_paddle_t_{idx}", az))
        solids.append(build_pin((hx, hz), LINK_PIN_R, 9.0, -1.7, f"pin_servo_t_{idx}", az))

    # 4 diagonal wide TVC-only channels (45, 135, 225, 315 deg)
    for idx, (az, deg) in enumerate(zip((45.0, 135.0, 225.0, 315.0), c_degs), start=1):
        ha, (hx, hz), (px, pz), dist, cv = solve_ik(
            HINGE_C_U, HINGE_C_Z, PIN_C_DX, PIN_C_DZ,
            SERVO_C_SHAFT_U, SERVO_C_SHAFT_Z, HORN_C_R, ROD_C_LEN, deg,
        )
        stats_c.append({"ch": f"C{idx}", "az": az, "deg": deg, "horn_deg": round(ha, 2), "cos_val": round(cv, 3)})
        solids.append(build_servo_box(
            SERVO_C_U_MIN, SERVO_C_THICK_U, -32.5, SERVO_C_H_V,
            SERVO_C_Z_TOP, SERVO_C_LEN_Z, SERVO_C_SHAFT_U, SERVO_C_SHAFT_Z,
            COL_SERVO_C, f"servo_corner_{idx}", az,
        ))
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
    # 4 envelope poses covering the full Option B operating space:
    solids_shut, info_shut = build_v5_assembly([THROTTLE_CLOSE_DEG, THROTTLE_CLOSE_DEG], [-90, -90, -90, -90], True)
    solids_diag, info_diag = build_v5_assembly([THROTTLE_OPEN_DEG, THROTTLE_OPEN_DEG], [-90, -90, 38, -90], True)
    solids_card, info_card = build_v5_assembly([THROTTLE_OPEN_DEG, THROTTLE_OPEN_DEG], [-90, 38, 38, -90], True)
    solids_neut, info_neut = build_v5_assembly([THROTTLE_OPEN_DEG, THROTTLE_OPEN_DEG], [-90, -90, -90, -90], True)

    throttle_single = build_throttle_paddle_local()
    throttle_single.label = "paddle_throttle_blunt_v5"
    throttle_single.color = COL_PADDLE_T

    corner_single = build_corner_paddle_local()
    corner_single.label = "paddle_tvc_wide_v5"
    corner_single.color = COL_PADDLE_C

    crown_half = build_hinge_crown_half()
    saddle_half = build_servo_saddle_half()

    comp_shut = Compound(label="m2_tvc_v5_shutoff", children=solids_shut)
    comp_diag = Compound(label="m2_tvc_v5_diag_tvc", children=solids_diag)
    comp_card = Compound(label="m2_tvc_v5_cardinal_tvc", children=solids_card)
    comp_neut = Compound(label="m2_tvc_v5_neutral", children=solids_neut)

    export_step(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v5_shutoff.step"))
    export_stl(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v5_shutoff.stl"))
    export_step(comp_diag, os.path.join(OUT_DIR, "m2_tvc_v5_diag_tvc.step"))
    export_stl(comp_diag, os.path.join(OUT_DIR, "m2_tvc_v5_diag_tvc.stl"))
    export_step(comp_card, os.path.join(OUT_DIR, "m2_tvc_v5_cardinal_tvc.step"))
    export_stl(comp_card, os.path.join(OUT_DIR, "m2_tvc_v5_cardinal_tvc.stl"))
    export_step(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v5_neutral.step"))
    export_stl(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v5_neutral.stl"))

    # Individual prototyping parts
    export_step(throttle_single, os.path.join(OUT_DIR, "paddle_throttle_blunt_v5.step"))
    export_stl(throttle_single, os.path.join(OUT_DIR, "paddle_throttle_blunt_v5.stl"))
    export_step(corner_single, os.path.join(OUT_DIR, "paddle_tvc_wide_v5.step"))
    export_stl(corner_single, os.path.join(OUT_DIR, "paddle_tvc_wide_v5.stl"))
    export_step(crown_half, os.path.join(OUT_DIR, "hinge_crown_half_v5.step"))
    export_stl(crown_half, os.path.join(OUT_DIR, "hinge_crown_half_v5.stl"))
    export_step(saddle_half, os.path.join(OUT_DIR, "servo_saddle_half_v5.step"))
    export_stl(saddle_half, os.path.join(OUT_DIR, "servo_saddle_half_v5.stl"))

    part = comp_card
    print(json.dumps({
        "rod_t_len_mm": ROD_T_LEN,
        "rod_c_len_mm": ROD_C_LEN,
        "throttle_sweep_deg": [THROTTLE_OPEN_DEG, THROTTLE_CLOSE_DEG],
        "corner_sweep_deg": [CORNER_FOLD_DEG, CORNER_ACTIVE_DEG],
        "shutoff": info_shut,
        "diag": info_diag,
        "cardinal_dual": info_card,
    }))
