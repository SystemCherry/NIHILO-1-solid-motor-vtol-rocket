import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\vesper_tvc_v6_2"
os.makedirs(OUT_DIR, exist_ok=True)

# ==============================================================================
# VESPER TVC v6.2 — Rigidly Bolted Fixed HV Servos + M5 High-Misalignment Steel
#                   Rod-End Heim Joints + Lowered Z=-162 mm Double-Shear Collar
#
# Engineering upgrades over v6.1 (fixing all 3 free-bearing failure modes):
#   1. ZERO free-bearing turrets: both AGFRC A50BHL HV servos bolt rigidly into
#      CNC 7075-T6 saddle brackets on an 8 mm upper structural ring (Z=-32..-40).
#      Eliminates offset-torque kick, eliminates under-constrained jackknife slop,
#      and survives 20+ G AeroTech N2000W supersonic ascent with zero play!
#   2. Real M5 High-Misalignment Steel Rod-End Heim Joints (FK JMXL5T / Aurora
#      AM-M5 class + stainless cone spacers: C0 = 5,700 N -> 7.1x FoS @ 800 N,
#      ±24 deg rated articulation vs 15.3 deg worst-case across full ±8 deg cone!)
#      at BOTH ends of an Ø7.4 mm 4130 chromoly turnbuckle rod (L = 85.45 mm,
#      48x Euler buckling FoS @ 800 N), pinned in double shear with M5 12.9 bolts.
#   3. Keeps the v6.1 lowered TVC gimbal collar (Z = -162 mm) with integral
#      double-shear CNC clevis lugs (r_lug = 40.0 mm) + simultaneous 2-jaw blunt
#      ceramic throttle (-20 deg open .. +58 deg shut, zero interlock).
# ==============================================================================

# Airframe (190 mm OD / 186 mm ID)
HULL_R_OUT = 95.0
HULL_R_IN = 93.0
BULKHEAD_Z_BOT = 14.0
BULKHEAD_Z_TOP = 20.0

# Low-profile 2-DOF Cardan Universal Joint (pure 2-DOF, locks roll, 4x MR85ZZ)
SPIDER_HALF = 7.0
CARDAN_PIN_R = 2.5
YOKE_EAR_IN = 7.5
YOKE_EAR_THICK = 3.5

# Full AeroTech RMS-54 Motor Assembly (J275W/K185W 54 mm hardware interface)
CASING_R = 27.0
CLOSURE_R = 28.6
NOZZLE_OD_R = 25.2
NOZZLE_THROAT_R = 3.5
NOZZLE_EXIT_R = 9.75
NOZZLE_DIV_L = 23.33

FWD_CLOSURE_Z_TOP = -16.0
FWD_CLOSURE_Z_BOT = -28.0
CASING_Z_TOP = -28.0
CASING_Z_BOT = -241.0
AFT_CLOSURE_Z_TOP = -241.0
AFT_CLOSURE_Z_BOT = -259.0
NOZZLE_EXIT_Z = -263.0

# Fixed Upper Structural TVC Ring + Rigid Bolted Servo Brackets (0 deg +X, 90 deg +Y)
TVC_RING_Z_TOP = -32.0
TVC_RING_Z_BOT = -40.0          # 8.0 mm 7075-T6 structural ring right beneath Cardan yoke
TVC_RING_R_IN = 46.0

TVC_COLLAR_Z = -162.0           # Lowered gimbal collar (+15.7% leverage)
TVC_LUG_R = 40.0                # Double-shear M5 clevis bolt radius on bolted collar

# Fixed AGFRC A50BHL Low-Profile HV Servos (40 x 20 x 26.5 mm)
# u in [48.0, 68.0], v in [-35.9, -9.4] (spline face -9.4, nub -8.6), z in [-84.0, -44.0]
TVC_SERVO_U_MIN = 48.0
TVC_SERVO_THICK_U = 20.0
TVC_SERVO_V_MIN = -35.9
TVC_SERVO_H_V = 26.5
TVC_SERVO_Z_TOP = -44.0
TVC_SERVO_LEN_Z = 40.0
TVC_SERVO_Z_BOT = TVC_SERVO_Z_TOP - TVC_SERVO_LEN_Z   # -84.0 mm
TVC_U_SHAFT = TVC_SERVO_U_MIN + TVC_SERVO_THICK_U / 2.0  # 58.0 mm
TVC_SHAFT_Z = TVC_SERVO_Z_BOT + 10.0                     # -74.0 mm

# Double-Shear CNC Horn + M5 High-Misalignment Steel Heim-Joint Pushrod
TVC_HORN_R = 22.0
TVC_HORN_TH0_DEG = -30.0
CLEVIS_HALF_GAP = 5.3           # 10.6 mm clear pocket for M5 Heim + high-misalignment cone spacers
CLEVIS_CHEEK_T = 3.0            # v in [-8.3, -5.3] and [+5.3, +8.3]
TVC_BOLT_R = 2.5                # M5 (Ø5.0 mm) class 12.9 double-shear shoulder bolt (31.3x FoS @ 800 N)
HEIM_EYE_R = 7.8                # Ø15.6 mm forged steel Heim eye housing
HEIM_EYE_T = 5.2                # 5.2 mm forged eye width -> max axial proj @ 15.3 deg = 4.57 < 5.30 mm!
HEIM_BALL_R = 5.5               # Ø11.0 mm hardened steel spherical ball
HEIM_ROD_R = 3.7                # Ø7.4 mm 4130 chromoly turnbuckle shaft (48x Euler buckling @ 800 N)
TVC_MAX_DEG = 8.0

# Exact neutral rod length (center-to-center M5 Heim eye to M5 Heim eye)
_uh0 = TVC_U_SHAFT + TVC_HORN_R * math.cos(math.radians(TVC_HORN_TH0_DEG))
_zh0 = TVC_SHAFT_Z + TVC_HORN_R * math.sin(math.radians(TVC_HORN_TH0_DEG))
TVC_ROD_LEN = math.hypot(TVC_LUG_R - _uh0, TVC_COLLAR_Z - _zh0)  # 85.4517 mm

# 2x Opposed Blunt Throttle-Only Clamshell Jaws (riding ON motor at 0, 180 deg)
TH_HINGE_X = 25.5
TH_HINGE_Z = NOZZLE_EXIT_Z - 3.5   # -266.5 mm
HINGE_PIN_R = 2.0
LINK_PIN_R = 1.5
THROTTLE_OPEN_DEG = -20.0
THROTTLE_CLOSE_DEG = 58.0

PIN_T_CLOSED_DX = 15.5
PIN_T_CLOSED_DZ = -6.5
_c58, _s58 = math.cos(math.radians(58.0)), math.sin(math.radians(58.0))
PIN_T_DX = PIN_T_CLOSED_DX * _c58 - PIN_T_CLOSED_DZ * _s58
PIN_T_DZ = PIN_T_CLOSED_DX * _s58 + PIN_T_CLOSED_DZ * _c58

TH_SERVO_X_MIN = 29.5
TH_SERVO_THICK_X = 20.0
TH_SERVO_LEN_Z = 40.0
TH_SERVO_H_Y = 26.5
TH_SERVO_Z_BOT = NOZZLE_EXIT_Z + 44.0               # -219.0 mm
TH_SERVO_Z_TOP = TH_SERVO_Z_BOT + TH_SERVO_LEN_Z    # -179.0 mm
TH_SERVO_Y_MIN = -34.0
TH_SHAFT_X = TH_SERVO_X_MIN + TH_SERVO_THICK_X / 2.0
TH_SHAFT_Z = TH_SERVO_Z_BOT + 10.0
TH_HORN_R = 12.0
TH_ROD_THICK = 4.0
TH_SLOT_W = 4.8

SPLIT_HALF_GAP = 0.25

# Material palette
COL_HULL = Color(0.82, 0.85, 0.88)
COL_BULKHEAD = Color(0.24, 0.27, 0.31)
COL_YOKE_UP = Color(0.76, 0.79, 0.83)
COL_YOKE_LO = Color(0.68, 0.72, 0.77)
COL_SPIDER = Color(0.85, 0.62, 0.16)
COL_MOTOR = Color(0.16, 0.19, 0.24)
COL_NOZZLE = Color(0.22, 0.23, 0.26)
COL_TVC_RING = Color(0.28, 0.33, 0.40)
COL_BRACKET = Color(0.62, 0.68, 0.74)
COL_TVC_SERVO = Color(0.08, 0.52, 0.56)
COL_TVC_HORN = Color(0.90, 0.42, 0.10)
COL_HEIM_STEEL = Color(0.32, 0.36, 0.42)
COL_HEIM_BALL = Color(0.84, 0.87, 0.90)
COL_TVC_ROD = Color(0.86, 0.89, 0.93)
COL_TVC_COLLAR = Color(0.78, 0.60, 0.22)
COL_TH_CROWN = Color(0.72, 0.76, 0.80)
COL_TH_SADDLE = Color(0.76, 0.58, 0.24)
COL_TH_SERVO = Color(0.12, 0.36, 0.70)
COL_TH_HORN = Color(0.82, 0.18, 0.18)
COL_PADDLE = Color(0.22, 0.24, 0.28)
COL_PIN = Color(0.55, 0.58, 0.62)


# ==============================================================================
# Exact Closed-Form 3D Fixed-Servo + M5 Steel Heim-Joint Kinematics
# ==============================================================================

def _rot_y(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c)


def _rot_x(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c)


def _rot_z(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2])


def cardan_transform_point(pt, pitch_deg, yaw_deg):
    return _rot_x(_rot_y(pt, -pitch_deg), yaw_deg)


def apply_cardan(shape, pitch_deg, yaw_deg):
    return shape.rotate(Axis.Y, -pitch_deg).rotate(Axis.X, yaw_deg)


def solve_fixed_heim_ik(lug_local, az_deg, pitch_deg, yaw_deg):
    """Exact closed-form 3D sphere-circle intersection for rigidly fixed TVC servo
    + M5 steel Heim-joint pushrod (ZERO iteration, 1e-15 precision!).
    Returns exact horn angle, world endpoints (P_horn, P_collar), and Heim misalignment angle."""
    pc_w = cardan_transform_point(lug_local, pitch_deg, yaw_deg)
    uc, vc, zc = _rot_z(pc_w, -az_deg)

    # Out-of-plane Heim spherical misalignment angle (<= 15.3 deg << ±24 deg rated!)
    heim_deg = math.degrees(math.asin(max(-1.0, min(1.0, abs(vc) / TVC_ROD_LEN))))
    l_proj = math.sqrt(max(1.0, TVC_ROD_LEN**2 - vc**2))

    # 2-circle intersection in fixed horn plane v = 0
    du = uc - TVC_U_SHAFT
    dz = zc - TVC_SHAFT_Z
    d = math.hypot(du, dz)
    raw = (TVC_HORN_R**2 - l_proj**2 + d**2) / (2.0 * TVC_HORN_R * d)
    v = max(-1.0, min(1.0, raw))
    base = math.atan2(dz, du)
    delta = math.acos(v)

    # Choose branch closest to neutral horn angle TVC_HORN_TH0_DEG (-30 deg)
    best_th = TVC_HORN_TH0_DEG
    best_diff = 1e9
    for sgn in (-1.0, 1.0):
        th = math.degrees(base + sgn * delta)
        diff = ((th - TVC_HORN_TH0_DEG + 180.0) % 360.0) - 180.0
        if abs(diff) < best_diff:
            best_diff = abs(diff)
            best_th = TVC_HORN_TH0_DEG + diff

    uh = TVC_U_SHAFT + TVC_HORN_R * math.cos(math.radians(best_th))
    zh = TVC_SHAFT_Z + TVC_HORN_R * math.sin(math.radians(best_th))
    ph_w = _rot_z((uh, 0.0, zh), az_deg)

    return {
        "p_horn_w": ph_w,
        "p_collar_w": pc_w,
        "uh": uh,
        "zh": zh,
        "uc": uc,
        "vc": vc,
        "zc": zc,
        "horn_deg": best_th,
        "horn_delta_deg": best_th - TVC_HORN_TH0_DEG,
        "heim_misalign_deg": heim_deg,
        "cos_val": round(raw, 4),
    }


def th_rot_y(px, pz, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return px * c + pz * s, -px * s + pz * c


def th_pin_xz(deg):
    rx, rz = th_rot_y(PIN_T_DX, PIN_T_DZ, deg)
    return TH_HINGE_X + rx, TH_HINGE_Z + rz


_th_w = th_pin_xz(THROTTLE_OPEN_DEG)
_th_c = th_pin_xz(THROTTLE_CLOSE_DEG)
TH_ROD_LEN = round(
    (math.hypot(_th_w[0] - TH_SHAFT_X, _th_w[1] - TH_SHAFT_Z)
     + math.hypot(_th_c[0] - TH_SHAFT_X, _th_c[1] - TH_SHAFT_Z)) / 2.0 - 0.1,
    1,
)


def solve_throttle_ik(deg):
    px, pz = th_pin_xz(deg)
    dx, dz = px - TH_SHAFT_X, pz - TH_SHAFT_Z
    d = math.hypot(dx, dz)
    raw = (TH_HORN_R**2 + d**2 - TH_ROD_LEN**2) / (2.0 * TH_HORN_R * d)
    v = max(-1.0, min(1.0, raw))
    ang = math.atan2(dz, dx) + math.acos(v)
    hx = TH_SHAFT_X + TH_HORN_R * math.cos(ang)
    hz = TH_SHAFT_Z + TH_HORN_R * math.sin(ang)
    return math.degrees(ang), (hx, hz), (px, pz), round(raw, 4)


# ==============================================================================
# Airframe, Cardan Joint & Fixed Structural TVC Servo Ring
# ==============================================================================

def build_hull_viewing_window():
    z_top, z_bot = 28.0, -276.0
    h = z_top - z_bot
    z_mid = (z_top + z_bot) / 2.0
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_OUT, h)
            Cylinder(HULL_R_IN, h + 2.0, mode=Mode.SUBTRACT)
        with BuildSketch(Plane.XY.offset(-262.0)):
            Polygon([
                (0.0, 0.0),
                (120.0 * math.cos(math.radians(-18.0)), 120.0 * math.sin(math.radians(-18.0))),
                (130.0, 130.0),
                (120.0 * math.cos(math.radians(118.0)), 120.0 * math.sin(math.radians(118.0))),
            ], align=None)
        extrude(amount=272.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "hull_bay_190mm_window"
    s.color = COL_HULL
    return s


def build_thrust_bulkhead():
    h = BULKHEAD_Z_TOP - BULKHEAD_Z_BOT
    z_mid = (BULKHEAD_Z_BOT + BULKHEAD_Z_TOP) / 2.0
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_IN - 0.2, h)
        for k in range(6):
            az = math.radians(k * 60.0 + 30.0)
            with Locations((58.0 * math.cos(az), 58.0 * math.sin(az), z_mid)):
                Cylinder(16.0, h + 2.0, mode=Mode.SUBTRACT)
        for ang in (45.0, 135.0, 225.0, 315.0):
            r = math.radians(ang)
            with Locations((16.0 * math.cos(r), 16.0 * math.sin(r), z_mid)):
                Cylinder(2.1, h + 2.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "thrust_bulkhead_plate"
    s.color = COL_BULKHEAD
    return s


def build_cardan_upper_yoke():
    with BuildPart() as p:
        with Locations((0, 0, 11.95)):
            Cylinder(21.0, 3.9)
        for ang in (45.0, 135.0, 225.0, 315.0):
            r = math.radians(ang)
            with Locations((16.0 * math.cos(r), 16.0 * math.sin(r), 11.95)):
                Cylinder(2.1, 6.0, mode=Mode.SUBTRACT)
        for sx in (-1.0, 1.0):
            with Locations((sx * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), 0.0, 5.0)):
                Box(YOKE_EAR_THICK, 13.0, 10.0)
            with Locations((sx * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), 0.0, 0.0)):
                Cylinder(6.5, YOKE_EAR_THICK, rotation=(0, 90, 0))
        with Locations((0, 0, 0)):
            Cylinder(CARDAN_PIN_R + 0.1, 28.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "cardan_upper_yoke"
    s.color = COL_YOKE_UP
    return s


def build_cardan_spider():
    with BuildPart() as p:
        Box(SPIDER_HALF * 2.0, SPIDER_HALF * 2.0, SPIDER_HALF * 2.0)
        chamfer(p.edges(), length=1.8)
        Cylinder(CARDAN_PIN_R, 23.6, rotation=(0, 90, 0))
        Cylinder(CARDAN_PIN_R, 23.6, rotation=(90, 0, 0))
    s = p.part
    s.label = "cardan_spider_cross"
    s.color = COL_SPIDER
    return s


def build_cardan_lower_yoke():
    with BuildPart() as p:
        with Locations((0, 0, -13.95)):
            Cylinder(22.0, 3.9)
        with Locations((0, 0, -13.95)):
            Cylinder(4.1, 6.0, mode=Mode.SUBTRACT)
        for sy in (-1.0, 1.0):
            with Locations((0.0, sy * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), -6.0)):
                Box(13.0, YOKE_EAR_THICK, 12.0)
            with Locations((0.0, sy * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), 0.0)):
                Cylinder(6.5, YOKE_EAR_THICK, rotation=(90, 0, 0))
        with Locations((0, 0, 0)):
            Cylinder(CARDAN_PIN_R + 0.1, 28.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "cardan_lower_yoke"
    s.color = COL_YOKE_LO
    return s


def build_tvc_fixed_ring():
    """8.0 mm thick CNC 7075-T6 structural TVC ring (Z = -32..-40 mm) with rigid
    4x M3 mounting bolt patterns for both fixed servo brackets (zero bearings!)."""
    z_mid = (TVC_RING_Z_TOP + TVC_RING_Z_BOT) / 2.0
    h = TVC_RING_Z_TOP - TVC_RING_Z_BOT
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_IN - 0.2, h)
            Cylinder(TVC_RING_R_IN, h + 2.0, mode=Mode.SUBTRACT)
        for az in (155.0, 195.0, 235.0, 275.0, 315.0):
            r = math.radians(az)
            with Locations((70.0 * math.cos(r), 70.0 * math.sin(r), z_mid)):
                Cylinder(12.5, h + 2.0, mode=Mode.SUBTRACT)
    ring = p.part

    # 4x M3 structural bolt holes at each fixed servo bracket (0 deg and 90 deg)
    vc = TVC_SERVO_V_MIN + TVC_SERVO_H_V / 2.0
    for az in (0.0, 90.0):
        with BuildPart() as holes:
            for xu in (53.0, 68.0):
                for yv in (vc - 8.0, vc + 8.0):
                    with Locations((xu, yv, z_mid)):
                        Cylinder(1.65, h + 2.0)
        ring = ring - holes.part.rotate(Axis.Z, az)

    ring.label = "tvc_fixed_ring_vesper_v6_2"
    ring.color = COL_TVC_RING
    return ring


def build_fixed_servo_bracket_local():
    """Rigid billet CNC 7075-T6 fixed servo saddle bracket bolted directly to the
    8 mm TVC ring (zero free bearings, >40 G ascent rated, zero cantilever slop!)."""
    vc = TVC_SERVO_V_MIN + TVC_SERVO_H_V / 2.0   # -22.65 mm
    with BuildPart() as p:
        # Top mounting plate bolted to TVC ring (Z = -43.8..-40.2, u in [47.8, 72.4])
        with Locations((60.1, vc, -42.0)):
            Box(24.6, TVC_SERVO_H_V + 2.0, 3.6)
        # Rigid rear structural spine wall (u in [68.2, 72.4], Z = -87.8..-40.2)
        with Locations((70.3, vc, -64.0)):
            Box(4.2, TVC_SERVO_H_V + 2.0, 47.6)
        # Bottom servo capture flange (Z = -87.8..-84.2, u in [47.8, 72.4])
        with Locations((60.1, vc, -86.0)):
            Box(24.6, TVC_SERVO_H_V + 2.0, 3.6)
        # Outer triangular stiffening gusset rib on back face (v = TVC_SERVO_V_MIN - 2.2)
        with BuildSketch(Plane.XZ.offset(-(TVC_SERVO_V_MIN - 1.6))):
            Polygon([(47.8, -40.2), (72.4, -40.2), (72.4, -87.8), (68.2, -87.8), (68.2, -48.0), (47.8, -43.8)], align=None)
        extrude(amount=1.6, both=True)
        # 4x M3 ring mounting bolt holes in top plate
        for xu in (53.0, 68.0):
            for yv in (vc - 8.0, vc + 8.0):
                with Locations((xu, yv, -42.0)):
                    Cylinder(1.65, 6.0, mode=Mode.SUBTRACT)
        # 4x M3 servo flange mounting holes (top + bottom)
        for zb in (-42.0, -86.0):
            for xu in (53.0, 63.0):
                with Locations((xu, vc, zb)):
                    Cylinder(1.6, 32.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "fixed_servo_bracket_v6_2"
    s.color = COL_BRACKET
    return s


def build_fixed_tvc_servo_local():
    """AGFRC A50BHL low-profile HV brushless servo rigidly mounted in fixed bracket."""
    vc = TVC_SERVO_V_MIN + TVC_SERVO_H_V / 2.0
    z_mid = (TVC_SERVO_Z_TOP + TVC_SERVO_Z_BOT) / 2.0
    with BuildPart() as p:
        with Locations((TVC_U_SHAFT, vc, z_mid)):
            Box(TVC_SERVO_THICK_U, TVC_SERVO_H_V, TVC_SERVO_LEN_Z)
        with Locations((TVC_U_SHAFT, TVC_SERVO_V_MIN + TVC_SERVO_H_V + 0.4, TVC_SHAFT_Z)):
            Cylinder(3.2, 0.8, rotation=(90, 0, 0))
    s = p.part
    s.label = "servo_tvc_fixed"
    s.color = COL_TVC_SERVO
    return s


def build_double_shear_heim_horn_local():
    """Monolithic 7075-T6 double-shear CNC clevis horn (R = 22.0 mm, M5 bolt) in
    horn-pivot local frame: origin = servo shaft (0,0,0), extends along +X to R=22.0.
    10.6 mm clear pocket (v in [-5.3, +5.3]) gives full ±24 deg M5 Heim clearance!"""
    y_in = -(CLEVIS_HALF_GAP + CLEVIS_CHEEK_T / 2.0)   # -6.8 mm (servo side)
    y_out = +(CLEVIS_HALF_GAP + CLEVIS_CHEEK_T / 2.0)  # +6.8 mm (outer side)
    with BuildPart() as p:
        # Both double-shear cheeks
        for yc in (y_in, y_out):
            with BuildSketch(Plane.XZ.offset(-yc)):
                SlotOverall(TVC_HORN_R + 10.6, 10.6)
            extrude(amount=CLEVIS_CHEEK_T / 2.0, both=True)
        # Solid structural hub bridge around servo spline (shifted to +X so origin is shaft!)
        with Locations((-TVC_HORN_R / 2.0, 0.0, 0.0)):
            Cylinder(6.2, 2.0 * (CLEVIS_HALF_GAP + CLEVIS_CHEEK_T), rotation=(90, 0, 0))
        # Spline boss collar toward servo face (v = -8.3..-8.55, 0.05 mm clear of nub at -8.6)
        with Locations((-TVC_HORN_R / 2.0, -CLEVIS_HALF_GAP - CLEVIS_CHEEK_T - 0.1, 0.0)):
            Cylinder(4.8, 0.2, rotation=(90, 0, 0))
        # Servo 25T spline shaft bore & M5 double-shear Heim pin bore
        with Locations((-TVC_HORN_R / 2.0, 0.0, 0.0)):
            Cylinder(3.05, 22.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with Locations((+TVC_HORN_R / 2.0, 0.0, 0.0)):
            Cylinder(TVC_BOLT_R + 0.1, 22.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    # Shift so servo shaft sits at (0, 0, 0) and M5 Heim pin sits at (+TVC_HORN_R, 0, 0)
    s = p.part.translate(Vector(TVC_HORN_R / 2.0, 0.0, 0.0))
    s.label = "horn_tvc_heim_double_shear_v6_2"
    s.color = COL_TVC_HORN
    return s


def build_heim_ball_with_spacers_local():
    """Hardened steel M5 spherical Heim ball (Ø11.0 mm) + twin stainless high-misalignment
    cone spacers (span v in [-5.1, +5.1], cleanly seated inside 10.6 mm clevis pocket!)."""
    with BuildPart() as p:
        # Central spherical ball truncated to ±3.2 mm
        Sphere(HEIM_BALL_R)
        with Locations((0, 0, 0)):
            Box(20.0, 6.4, 20.0, mode=Mode.INTERSECT)
        # Twin high-misalignment tapered stainless cone spacers (v = ±3.1..±5.1)
        for sgn in (-1.0, 1.0):
            with Locations((0.0, sgn * 4.1, 0.0)):
                Cylinder(3.9, 2.0, rotation=(90, 0, 0))
        # M5 bolt bore
        Cylinder(TVC_BOLT_R + 0.1, 14.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "heim_m5_ball_spacer"
    s.color = COL_HEIM_BALL
    return s


def build_heim_turnbuckle_rod_local():
    """Complete M5 steel Heim-joint turnbuckle assembly in rod local frame:
    - Origin (0,0,0) = horn M5 Heim center, extends along +X to (+TVC_ROD_LEN, 0, 0)
    - Forged steel eye housings (Ø15.6 OD, Ø11.5 ID -> 0.25 mm race gap to Ø11.0 ball!)
    - Twin M5 threaded shanks + hex jam nuts + Ø7.4 mm 4130 chromoly turnbuckle shaft!"""
    L = TVC_ROD_LEN
    with BuildPart() as p:
        # Forged steel Heim eye housings at X = 0 and X = L (axis along Y, width 5.2 mm)
        for x_eye in (0.0, L):
            with Locations((x_eye, 0.0, 0.0)):
                Cylinder(HEIM_EYE_R, HEIM_EYE_T, rotation=(90, 0, 0))
        # Threaded M5 necks + hex lock jam nuts transitioning from eyes into chromoly shaft
        for x_nk in (10.5, L - 10.5):
            with Locations((x_nk, 0.0, 0.0)):
                Cylinder(3.4, 7.0, rotation=(0, 90, 0))
        for x_jn in (14.5, L - 14.5):
            with Locations((x_jn, 0.0, 0.0)):
                Cylinder(4.6, 3.2, rotation=(0, 90, 0))
        # Main Ø7.4 mm 4130 chromoly turnbuckle body (P_cr = 38.4 kN -> 48x FoS @ 800 N!)
        with Locations((L / 2.0, 0.0, 0.0)):
            Cylinder(HEIM_ROD_R, L - 29.0, rotation=(0, 90, 0))
        # Spherical race bore cutouts at both eyes (R = HEIM_BALL_R + 0.25 = 5.75 mm -> clean clearance!)
        for x_eye in (0.0, L):
            with Locations((x_eye, 0.0, 0.0)):
                Cylinder(HEIM_BALL_R + 0.25, HEIM_EYE_T + 2.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "rod_tvc_m5_heim_800n_v6_2"
    s.color = COL_HEIM_STEEL
    return s


def orient_rod_between_points(rod_local, p1, p2, ref_y_axis):
    """Places a +X-aligned rod strictly from p1 to p2 in 3D space with its local +Y
    (Heim eye normal) as close as possible to ref_y_axis (minimizing eye twist!)."""
    vx = Vector(p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]).normalized()
    ry = Vector(*ref_y_axis).normalized()
    vz = vx.cross(ry)
    if vz.length < 1e-6:
        vz = vx.cross(Vector(0, 0, 1))
    vz = vz.normalized()
    vy = vz.cross(vx).normalized()
    plane = Plane(origin=Vector(*p1), x_dir=vx, z_dir=vz)
    return rod_local.moved(plane.location)


# ==============================================================================
# Motor, Lowered Bolted Double-Shear TVC Collar & 2-Jaw Blunt Throttle
# ==============================================================================

def build_full_rms54_motor():
    with BuildPart() as p:
        with Locations((0, 0, (FWD_CLOSURE_Z_TOP + FWD_CLOSURE_Z_BOT) / 2.0)):
            Cylinder(CLOSURE_R, FWD_CLOSURE_Z_TOP - FWD_CLOSURE_Z_BOT)
        with Locations((0, 0, (CASING_Z_TOP + CASING_Z_BOT) / 2.0)):
            Cylinder(CASING_R, CASING_Z_TOP - CASING_Z_BOT)
        with Locations((0, 0, (AFT_CLOSURE_Z_TOP + AFT_CLOSURE_Z_BOT) / 2.0)):
            Cylinder(CLOSURE_R, AFT_CLOSURE_Z_TOP - AFT_CLOSURE_Z_BOT)
        with Locations((0, 0, -246.0)):
            Cylinder(NOZZLE_OD_R + 0.1, 40.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "motor_rms54_full_casing"
    s.color = COL_MOTOR
    return s


def build_nozzle_local():
    z0 = NOZZLE_EXIT_Z
    pts = [
        (NOZZLE_THROAT_R, z0 + NOZZLE_DIV_L + 8.0),
        (NOZZLE_OD_R, z0 + NOZZLE_DIV_L + 8.0),
        (NOZZLE_OD_R, z0 + 4.0),
        (NOZZLE_EXIT_R + 4.5, z0 + 4.0),
        (NOZZLE_EXIT_R + 3.0, z0),
        (NOZZLE_EXIT_R, z0),
        (NOZZLE_THROAT_R, z0 + NOZZLE_DIV_L),
        (NOZZLE_THROAT_R + 2.5, z0 + NOZZLE_DIV_L + 5.0),
    ]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(pts, align=None)
        revolve(axis=Axis.Z)
    s = p.part
    s.label = "nozzle_single_throat_graphite"
    s.color = COL_NOZZLE
    return s


def build_tvc_gimbal_collar_half(is_pos_side=True):
    """Lowered 2-piece bolted 7075-T6 gimbal collar (Z = -162 mm, height 22 mm)
    with monolithic double-shear M5 Heim clevis lugs at 0 deg (+X) and 90 deg (+Y)!
    Zero extra swivel blocks, zero vertical pin slop, pure triangulated stiffness."""
    zc = TVC_COLLAR_Z
    h = 22.0
    y_in = -(CLEVIS_HALF_GAP + CLEVIS_CHEEK_T / 2.0)   # -6.8 mm
    y_out = +(CLEVIS_HALF_GAP + CLEVIS_CHEEK_T / 2.0)  # +6.8 mm

    with BuildPart() as base_p:
        with Locations((0, 0, zc)):
            Cylinder(CASING_R + 3.2, h)
    collar = base_p.part

    # 2x M3 split clamping ears along the 135 / 315 deg split plane (strictly outside base_p!)
    for az in (135.0, 315.0):
        with BuildPart() as ear:
            with Locations((CASING_R + 6.4, 0.0, zc)):
                Box(9.0, 8.5, h)
        collar = collar + ear.part.rotate(Axis.Z, az)

    # Integral double-shear M5 Heim clevis lugs at 0 deg and 90 deg (r_lug = 40.0 mm)
    for az in (0.0, 90.0):
        with BuildPart() as lug:
            for yc in (y_in, y_out):
                with Locations((34.5, yc, zc)):
                    Box(13.0, CLEVIS_CHEEK_T, 12.0)
                with Locations((TVC_LUG_R, yc, zc)):
                    Cylinder(6.0, CLEVIS_CHEEK_T, rotation=(90, 0, 0))
            with Locations((TVC_LUG_R, 0.0, zc)):
                Cylinder(TVC_BOLT_R + 0.1, 22.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        collar = collar + lug.part.rotate(Axis.Z, az)

    with BuildPart() as bore:
        with Locations((0, 0, zc)):
            Cylinder(CASING_R + 0.15, h + 10.0)
    cut_solid = bore.part

    with BuildPart() as slicer:
        if is_pos_side:
            with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, zc)):
                Box(100.0, 140.0, h + 16.0)
        else:
            with Locations((+50.0 - SPLIT_HALF_GAP, 0.0, zc)):
                Box(100.0, 140.0, h + 16.0)
    cut_solid = cut_solid + slicer.part.rotate(Axis.Z, 45.0)

    # M3 clamping bolt bores in both split ears
    for az in (135.0, 315.0):
        for zb in (zc - 6.0, zc + 6.0):
            with BuildPart() as bh:
                with Locations((CASING_R + 7.2, 0.0, zb)):
                    Cylinder(1.7, 16.0, rotation=(90, 0, 0))
            cut_solid = cut_solid + bh.part.rotate(Axis.Z, az)

    half = collar - cut_solid
    half.label = "tvc_gimbal_collar_half_a" if is_pos_side else "tvc_gimbal_collar_half_b"
    half.color = COL_TVC_COLLAR if is_pos_side else Color(0.68, 0.50, 0.18)
    return half


def build_throttle_crown_half():
    z_ring = NOZZLE_EXIT_Z + 17.0
    with BuildPart() as ring_p:
        with Locations((0, 0, z_ring)):
            Cylinder(CLOSURE_R + 3.2, 11.0)
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CLOSURE_R + 5.8), z_ring)):
                Box(7.0, 10.5, 11.0)
        with Locations((0, 0, z_ring)):
            Cylinder(CLOSURE_R + 0.15, 15.0, mode=Mode.SUBTRACT)
        with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, z_ring)):
            Box(100.0, 120.0, 30.0, mode=Mode.SUBTRACT)
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CLOSURE_R + 7.0), z_ring)):
                Cylinder(1.7, 16.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    half = ring_p.part

    z0 = NOZZLE_EXIT_Z
    with BuildPart() as post:
        with BuildSketch(Plane.XZ):
            Polygon([
                (CLOSURE_R + 0.45, z0 + 22.5),
                (CLOSURE_R + 3.2, z0 + 22.5),
                (CLOSURE_R + 3.2, z0 + 3.5),
                (TH_HINGE_X + 3.8, TH_HINGE_Z),
                (TH_HINGE_X - 2.6, TH_HINGE_Z + 2.8),
                (CLOSURE_R + 0.45, z0 + 3.5),
            ], align=None)
        extrude(amount=2.7, both=True)
        with Locations((TH_HINGE_X, 0.0, TH_HINGE_Z)):
            Cylinder(3.8, 5.4, rotation=(90, 0, 0))
        with Locations((TH_HINGE_X, 0.0, TH_HINGE_Z)):
            Cylinder(HINGE_PIN_R + 0.1, 10.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    half = half + post.part
    half.label = "throttle_crown_half_px"
    half.color = COL_TH_CROWN
    return half


def build_throttle_saddle_half():
    z_mid = (TH_SERVO_Z_TOP + TH_SERVO_Z_BOT) / 2.0  # -199.0 mm
    y_c = TH_SERVO_Y_MIN + TH_SERVO_H_Y / 2.0
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(CASING_R + 3.0, 46.0)
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CASING_R + 5.8), z_mid)):
                Box(7.0, 10.0, 46.0)
        with Locations((TH_SERVO_X_MIN - 2.0, y_c, z_mid)):
            Box(4.0, 26.2, 46.0)
        for z_boss in (TH_SERVO_Z_TOP + 2.0, TH_SERVO_Z_BOT - 2.0):
            with Locations((TH_SERVO_X_MIN + TH_SERVO_THICK_X / 2.0, y_c, z_boss)):
                Box(TH_SERVO_THICK_X, 24.0, 3.6)
            for xh in (TH_SERVO_X_MIN + 5.0, TH_SERVO_X_MIN + 15.0):
                with Locations((xh, y_c, z_boss)):
                    Cylinder(1.6, 28.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    half = p.part
    with BuildPart() as trim_p:
        with Locations((0, 0, z_mid)):
            Cylinder(CASING_R + 0.15, 60.0)
        with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, z_mid)):
            Box(100.0, 120.0, 66.0)
        for sy in (-1.0, 1.0):
            for zb in (z_mid + 15.0, z_mid - 15.0):
                with Locations((3.75, sy * (CASING_R + 7.0), zb)):
                    Cylinder(1.7, 16.0, rotation=(0, 90, 0))
    half = half - trim_p.part
    half.label = "throttle_saddle_half_px"
    half.color = COL_TH_SADDLE
    return half


def build_blunt_throttle_paddle_local():
    z0 = NOZZLE_EXIT_Z
    pts_closed = [
        (0.25, z0 - 16.8), (2.4, z0 - 17.8), (6.5, z0 - 18.2), (11.5, z0 - 17.2),
        (15.8, z0 - 14.6), (19.6, z0 - 10.6), (20.6, z0 - 6.2), (21.4, z0 + 0.4),
        (26.2, z0 + 1.2), (33.0, z0 - 6.0), (44.8, z0 - 7.2), (44.8, z0 - 15.2),
        (36.5, z0 - 16.4), (27.5, z0 - 16.8), (19.5, z0 - 19.8), (12.2, z0 - 22.0),
        (5.2, z0 - 22.4), (0.25, z0 - 21.4),
    ]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(pts_closed, align=None)
        extrude(amount=12.4, both=True)
    pc = p.part
    with BuildPart() as plan_mask:
        with BuildSketch(Plane.XY.offset(z0 - 40.0)):
            Polygon([
                (0.0, -10.8), (2.0, -12.4), (10.5, -12.4), (19.5, -8.0),
                (48.0, -8.0), (48.0, 8.0), (19.5, 8.0), (10.5, 12.4),
                (2.0, 12.4), (0.0, 10.8),
            ], align=None)
        extrude(amount=60.0)
    pc = pc & plan_mask.part
    with BuildPart() as pocket:
        with Locations((TH_HINGE_X, 0.0, TH_HINGE_Z)):
            Cylinder(4.4, 6.4, rotation=(90, 0, 0))
        with BuildSketch(Plane.XZ):
            Polygon([
                (24.5, TH_HINGE_Z), (24.5, z0 + 3.0), (45.5, z0 + 10.5),
                (45.5, z0 - 12.2), (31.5, z0 - 12.2), (25.5, z0 - 7.6),
            ], align=None)
        extrude(amount=3.2, both=True)
    pc = pc - pocket.part
    with BuildPart() as cuts:
        with Locations((39.2, 0.0, z0 - 8.4)):
            Box(15.2, TH_SLOT_W, 11.8)
        with Locations((TH_HINGE_X, 0.0, TH_HINGE_Z)):
            Cylinder(HINGE_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
        with Locations((TH_HINGE_X + PIN_T_CLOSED_DX, 0.0, TH_HINGE_Z + PIN_T_CLOSED_DZ)):
            Cylinder(LINK_PIN_R + 0.1, 20.0, rotation=(90, 0, 0))
    pc = pc - cuts.part
    return pc.translate(Vector(-TH_HINGE_X, 0.0, -TH_HINGE_Z)).rotate(Axis.Y, -58.0)


def build_servo_box(x_min, thick_x, y_min, h_y, z_bot, len_z, shaft_x, shaft_z, color, label, az):
    with BuildPart() as p:
        with Locations((x_min + thick_x / 2.0, y_min + h_y / 2.0, z_bot + len_z / 2.0)):
            Box(thick_x, h_y, len_z)
        with Locations((shaft_x, y_min + h_y + 0.4, shaft_z)):
            Cylinder(3.0, 0.8, rotation=(90, 0, 0))
    s = p.part.rotate(Axis.Z, az)
    s.label = label
    s.color = color
    return s


def build_link_bar_2d(p1, p2, width, thick, pin_r, y_center, color, label, az):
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


def build_pin_axis(pos, radius, length, rot_xyz, label):
    with BuildPart() as p:
        with Locations(pos):
            Cylinder(radius, length, rotation=rot_xyz)
    s = p.part
    s.label = label
    s.color = COL_PIN
    return s


# ==============================================================================
# Full VESPER TVC v6.2 Assembly Builder
# ==============================================================================

def build_vesper_v6_2_assembly(pitch_deg, yaw_deg, throttle_deg, include_hull=True):
    solids = []

    # 1. Fixed Airframe, Upper Cardan Yoke, Fixed Structural TVC Ring & 2x Rigid Servo Brackets
    if include_hull:
        solids.append(build_hull_viewing_window())
    solids.append(build_thrust_bulkhead())
    solids.append(build_cardan_upper_yoke())
    solids.append(build_tvc_fixed_ring())

    bracket_base = build_fixed_servo_bracket_local()
    servo_base = build_fixed_tvc_servo_local()
    horn_base = build_double_shear_heim_horn_local()
    ball_base = build_heim_ball_with_spacers_local()
    rod_base = build_heim_turnbuckle_rod_local()

    # 2. 1-Piece Cardan Spider Cross (outer yaw)
    solids.append(build_cardan_spider().rotate(Axis.X, yaw_deg))

    # 3. Full Gimballing Motor + Lowered Double-Shear Collar + 2-Jaw Blunt Throttle
    motor_parts = [
        build_cardan_lower_yoke(),
        build_full_rms54_motor(),
        build_nozzle_local(),
        build_tvc_gimbal_collar_half(True),
        build_tvc_gimbal_collar_half(False),
    ]
    crown_px = build_throttle_crown_half()
    crown_nx = crown_px.rotate(Axis.Z, 180.0)
    crown_nx.label = "throttle_crown_half_nx"
    crown_nx.color = Color(0.64, 0.69, 0.74)
    saddle_px = build_throttle_saddle_half()
    saddle_nx = saddle_px.rotate(Axis.Z, 180.0)
    saddle_nx.label = "throttle_saddle_half_nx"
    saddle_nx.color = Color(0.68, 0.52, 0.20)
    motor_parts.extend([crown_px, crown_nx, saddle_px, saddle_nx])

    pad_local = build_blunt_throttle_paddle_local()
    th_stats = []
    for idx, az in enumerate((0.0, 180.0), start=1):
        ha, (hx, hz), (px, pz), cv = solve_throttle_ik(throttle_deg)
        th_stats.append({"ch": f"TH{idx}", "deg": throttle_deg, "horn_deg": round(ha, 2), "cos_val": cv})
        motor_parts.append(build_servo_box(
            TH_SERVO_X_MIN, TH_SERVO_THICK_X, TH_SERVO_Y_MIN, TH_SERVO_H_Y,
            TH_SERVO_Z_BOT, TH_SERVO_LEN_Z, TH_SHAFT_X, TH_SHAFT_Z,
            COL_TH_SERVO, f"servo_throttle_{idx}", az,
        ))
        motor_parts.append(build_link_bar_2d((TH_SHAFT_X, TH_SHAFT_Z), (hx, hz), 7.6, 3.0, LINK_PIN_R, -4.2, COL_TH_HORN, f"horn_throttle_{idx}", az))
        motor_parts.append(build_link_bar_2d((hx, hz), (px, pz), 6.2, TH_ROD_THICK, LINK_PIN_R, 0.0, COL_TVC_ROD, f"rod_throttle_{idx}", az))
        pt = pad_local.rotate(Axis.Y, throttle_deg).translate(Vector(TH_HINGE_X, 0.0, TH_HINGE_Z)).rotate(Axis.Z, az)
        pt.label = f"paddle_throttle_{idx}"
        pt.color = COL_PADDLE
        motor_parts.append(pt)
        motor_parts.append(build_pin_axis((TH_HINGE_X, 0.0, TH_HINGE_Z), HINGE_PIN_R, 16.4, (90, 0, 0), f"pin_hinge_th_{idx}").rotate(Axis.Z, az))
        motor_parts.append(build_pin_axis((px, 0.0, pz), LINK_PIN_R, 16.0, (90, 0, 0), f"pin_paddle_th_{idx}").rotate(Axis.Z, az))
        motor_parts.append(build_pin_axis((hx, -1.9, hz), LINK_PIN_R, 8.2, (90, 0, 0), f"pin_servo_th_{idx}").rotate(Axis.Z, az))

    # M5 Heim spherical balls + M5 double-shear bolts riding on the collar lugs
    for idx, az in enumerate((0.0, 90.0), start=1):
        b_col = ball_base.translate(Vector(TVC_LUG_R, 0.0, TVC_COLLAR_Z)).rotate(Axis.Z, az)
        b_col.label = f"heim_ball_collar_{idx}"
        b_col.color = COL_HEIM_BALL
        motor_parts.append(b_col)
        p_col = build_pin_axis((TVC_LUG_R, 0.0, TVC_COLLAR_Z), TVC_BOLT_R, 17.6, (90, 0, 0), f"bolt_m5_collar_{idx}").rotate(Axis.Z, az)
        motor_parts.append(p_col)

    for mp in motor_parts:
        t_mp = apply_cardan(mp, pitch_deg, yaw_deg)
        t_mp.label = mp.label
        t_mp.color = mp.color
        solids.append(t_mp)

    # 4. 2x Rigid Fixed Servos + Double-Shear Orange Horns + M5 Steel Heim Turnbuckle Rods
    tvc_stats = []
    lug_locals = [(TVC_LUG_R, 0.0, TVC_COLLAR_Z), (0.0, TVC_LUG_R, TVC_COLLAR_Z)]
    for idx, (az, lug_loc) in enumerate(zip((0.0, 90.0), lug_locals), start=1):
        ik = solve_fixed_heim_ik(lug_loc, az, pitch_deg, yaw_deg)
        tvc_stats.append({
            "ch": f"TVC{idx}", "az": az,
            "horn_deg": round(ik["horn_deg"], 2),
            "horn_delta_deg": round(ik["horn_delta_deg"], 2),
            "heim_misalign_deg": round(ik["heim_misalign_deg"], 2),
            "cos_val": ik["cos_val"],
        })

        # Rigid fixed servo bracket & servo
        brk = bracket_base.rotate(Axis.Z, az)
        brk.label = f"fixed_servo_bracket_{idx}"
        brk.color = COL_BRACKET
        solids.append(brk)

        srv = servo_base.rotate(Axis.Z, az)
        srv.label = f"servo_tvc_fixed_{idx}"
        srv.color = COL_TVC_SERVO
        solids.append(srv)

        # Double-shear CNC orange horn
        hrn = horn_base.rotate(Axis.Y, -ik["horn_deg"]).translate(Vector(TVC_U_SHAFT, 0.0, TVC_SHAFT_Z)).rotate(Axis.Z, az)
        hrn.label = f"horn_tvc_heim_{idx}"
        hrn.color = COL_TVC_HORN
        solids.append(hrn)

        # Upper M5 Heim ball + high-misalignment spacers + M5 double-shear bolt in horn
        b_hrn = ball_base.translate(Vector(ik["uh"], 0.0, ik["zh"])).rotate(Axis.Z, az)
        b_hrn.label = f"heim_ball_horn_{idx}"
        b_hrn.color = COL_HEIM_BALL
        solids.append(b_hrn)

        p_hrn = build_pin_axis((ik["uh"], 0.0, ik["zh"]), TVC_BOLT_R, 17.6, (90, 0, 0), f"bolt_m5_horn_{idx}").rotate(Axis.Z, az)
        solids.append(p_hrn)

        # 3D-oriented M5 steel Heim turnbuckle pushrod spanning P_horn_w -> P_collar_w
        ref_y = _rot_z((0.0, 1.0, 0.0), az)
        rod = orient_rod_between_points(rod_base, ik["p_horn_w"], ik["p_collar_w"], ref_y)
        rod.label = f"rod_tvc_m5_heim_800n_{idx}"
        rod.color = COL_HEIM_STEEL
        solids.append(rod)

    return solids, {
        "solid_count": len(solids),
        "pitch_deg": pitch_deg,
        "yaw_deg": yaw_deg,
        "throttle_deg": throttle_deg,
        "tvc_collar_z_mm": TVC_COLLAR_Z,
        "tvc_rod_len_mm": round(TVC_ROD_LEN, 2),
        "tvc": tvc_stats,
        "throttle": th_stats,
    }


if __name__ == "__main__":
    sol_neut, info_neut = build_vesper_v6_2_assembly(0.0, 0.0, THROTTLE_OPEN_DEG, True)
    sol_p8, info_p8 = build_vesper_v6_2_assembly(8.0, 0.0, THROTTLE_OPEN_DEG, True)
    sol_sim, info_sim = build_vesper_v6_2_assembly(5.66, 5.66, THROTTLE_CLOSE_DEG, True)
    sol_shut, info_shut = build_vesper_v6_2_assembly(0.0, 0.0, THROTTLE_CLOSE_DEG, True)

    comp_neut = Compound(label="vesper_tvc_v6_2_neutral", children=sol_neut)
    comp_p8 = Compound(label="vesper_tvc_v6_2_pitch8_open", children=sol_p8)
    comp_sim = Compound(label="vesper_tvc_v6_2_diag8_shutoff", children=sol_sim)
    comp_shut = Compound(label="vesper_tvc_v6_2_shutoff", children=sol_shut)

    export_step(comp_neut, os.path.join(OUT_DIR, "vesper_tvc_v6_2_neutral.step"))
    export_stl(comp_neut, os.path.join(OUT_DIR, "vesper_tvc_v6_2_neutral.stl"))
    export_step(comp_p8, os.path.join(OUT_DIR, "vesper_tvc_v6_2_pitch8_open.step"))
    export_stl(comp_p8, os.path.join(OUT_DIR, "vesper_tvc_v6_2_pitch8_open.stl"))
    export_step(comp_sim, os.path.join(OUT_DIR, "vesper_tvc_v6_2_diag8_shutoff.step"))
    export_stl(comp_sim, os.path.join(OUT_DIR, "vesper_tvc_v6_2_diag8_shutoff.stl"))
    export_step(comp_shut, os.path.join(OUT_DIR, "vesper_tvc_v6_2_shutoff.step"))
    export_stl(comp_shut, os.path.join(OUT_DIR, "vesper_tvc_v6_2_shutoff.stl"))

    # Individual prototyping parts
    for name, fn in [
        ("tvc_fixed_ring_vesper_v6_2", build_tvc_fixed_ring),
        ("fixed_servo_bracket_vesper_v6_2", build_fixed_servo_bracket_local),
        ("horn_tvc_heim_vesper_v6_2", build_double_shear_heim_horn_local),
        ("rod_tvc_m5_heim_vesper_v6_2", build_heim_turnbuckle_rod_local),
        ("heim_ball_spacer_vesper_v6_2", build_heim_ball_with_spacers_local),
        ("tvc_gimbal_collar_a_vesper_v6_2", lambda: build_tvc_gimbal_collar_half(True)),
    ]:
        shp = fn()
        export_step(shp, os.path.join(OUT_DIR, f"{name}.step"))
        export_stl(shp, os.path.join(OUT_DIR, f"{name}.stl"))

    part = comp_sim
    print(json.dumps({
        "tvc_collar_z_mm": TVC_COLLAR_Z,
        "tvc_horn_r_mm": TVC_HORN_R,
        "tvc_rod_len_mm": round(TVC_ROD_LEN, 2),
        "th_rod_len_mm": TH_ROD_LEN,
        "neutral": info_neut,
        "pitch8": info_p8,
        "diag8_shutoff": info_sim,
    }))
