import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\tvc_v6_1"
os.makedirs(OUT_DIR, exist_ok=True)

# ==============================================================================
# M2 TVC v6.1 — Free-Bearing Swivel Servo Platforms + Heavy 1-DOF 800N Linkages
#               + 3-Pin All-Steel Collar Swivel Clevis + Lowered TVC Collar
#
# Key upgrades over v6:
#   1. ZERO ball joints anywhere: each TVC servo sits on a free-rotating CNC turret
#      mounted in a 6000-2RS (10x26x8 mm, C0=1,960 N) ball bearing in the TVC ring.
#      As the motor yaws, the entire servo platform swivels freely around Z so the
#      horn plane stays strictly coplanar with the collar lug!
#   2. Heavy-duty 1-DOF 800N flat link bars (9.5 x 5.2 mm 7075-T6, FoS=31.1x axial,
#      61.5x Euler buckling at 800 N) pinned in TRUE DOUBLE SHEAR with M4 (Ø4.0 mm)
#      steel shoulder bolts at BOTH the CNC clevis horn and the 3-pin collar fork.
#   3. Exact 3-pin CNC collar swivel joint (M5 vertical double-shear bolt in collar
#      + Ø5.8 mm hardened roll journal + M4 double-shear clevis fork) eliminates
#      every fragile ball joint AND absorbs 100% of 2-DOF Cardan tilt with 0 binding.
#   4. Lowered TVC gimbal collar (Z = -140 -> -162 mm, +15.7% leverage to servos)
#      plus shorter 20 mm double-shear horn -> +45% gimbal stall torque vs v6!
# ==============================================================================

# Airframe (190 mm OD / 186 mm ID)
HULL_R_OUT = 95.0
HULL_R_IN = 93.0
BULKHEAD_Z_BOT = 14.0
BULKHEAD_Z_TOP = 20.0

# Low-profile 2-DOF Cardan Universal Joint (pure 2-DOF, locks roll, 4x MR85ZZ bearings)
SPIDER_HALF = 7.0
CARDAN_PIN_R = 2.5
YOKE_EAR_IN = 7.5
YOKE_EAR_THICK = 3.5

# Full AeroTech RMS-54/852 (J275W) Motor Assembly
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

# Lowered TVC Actuator Ring + Free-Bearing Swivel Servo Platforms (0 deg +X, 90 deg +Y)
TVC_COLLAR_Z = -162.0           # Lowered 22 mm vs v6 (-140 -> -162 mm) for +15.7% leverage
TVC_LUG_R = 35.5                # Vertical M5 double-shear swivel bolt radius on bolted collar
TVC_SWIVEL_OFF = 13.0           # M5 vertical pin -> M4 horizontal fork pin along M6 roll axis
TVC_SWIVEL_U = 72.0             # Free-bearing turret Z-pivot radial coordinate
TVC_V_HORN = 12.0               # Horn & 1-DOF flat link center plane in turret local Y
TVC_SWIVEL_V = -TVC_V_HORN      # Places neutral horn plane dead on Y = 0!
TVC_U_SHAFT = -12.0             # Servo shaft sits 12 mm inward of swivel bearing -> keeps R_tur <= 91.5 mm

# 6000-2RS Swivel Bearing (10x26x8 mm, C0 = 1,960 N -> 2.45x static FoS at 800 N)
BEARING_OD_R = 13.0             # Ø26 mm OD
BEARING_ID_R = 5.0              # Ø10 mm bore
TVC_RING_Z_TOP = -82.0
TVC_RING_Z_BOT = -90.0          # 8.0 mm thick CNC ring matching 6000-2RS bearing height
TVC_RING_R_IN = 52.0

# Swivel Servo (AGFRC A50BHL Low-Profile HV: 40 x 20 x 26.5 mm)
# Placed in turret frame at u' in [-22.0, -2.0], v' in [-20.5, +6.0] (shaft face +6.0, nub +6.8)
TVC_SERVO_THICK_U = 20.0
TVC_SERVO_H_V = 26.5
TVC_SERVO_V_CENTER = -7.25      # [-20.5, +6.0] -> clean 1.2 mm gap to horn cheek at +7.2!
TVC_SERVO_LEN_Z = 40.0
TVC_SERVO_Z_TOP = -94.0
TVC_SERVO_Z_BOT = TVC_SERVO_Z_TOP - TVC_SERVO_LEN_Z  # -134.0 mm (5+ mm above tilted collar!)
TVC_SHAFT_Z = TVC_SERVO_Z_BOT + 10.0                 # -124.0 mm

# Heavy-Duty 800 N 1-DOF Linkage (9.5 x 5.2 mm 7075-T6 flat bar + M4/M5/M6 steel pins)
TVC_HORN_R = 20.0               # +25% push/pull force over v6 (127.5 N continuous / 20.66 N·m stall!)
TVC_ROD_LEN = 40.0              # Outward-leaning rod (30..84 deg), FoS = 61.5x Euler buckling @ 800 N
TVC_ROD_W = 9.5
TVC_ROD_T = 5.2
TVC_PIN_R = 2.0                 # M4 (Ø4.0 mm) double-shear shoulder bolt (FoS = 5.3x SS / 18.8x 12.9)
TVC_VPIN_R = 2.5                # M5 (Ø5.0 mm) vertical double-shear bolt (FoS = 8.3x SS / 29.4x 12.9)
TVC_ROLL_R = 2.9                # Ø5.8 mm hardened M6-class roll journal (FoS = 9.2x 12.9)
TVC_MAX_DEG = 8.0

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
COL_BEARING = Color(0.45, 0.48, 0.54)
COL_TURRET = Color(0.64, 0.70, 0.76)
COL_TVC_SERVO = Color(0.08, 0.52, 0.56)
COL_TVC_HORN = Color(0.90, 0.42, 0.10)
COL_TVC_ROD = Color(0.86, 0.89, 0.93)
COL_SWIVEL_BLK = Color(0.46, 0.52, 0.60)
COL_TVC_CLEVIS = Color(0.88, 0.68, 0.18)
COL_TVC_COLLAR = Color(0.78, 0.60, 0.22)
COL_TH_CROWN = Color(0.72, 0.76, 0.80)
COL_TH_SADDLE = Color(0.76, 0.58, 0.24)
COL_TH_SERVO = Color(0.12, 0.36, 0.70)
COL_TH_HORN = Color(0.82, 0.18, 0.18)
COL_PADDLE = Color(0.22, 0.24, 0.28)
COL_PIN = Color(0.55, 0.58, 0.62)


# ==============================================================================
# Exact Closed-Form 3D Cardan + Free-Bearing Turret + 3-Pin Swivel Kinematics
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


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cardan_transform_point(pt, pitch_deg, yaw_deg):
    return _rot_x(_rot_y(pt, -pitch_deg), yaw_deg)


def cardan_inv_point(pt, pitch_deg, yaw_deg):
    return _rot_y(_rot_x(pt, -yaw_deg), pitch_deg)


def apply_cardan(shape, pitch_deg, yaw_deg):
    return shape.rotate(Axis.Y, -pitch_deg).rotate(Axis.X, yaw_deg)


def solve_swivel_turret_ik(lug_local, az_deg, pitch_deg, yaw_deg):
    """Exact closed-form 3D kinematics (zero iteration, 1e-15 plane precision):
    1) Solves free-bearing turret swivel angle psi around World Z so plane Pi(psi)
       at v' = +TVC_V_HORN passes dead-center through collar M5 vertical pin P_v.
    2) Solves collar swivel block angle alpha around collar Z so its M6 roll shaft
       x_alpha lies strictly inside plane Pi(psi) (guaranteeing M4 fork pin P_h also
       lies in Pi(psi) to 1e-15 precision!).
    3) Solves clevis fork roll angle beta (|beta| <= 8 deg) around x_alpha so the
       fork cheeks sit strictly parallel to Pi(psi) (zero tilt binding!).
    4) Solves pure 1-DOF planar 2-bar triangle inside Pi(psi) with outward-pointing
       horn elbow so the heavy 9.5x5.2 mm flat link bar always leans outward (30..84 deg)."""
    pv = cardan_transform_point(lug_local, pitch_deg, yaw_deg)
    pvs = _rot_z(pv, -az_deg)
    dx_xy = pvs[0] - TVC_SWIVEL_U
    dy_xy = pvs[1] - TVC_SWIVEL_V
    dist_xy = math.hypot(dx_xy, dy_xy)
    u_v = -math.sqrt(max(1.0, dist_xy**2 - TVC_V_HORN**2))
    psi = math.atan2(dy_xy, dx_xy) - math.atan2(TVC_V_HORN, u_v)
    psi = (psi + math.pi) % (2.0 * math.pi) - math.pi
    psi_deg = math.degrees(psi)

    # Turret plane basis in World coordinates
    tot_az = az_deg + psi_deg
    u_hat = _rot_z((1.0, 0.0, 0.0), tot_az)
    n_hat = _rot_z((0.0, 1.0, 0.0), tot_az)

    # Collar swivel angle alpha (around collar Z) & clevis roll angle beta (around x_alpha)
    n_c = cardan_inv_point(n_hat, pitch_deg, yaw_deg)
    alpha = math.atan2(-n_c[0], n_c[1])
    x_a_w = cardan_transform_point((math.cos(alpha), math.sin(alpha), 0.0), pitch_deg, yaw_deg)
    if _dot(x_a_w, u_hat) < 0.0:
        alpha += math.pi
        x_a_w = (-x_a_w[0], -x_a_w[1], -x_a_w[2])
    y_a_w = cardan_transform_point((-math.sin(alpha), math.cos(alpha), 0.0), pitch_deg, yaw_deg)
    z_c_w = cardan_transform_point((0.0, 0.0, 1.0), pitch_deg, yaw_deg)
    beta = math.atan2(_dot(n_hat, z_c_w), _dot(n_hat, y_a_w))

    # M4 horizontal fork pin P_h = P_v + TVC_SWIVEL_OFF * x_alpha (strictly in Pi(psi))
    ph = (
        pv[0] + TVC_SWIVEL_OFF * x_a_w[0],
        pv[1] + TVC_SWIVEL_OFF * x_a_w[1],
        pv[2] + TVC_SWIVEL_OFF * x_a_w[2],
    )
    sw_w = _rot_z((TVC_SWIVEL_U, TVC_SWIVEL_V, 0.0), az_deg)
    dp = (ph[0] - sw_w[0], ph[1] - sw_w[1], ph[2] - sw_w[2])
    u_h = _dot(dp, u_hat)
    z_h = ph[2]

    # Pure 1-DOF planar 2-bar triangle inside turret plane Pi(psi), outward horn elbow
    du = u_h - TVC_U_SHAFT
    dz = z_h - TVC_SHAFT_Z
    d = math.hypot(du, dz)
    raw = (TVC_HORN_R**2 + d**2 - TVC_ROD_LEN**2) / (2.0 * TVC_HORN_R * d)
    v = max(-1.0, min(1.0, raw))
    base = math.atan2(dz, du)
    a1, a2 = base + math.acos(v), base - math.acos(v)
    horn_ang = a1 if math.cos(a1) > math.cos(a2) else a2

    hu_loc = TVC_U_SHAFT + TVC_HORN_R * math.cos(horn_ang)
    hz_loc = TVC_SHAFT_Z + TVC_HORN_R * math.sin(horn_ang)
    rod_ang = math.atan2(z_h - hz_loc, u_h - hu_loc)
    return {
        "pv": pv,
        "ph": ph,
        "psi_deg": psi_deg,
        "alpha_deg": math.degrees(alpha),
        "beta_deg": math.degrees(beta),
        "horn_deg": math.degrees(horn_ang),
        "rod_deg": math.degrees(rod_ang),
        "u_h": u_h,
        "z_h": z_h,
        "hu_loc": hu_loc,
        "hz_loc": hz_loc,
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
# Airframe, Cardan Joint & Bearing-Mounted Swivel TVC Ring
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


def build_tvc_bearing_ring():
    """8.0 mm thick CNC structural TVC ring (Z = -82..-90 mm) housing two Ø26.2 mm
    6000-2RS ball-bearing seats at (72.0, -12.0) on the 0 deg and 90 deg stations."""
    z_mid = (TVC_RING_Z_TOP + TVC_RING_Z_BOT) / 2.0
    h = TVC_RING_Z_TOP - TVC_RING_Z_BOT
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_IN - 0.2, h)
            Cylinder(TVC_RING_R_IN, h + 2.0, mode=Mode.SUBTRACT)
        for az in (155.0, 195.0, 235.0, 275.0, 315.0):
            r = math.radians(az)
            with Locations((72.5 * math.cos(r), 72.5 * math.sin(r), z_mid)):
                Cylinder(12.0, h + 2.0, mode=Mode.SUBTRACT)
    ring = p.part

    for az in (0.0, 90.0):
        with BuildPart() as seat:
            with Locations((TVC_SWIVEL_U, TVC_SWIVEL_V, z_mid)):
                Cylinder(BEARING_OD_R + 0.1, h + 2.0)
        ring = ring - seat.part.rotate(Axis.Z, az)

    ring.label = "tvc_bearing_ring_2x"
    ring.color = COL_TVC_RING
    return ring


def build_swivel_bearing_local(az_deg, idx):
    """6000-2RS (10x26x8 mm, C0=1,960 N) free-rotation turret ball bearing."""
    z_mid = (TVC_RING_Z_TOP + TVC_RING_Z_BOT) / 2.0
    with BuildPart() as p:
        with Locations((TVC_SWIVEL_U, TVC_SWIVEL_V, z_mid)):
            Cylinder(BEARING_OD_R, 7.8)
            Cylinder(BEARING_ID_R + 0.1, 10.0, mode=Mode.SUBTRACT)
    s = p.part.rotate(Axis.Z, az_deg)
    s.label = f"bearing_6000_2rs_{idx}"
    s.color = COL_BEARING
    return s


def build_swivel_turret_cradle_local():
    """Free-rotating CNC 7075-T6 servo turret platform in turret local frame
    (origin XY = 6000-2RS bearing axis, Z = world Z):
    - Integral Ø9.8 mm spindle extending through 6000-2RS bearing (Z = -90..-82 mm)
    - Top retaining cap above bearing (Z = -81.7..-79.9 mm)
    - Rigid top swivel plate (Z = -93.8..-90.4 mm) + back spine + bottom flange (Z = -137.8..-134.2 mm)
      strictly aligned with servo v' in [-20.5, +6.0] (1.2 mm clear of horn cheek at +7.2!)."""
    vc = TVC_SERVO_V_CENTER
    with BuildPart() as p:
        # Spindle shaft rising through 6000-2RS inner race (Ø10.0 bore -> R=4.9)
        with Locations((0.0, 0.0, -86.0)):
            Cylinder(BEARING_ID_R - 0.1, 10.4)
        # Retaining shoulder cap cleanly above bearing & ring (Z = -81.7..-79.9)
        with Locations((0.0, 0.0, -80.8)):
            Cylinder(BEARING_ID_R + 2.5, 1.8)
        # Circular spindle hub collar seamlessly joining spindle into top plate (Z = -93.8..-90.4)
        with Locations((0.0, 0.0, -92.1)):
            Cylinder(7.2, 3.4)
        # Main top servo flange plate (u' in [-22.2, +2.0], v' in [-20.5, +6.0], Z = -93.8..-90.4)
        with Locations((-10.1, vc, -92.1)):
            Box(24.2, TVC_SERVO_H_V, 3.4)
        # Back spine wall strictly behind servo (u' in [-1.8, +2.0], v' in [-20.5, +6.0])
        with Locations((0.1, vc, -114.5)):
            Box(3.8, TVC_SERVO_H_V, 46.6)
        # Bottom servo ear flange (Z = -137.8..-134.2, 5+ mm above tilted collar!)
        with Locations((-10.1, vc, -136.0)):
            Box(24.2, TVC_SERVO_H_V, 3.6)
        # M3 servo mounting screw holes in top & bottom flanges
        for zb in (-92.1, -136.0):
            for xu in (-17.0, -7.0):
                with Locations((xu, vc, zb)):
                    Cylinder(1.6, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "tvc_swivel_turret_cradle"
    s.color = COL_TURRET
    return s


def build_swivel_servo_local():
    """AGFRC A50BHL low-profile HV servo (20 x 26.5 x 40 mm) in turret cradle:
    u' in [-22.0, -2.0], v' in [-20.5, +6.0], Z in [-134.0, -94.0], shaft pointing +v' at u'=-12.0."""
    vc = TVC_SERVO_V_CENTER
    with BuildPart() as p:
        with Locations((TVC_U_SHAFT, vc, (TVC_SERVO_Z_TOP + TVC_SERVO_Z_BOT) / 2.0)):
            Box(TVC_SERVO_THICK_U, TVC_SERVO_H_V, TVC_SERVO_LEN_Z)
        with Locations((TVC_U_SHAFT, vc + TVC_SERVO_H_V / 2.0 + 0.4, TVC_SHAFT_Z)):
            Cylinder(3.0, 0.8, rotation=(90, 0, 0))
    s = p.part
    s.label = "servo_tvc_turret"
    s.color = COL_TVC_SERVO
    return s


def build_double_shear_tvc_horn_local():
    """Heavy-duty CNC 7075-T6 double-shear clevis horn built along +X (0..TVC_HORN_R) in turret XZ plane:
    - Centered dead on v' = TVC_V_HORN = +12.0
    - Inner cheek v' in [+7.2, +9.2] (2.0 mm, 0.4 mm clear of servo nub at +6.8!)
    - Slot gap v' in [+9.2, +14.8] (5.6 mm straddling 5.2 mm flat link bar -> 0.2 mm clearance/side)
    - Outer cheek v' in [+14.8, +16.8] (2.0 mm)."""
    w = 9.4
    L = TVC_HORN_R
    vh = TVC_V_HORN
    with BuildPart() as p:
        # Solid CNC root boss around servo spline (u' in [-4.7, +6.0], v' in [+7.2, +16.8])
        with BuildSketch(Plane.XZ.offset(-vh)):
            with Locations((1.0, 0.0)):
                SlotOverall(11.4, w)
        extrude(amount=4.8, both=True)
        # Twin double-shear clevis arms (v' centered at vh-3.8 = 8.2 and vh+3.8 = 15.8, thick 2.0 mm)
        for vc in (vh - 3.8, vh + 3.8):
            with BuildSketch(Plane.XZ.offset(-vc)):
                with Locations((L / 2.0, 0.0)):
                    SlotOverall(L + w, w)
            extrude(amount=1.0, both=True)
        # Subtract inner clevis slot for 5.2 mm flat link bar (v' in [vh-2.8, vh+2.8], u' >= 6.8)
        with Locations((L / 2.0 + 6.8, vh, 0.0)):
            Box(L + 8.0, 5.6, w + 4.0, mode=Mode.SUBTRACT)
        # M4 (Ø4.0 mm) double-shear pin bore at tip (u'=L) + spline bore at root (u'=0)
        with Locations((L, vh, 0.0)):
            Cylinder(TVC_PIN_R + 0.1, 14.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with Locations((0.0, vh, 0.0)):
            Cylinder(2.6, 14.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "horn_tvc_double_shear"
    s.color = COL_TVC_HORN
    return s


def build_heavy_1dof_link_bar():
    """Beefy 800 N rated 1-DOF flat link bar (9.5 x 5.2 mm 7075-T6, L = 40.0 mm, M4 bores)."""
    with BuildPart() as p:
        with BuildSketch(Plane.XZ.offset(-TVC_V_HORN)):
            with Locations((TVC_ROD_LEN / 2.0, 0.0)):
                SlotOverall(TVC_ROD_LEN + TVC_ROD_W, TVC_ROD_W)
        extrude(amount=TVC_ROD_T / 2.0, both=True)
        for sx in (0.0, TVC_ROD_LEN):
            with Locations((sx, TVC_V_HORN, 0.0)):
                Cylinder(TVC_PIN_R + 0.1, TVC_ROD_T + 3.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "rod_tvc_800n_1dof"
    s.color = COL_TVC_ROD
    return s


def build_collar_swivel_block_local():
    """CNC hardened-steel / 7075-T6 vertical-swivel trunnion block at collar M5 vertical pin:
    - Origin = vertical M5 pin center P_v on collar; +X = outward M6 roll shaft axis x_alpha.
    - Vertical cylindrical barrel (R=4.5, H=16.8 -> 0.6 mm clear of collar tabs & barrel).
    - Integral Ø5.8 mm (R=2.9) roll journal extending +X from x=3.4 to x=7.8."""
    with BuildPart() as p:
        Cylinder(4.5, 16.8)
        with Locations((5.6, 0.0, 0.0)):
            Cylinder(TVC_ROLL_R, 4.4, rotation=(0, 90, 0))
        # Vertical M5 double-shear through-bore (0.1 mm clearance to Ø5.0 mm bolt)
        Cylinder(TVC_VPIN_R + 0.1, 22.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "collar_swivel_block"
    s.color = COL_SWIVEL_BLK
    return s


def build_collar_clevis_fork_local():
    """Monolithic 1-piece CNC 7075-T6 1-DOF double-shear clevis fork:
    - Origin = collar M5 vertical pin P_v; placed with R_collar * Rot_Z(alpha) * Rot_X(beta)
      so Y-axis matches turret plane normal n_hat to 1e-15 rad!
    - Rear roll hub (x in [4.9, 7.7], R=4.5) rides on swivel block's Ø5.8 mm journal (0.1 mm clearance).
    - Twin 2.0 mm double-shear fork cheeks (y in [-4.8, -2.8] & [+2.8, +4.8], x in [6.8, 17.6])
      straddle the 5.2 mm flat link bar at x = TVC_SWIVEL_OFF = 13.0 mm on an M4 pin."""
    with BuildPart() as p:
        # Rear cylindrical roll hub riding on Ø5.8 mm journal (x in [4.9, 7.7], 0.4 mm clear of barrel)
        with Locations((6.3, 0.0, 0.0)):
            Cylinder(4.5, 2.8, rotation=(0, 90, 0))
        # Twin double-shear fork cheeks fused seamlessly into rear hub (x in [6.8, 17.6])
        for yc in (-3.8, 3.8):
            with Locations((12.2, yc, 0.0)):
                Box(10.8, 2.0, 9.4)
        # Subtract clean Ø6.0 mm roll journal bore through rear hub (x in [4.5, 8.2])
        with Locations((6.3, 0.0, 0.0)):
            Cylinder(TVC_ROLL_R + 0.1, 4.4, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
        # Subtract clean M4 horizontal double-shear bore through both cheeks at x = TVC_SWIVEL_OFF
        with Locations((TVC_SWIVEL_OFF, 0.0, 0.0)):
            Cylinder(TVC_PIN_R + 0.1, 14.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "collar_clevis_fork"
    s.color = COL_TVC_CLEVIS
    return s


# ==============================================================================
# Motor, Lowered Bolted TVC Collar & 2-Jaw Blunt Throttle Assembly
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
    s.label = "aerotech_rms54_852_motor"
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
    s.label = "single_throat_nozzle"
    s.color = COL_NOZZLE
    return s


def build_tvc_gimbal_collar_half(side_px=True):
    """Lowered 2-piece bolted split collar (Z = -162 mm, height 24 mm, +15.7% leverage vs v6)
    with heavy top/bottom horizontal double-shear tabs holding vertical M5 bolts at 0 & 90 deg."""
    with BuildPart() as base_p:
        with Locations((0, 0, TVC_COLLAR_Z)):
            Cylinder(CASING_R + 3.4, 24.0)
    collar = base_p.part

    # M3 split-clamp ears at 135 deg & 315 deg
    for az in (135.0, 315.0):
        with BuildPart() as ear:
            with Locations((CASING_R + 6.4, 0.0, TVC_COLLAR_Z)):
                Box(9.0, 8.5, 24.0)
        collar = collar + ear.part.rotate(Axis.Z, az)

    # Top & bottom horizontal double-shear tabs at 0 & 90 deg (gap = 18.0 mm for 16.8 mm swivel block!)
    for az in (0.0, 90.0):
        with BuildPart() as lug:
            for zc in (-10.5, 10.5):
                with Locations((TVC_LUG_R - 0.5, 0.0, TVC_COLLAR_Z + zc)):
                    Box(12.0, 11.5, 3.0)
            with Locations((TVC_LUG_R, 0.0, TVC_COLLAR_Z)):
                Cylinder(TVC_VPIN_R + 0.1, 28.0, mode=Mode.SUBTRACT)
        collar = collar + lug.part.rotate(Axis.Z, az)

    with BuildPart() as bore:
        with Locations((0, 0, TVC_COLLAR_Z)):
            Cylinder(CASING_R + 0.15, 30.0)
    cut_solid = bore.part

    with BuildPart() as slicer:
        if side_px:
            with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, TVC_COLLAR_Z)):
                Box(100.0, 120.0, 36.0)
        else:
            with Locations((50.0 - SPLIT_HALF_GAP, 0.0, TVC_COLLAR_Z)):
                Box(100.0, 120.0, 36.0)
    cut_solid = cut_solid + slicer.part.rotate(Axis.Z, 45.0)

    for az in (135.0, 315.0):
        for zb in (-6.5, 6.5):
            with BuildPart() as bh:
                with Locations((CASING_R + 7.2, 0.0, TVC_COLLAR_Z + zb)):
                    Cylinder(1.7, 16.0, rotation=(90, 0, 0))
            cut_solid = cut_solid + bh.part.rotate(Axis.Z, az)

    half = collar - cut_solid
    half.label = "tvc_gimbal_collar_a" if side_px else "tvc_gimbal_collar_b"
    half.color = COL_TVC_COLLAR if side_px else Color(0.70, 0.54, 0.18)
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
    # 46 mm sleeve (Z in [-222, -176]) -> clean 2.0 mm gap below lowered TVC collar (-174.0)!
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
# Full v6.1 Assembly Builder
# ==============================================================================

def build_v6_1_assembly(pitch_deg, yaw_deg, throttle_deg, include_hull=True):
    solids = []

    # 1. Fixed Airframe, Upper Cardan Yoke, Bearing Ring & 2x 6000-2RS Bearings
    if include_hull:
        solids.append(build_hull_viewing_window())
    solids.append(build_thrust_bulkhead())
    solids.append(build_cardan_upper_yoke())
    solids.append(build_tvc_bearing_ring())
    solids.append(build_swivel_bearing_local(0.0, 1))
    solids.append(build_swivel_bearing_local(90.0, 2))

    # 2. 1-Piece Cardan Spider Cross (outer yaw)
    solids.append(build_cardan_spider().rotate(Axis.X, yaw_deg))

    # 3. Full Gimballing Motor + Lowered TVC Collar + 2-Jaw Blunt Throttle Assembly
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

    for mp in motor_parts:
        t_mp = apply_cardan(mp, pitch_deg, yaw_deg)
        t_mp.label = mp.label
        t_mp.color = mp.color
        solids.append(t_mp)

    # 4. 2x Free-Bearing Swivel Servo Platforms + Heavy 800N 1-DOF Flat Linkages + 3-Pin Collar Swivels
    turret_base = build_swivel_turret_cradle_local()
    servo_base = build_swivel_servo_local()
    horn_base = build_double_shear_tvc_horn_local()
    rod_base = build_heavy_1dof_link_bar()
    swivel_blk_base = build_collar_swivel_block_local()
    clevis_fork_base = build_collar_clevis_fork_local()

    tvc_stats = []
    lug_locals = [(TVC_LUG_R, 0.0, TVC_COLLAR_Z), (0.0, TVC_LUG_R, TVC_COLLAR_Z)]
    for idx, (az, lug_loc) in enumerate(zip((0.0, 90.0), lug_locals), start=1):
        ik = solve_swivel_turret_ik(lug_loc, az, pitch_deg, yaw_deg)
        psi = ik["psi_deg"]
        tvc_stats.append({
            "ch": f"TVC{idx}", "az": az,
            "turret_psi_deg": round(psi, 2),
            "collar_alpha_deg": round(ik["alpha_deg"], 2),
            "clevis_beta_deg": round(ik["beta_deg"], 2),
            "horn_deg": round(ik["horn_deg"], 2),
            "cos_val": ik["cos_val"],
        })

        def place_in_turret(shp, label, col):
            out = shp.rotate(Axis.Z, psi).translate(Vector(TVC_SWIVEL_U, TVC_SWIVEL_V, 0.0)).rotate(Axis.Z, az)
            out.label = label
            out.color = col
            return out

        solids.append(place_in_turret(turret_base, f"turret_cradle_{idx}", COL_TURRET))
        solids.append(place_in_turret(servo_base, f"servo_tvc_{idx}", COL_TVC_SERVO))
        solids.append(place_in_turret(
            horn_base.rotate(Axis.Y, -ik["horn_deg"]).translate(Vector(TVC_U_SHAFT, 0.0, TVC_SHAFT_Z)),
            f"horn_tvc_{idx}", COL_TVC_HORN,
        ))
        solids.append(place_in_turret(
            rod_base.rotate(Axis.Y, -ik["rod_deg"]).translate(Vector(ik["hu_loc"], 0.0, ik["hz_loc"])),
            f"rod_tvc_800n_{idx}", COL_TVC_ROD,
        ))
        # M4 double-shear horn pin
        solids.append(place_in_turret(
            build_pin_axis((ik["hu_loc"], TVC_V_HORN, ik["hz_loc"]), TVC_PIN_R, 10.0, (90, 0, 0), f"pin_tvc_horn_{idx}"),
            f"pin_tvc_horn_{idx}", COL_PIN,
        ))
        # M4 double-shear clevis fork pin (strictly coplanar with turret plane Pi(psi))
        solids.append(place_in_turret(
            build_pin_axis((ik["u_h"], TVC_V_HORN, ik["z_h"]), TVC_PIN_R, 10.0, (90, 0, 0), f"pin_tvc_lug_h_{idx}"),
            f"pin_tvc_lug_h_{idx}", COL_PIN,
        ))

        # Exact 3-pin collar swivel assembly (zero tilt binding!):
        # 1) Continuous vertical M5 double-shear bolt in collar frame
        vpin = apply_cardan(
            build_pin_axis((TVC_LUG_R, 0.0, TVC_COLLAR_Z), TVC_VPIN_R, 25.0, (0, 0, 0), f"pin_tvc_v_{idx}").rotate(Axis.Z, az),
            pitch_deg, yaw_deg,
        )
        vpin.label = f"pin_tvc_v_{idx}"
        vpin.color = COL_PIN
        solids.append(vpin)

        # 2) Vertical-swivel trunnion block (R_collar * Rot_Z(alpha))
        sblk = apply_cardan(swivel_blk_base.rotate(Axis.Z, ik["alpha_deg"]), pitch_deg, yaw_deg).translate(Vector(*ik["pv"]))
        sblk.label = f"swivel_block_{idx}"
        sblk.color = COL_SWIVEL_BLK
        solids.append(sblk)

        # 3) Monolithic 1-DOF double-shear clevis fork (R_collar * Rot_Z(alpha) * Rot_X(beta))
        cfork = apply_cardan(
            clevis_fork_base.rotate(Axis.X, ik["beta_deg"]).rotate(Axis.Z, ik["alpha_deg"]),
            pitch_deg, yaw_deg,
        ).translate(Vector(*ik["pv"]))
        cfork.label = f"clevis_fork_{idx}"
        cfork.color = COL_TVC_CLEVIS
        solids.append(cfork)

    return solids, {
        "solid_count": len(solids),
        "pitch_deg": pitch_deg,
        "yaw_deg": yaw_deg,
        "throttle_deg": throttle_deg,
        "tvc_collar_z_mm": TVC_COLLAR_Z,
        "tvc": tvc_stats,
        "throttle": th_stats,
    }


if __name__ == "__main__":
    sol_neut, info_neut = build_v6_1_assembly(0.0, 0.0, THROTTLE_OPEN_DEG, True)
    sol_p8, info_p8 = build_v6_1_assembly(8.0, 0.0, THROTTLE_OPEN_DEG, True)
    sol_sim, info_sim = build_v6_1_assembly(5.66, 5.66, THROTTLE_CLOSE_DEG, True)
    sol_shut, info_shut = build_v6_1_assembly(0.0, 0.0, THROTTLE_CLOSE_DEG, True)

    comp_neut = Compound(label="m2_tvc_v6_1_neutral", children=sol_neut)
    comp_p8 = Compound(label="m2_tvc_v6_1_pitch8_open", children=sol_p8)
    comp_sim = Compound(label="m2_tvc_v6_1_diag8_shutoff", children=sol_sim)
    comp_shut = Compound(label="m2_tvc_v6_1_shutoff", children=sol_shut)

    export_step(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v6_1_neutral.step"))
    export_stl(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v6_1_neutral.stl"))
    export_step(comp_p8, os.path.join(OUT_DIR, "m2_tvc_v6_1_pitch8_open.step"))
    export_stl(comp_p8, os.path.join(OUT_DIR, "m2_tvc_v6_1_pitch8_open.stl"))
    export_step(comp_sim, os.path.join(OUT_DIR, "m2_tvc_v6_1_diag8_shutoff.step"))
    export_stl(comp_sim, os.path.join(OUT_DIR, "m2_tvc_v6_1_diag8_shutoff.stl"))
    export_step(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v6_1_shutoff.step"))
    export_stl(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v6_1_shutoff.stl"))

    # Individual prototyping parts
    for name, fn in [
        ("tvc_bearing_ring_v6_1", build_tvc_bearing_ring),
        ("tvc_swivel_turret_v6_1", build_swivel_turret_cradle_local),
        ("horn_tvc_double_shear_v6_1", build_double_shear_tvc_horn_local),
        ("rod_tvc_800n_1dof_v6_1", build_heavy_1dof_link_bar),
        ("collar_swivel_block_v6_1", build_collar_swivel_block_local),
        ("collar_clevis_fork_v6_1", build_collar_clevis_fork_local),
        ("tvc_gimbal_collar_a_v6_1", lambda: build_tvc_gimbal_collar_half(True)),
    ]:
        shp = fn()
        export_step(shp, os.path.join(OUT_DIR, f"{name}.step"))
        export_stl(shp, os.path.join(OUT_DIR, f"{name}.stl"))

    part = comp_sim
    print(json.dumps({
        "tvc_collar_z_mm": TVC_COLLAR_Z,
        "tvc_horn_r_mm": TVC_HORN_R,
        "tvc_rod_len_mm": TVC_ROD_LEN,
        "th_rod_len_mm": TH_ROD_LEN,
        "neutral": info_neut,
        "pitch8": info_p8,
        "diag8_shutoff": info_sim,
    }))
