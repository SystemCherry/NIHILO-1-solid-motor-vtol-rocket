import json
import math
import os
from build123d import *

OUT_DIR = r"c:\Cherry's projects\Solid Motor VTOL Rocket\cad\tvc_v6"
os.makedirs(OUT_DIR, exist_ok=True)

# ==============================================================================
# M2 TVC v6 ("Prodigal Son") — Full-Motor 2-DOF Cardan Gimbal + 2-Jaw Throttle
# Coordinate frame:
#   Origin (0, 0, 0) = Cardan U-joint 2-DOF pivot center
#   +Z = up toward thrust bulkhead / nose
#   -Z = down along motor casing toward nozzle exit (exhaust fires -Z!)
# ==============================================================================

# Airframe (190 mm OD / 186 mm ID)
HULL_R_OUT = 95.0
HULL_R_IN = 93.0
BULKHEAD_Z_BOT = 14.0
BULKHEAD_Z_TOP = 20.0

# Low-profile 2-DOF Cardan Universal Joint (pure 2-DOF, locks roll, 4x MR85ZZ bearings)
SPIDER_HALF = 7.0           # 14 x 14 x 14 mm spider block
CARDAN_PIN_R = 2.5          # Ø5.0 mm 316-SS cross-pins
YOKE_EAR_IN = 7.5           # 0.5 mm running clearance to spider
YOKE_EAR_THICK = 3.5        # 3.5 mm CNC 7075-T6 / 304-SS fork ears -> outer +-11.0 mm

# Full AeroTech RMS-54/852 (J275W) Motor Assembly (hanging from lower Cardan yoke)
CASING_R = 27.0             # Ø54.0 mm OD casing
CLOSURE_R = 28.6            # Ø57.2 mm OD forward & aft closures
NOZZLE_OD_R = 25.2          # Ø50.4 mm custom single-throat graphite insert
NOZZLE_THROAT_R = 3.5       # d_t = 7.00 mm
NOZZLE_EXIT_R = 9.75        # d_e = 19.50 mm
NOZZLE_DIV_L = 23.33        # 15 deg diverging half-angle

FWD_CLOSURE_Z_TOP = -16.0
FWD_CLOSURE_Z_BOT = -28.0
CASING_Z_TOP = -28.0
CASING_Z_BOT = -241.0
AFT_CLOSURE_Z_TOP = -241.0
AFT_CLOSURE_Z_BOT = -259.0
NOZZLE_EXIT_Z = -263.0      # 263 mm pivot-to-nozzle exit

# Gimbal TVC Actuator Bay (2x Orthogonal AGFRC A50BHL Low-Profile Brushless HV Servos @ 0, 90 deg)
# 40 x 20 x 26.5 mm, 2.55 N*m @ 8.4V, 0.073 s/60 deg (~115-126 deg/s gimbal slew!)
TVC_RING_Z_TOP = -74.0
TVC_RING_Z_BOT = -81.0
TVC_RING_R_IN = 56.0        # Huge bore: motor casing at Z=-81 clears by >18 mm at 8 deg tilt!

TVC_SERVO_R_MIN = 56.0      # 20 mm thick radially -> R in [56.0, 76.0], shaft at R=66.0 mm
TVC_SERVO_THICK_R = 20.0
TVC_SERVO_LEN_Z = 40.0
TVC_SERVO_H_T = 26.5        # Low-profile HV servo depth (tangential)
TVC_SERVO_Y_MIN = -34.8     # Servo face at Y = -8.3, shaft nub to -7.5 (clears horn at Y=-5.4)
TVC_SERVO_Z_TOP = -84.0
TVC_SERVO_Z_BOT = TVC_SERVO_Z_TOP - TVC_SERVO_LEN_Z  # -124.0 mm
TVC_SHAFT_R = TVC_SERVO_R_MIN + TVC_SERVO_THICK_R / 2.0  # 66.0 mm
TVC_SHAFT_Z = TVC_SERVO_Z_BOT + 10.0                     # -114.0 mm
TVC_HORN_R = 24.0
TVC_COLLAR_Z = -140.0
TVC_LUG_R = 34.0
TVC_ROD_LEN = 39.0          # Exact 3D spherical ball-link pushrod length for +-8.0 deg cone
TVC_PIN_R = 1.5
TVC_MAX_DEG = 8.0

# 2x Opposed Blunt Throttle-Only Clamshell Jaws (riding ON the motor at 0, 180 deg)
# Uses 2x identical AGFRC A50BHL low-profile HV servos (4 identical servos across the whole rocket!)
TH_HINGE_X = 25.5
TH_HINGE_Z_LOC = -3.5       # 3.5 mm downstream (-Z) of NOZZLE_EXIT_Z -> world Z = -266.5
TH_HINGE_Z = NOZZLE_EXIT_Z + TH_HINGE_Z_LOC
HINGE_PIN_R = 2.0
LINK_PIN_R = 1.5
THROTTLE_OPEN_DEG = -20.0
THROTTLE_CLOSE_DEG = 58.0

# Linkage pin offset in local throttle-jaw closed (+58 deg) frame (mirrored to -Z exhaust)
PIN_T_CLOSED_DX = 15.5
PIN_T_CLOSED_DZ = -6.5
_c58, _s58 = math.cos(math.radians(58.0)), math.sin(math.radians(58.0))
# In -Z exhaust frame, rotating inward toward -X from upright (-Z) by +deg is Build123d rotate(Axis.Y, +deg)
# So closed (+58) back to 0 deg is rotate(Axis.Y, -58):
PIN_T_DX = PIN_T_CLOSED_DX * _c58 - PIN_T_CLOSED_DZ * _s58
PIN_T_DZ = PIN_T_CLOSED_DX * _s58 + PIN_T_CLOSED_DZ * _c58

TH_SERVO_X_MIN = 29.5
TH_SERVO_THICK_X = 20.0
TH_SERVO_LEN_Z = 40.0
TH_SERVO_H_Y = 26.5         # Identical low-profile HV servo -> outer corner R = hypot(49.5, 32.5) = 59.2 mm!
TH_SERVO_Z_BOT = NOZZLE_EXIT_Z + 44.0               # -219.0 mm
TH_SERVO_Z_TOP = TH_SERVO_Z_BOT + TH_SERVO_LEN_Z    # -179.0 mm
TH_SERVO_Y_MIN = -34.0                              # Shaft face at Y = -7.5, nub to -6.7 (clears horn at Y=-4.2)
TH_SHAFT_X = TH_SERVO_X_MIN + TH_SERVO_THICK_X / 2.0  # 39.5 mm
TH_SHAFT_Z = TH_SERVO_Z_BOT + 10.0                    # -209.0 mm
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
COL_CLOSURE = Color(0.32, 0.34, 0.38)
COL_NOZZLE = Color(0.22, 0.23, 0.26)
COL_TVC_RING = Color(0.28, 0.33, 0.40)
COL_TVC_SERVO = Color(0.08, 0.52, 0.56)
COL_TVC_HORN = Color(0.90, 0.42, 0.10)
COL_TVC_COLLAR = Color(0.80, 0.64, 0.24)
COL_TH_CROWN = Color(0.72, 0.76, 0.80)
COL_TH_SADDLE = Color(0.76, 0.58, 0.24)
COL_TH_SERVO = Color(0.12, 0.36, 0.70)
COL_TH_HORN = Color(0.82, 0.18, 0.18)
COL_PADDLE = Color(0.22, 0.24, 0.28)
COL_ROD = Color(0.84, 0.87, 0.90)
COL_PIN = Color(0.55, 0.58, 0.62)


# ==============================================================================
# Exact 3D Cardan Kinematics & Inverse Kinematics
# ==============================================================================

def cardan_transform_point(pt, pitch_deg, yaw_deg):
    """Apply Cardan gimbal transform matching Build123d:
    1) rotate(Axis.Y, -pitch_deg) -> +pitch tilts -Z nozzle toward +X
    2) rotate(Axis.X, +yaw_deg)   -> +yaw tilts -Z nozzle toward +Y"""
    x, y, z = pt
    p = math.radians(-pitch_deg)
    cp, sp = math.cos(p), math.sin(p)
    x1 = x * cp + z * sp
    y1 = y
    z1 = -x * sp + z * cp

    yw = math.radians(yaw_deg)
    cy, sy = math.cos(yw), math.sin(yw)
    x2 = x1
    y2 = y1 * cy - z1 * sy
    z2 = y1 * sy + z1 * cy
    return (x2, y2, z2)


def apply_cardan(shape, pitch_deg, yaw_deg):
    return shape.rotate(Axis.Y, -pitch_deg).rotate(Axis.X, yaw_deg)


def solve_tvc_3d_ik(lug_world, az_deg):
    """Exact 3D sphere-circle IK for TVC servo at azimuth az_deg (0 or 90 deg).
    Horn rotates in local plane v = 0 around (TVC_SHAFT_R, 0, TVC_SHAFT_Z)."""
    ca, sa = math.cos(math.radians(-az_deg)), math.sin(math.radians(-az_deg))
    wx, wy, wz = lug_world
    lu = wx * ca - wy * sa
    lv = wx * sa + wy * ca
    lz = wz

    r_eff_sq = max(1e-6, TVC_ROD_LEN**2 - lv**2)
    r_eff = math.sqrt(r_eff_sq)
    du = lu - TVC_SHAFT_R
    dz = lz - TVC_SHAFT_Z
    d = math.hypot(du, dz)
    raw = (TVC_HORN_R**2 + d**2 - r_eff**2) / (2.0 * TVC_HORN_R * d)
    v = max(-1.0, min(1.0, raw))
    base = math.atan2(dz, du)
    a1 = base + math.acos(v)
    a2 = base - math.acos(v)
    ang = a1 if (TVC_SHAFT_Z + TVC_HORN_R * math.sin(a1)) < (TVC_SHAFT_Z + TVC_HORN_R * math.sin(a2)) else a2
    hu = TVC_SHAFT_R + TVC_HORN_R * math.cos(ang)
    hz = TVC_SHAFT_Z + TVC_HORN_R * math.sin(ang)

    # Transform horn tip back to world coordinates
    cb, sb = math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))
    hw = (hu * cb, hu * sb, hz)
    return math.degrees(ang), (hu, hz), hw, round(raw, 4)


def th_rot_y(px, pz, deg):
    """Rotate throttle paddle in local motor XZ frame (-Z exhaust).
    Positive deg tilts paddle inward toward -X (closing over nozzle)."""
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
    """Exact 2D IK for blunt throttle jaw in motor-local XZ frame (-Z exhaust)."""
    px, pz = th_pin_xz(deg)
    dx, dz = px - TH_SHAFT_X, pz - TH_SHAFT_Z
    d = math.hypot(dx, dz)
    raw = (TH_HORN_R**2 + d**2 - TH_ROD_LEN**2) / (2.0 * TH_HORN_R * d)
    v = max(-1.0, min(1.0, raw))
    # Mirror of v5 (+Z) branch: pick outward (+X) horn elbow
    ang = math.atan2(dz, dx) + math.acos(v)
    hx = TH_SHAFT_X + TH_HORN_R * math.cos(ang)
    hz = TH_SHAFT_Z + TH_HORN_R * math.sin(ang)
    return math.degrees(ang), (hx, hz), (px, pz), round(raw, 4)


# ==============================================================================
# Fixed Airframe Parts (Hull with Viewing Window, Bulkhead, Cardan Upper Yoke, TVC Ring)
# ==============================================================================

def build_hull_viewing_window():
    """190 mm OD / 186 mm ID aluminum hull bay with a wide 125 deg front viewing window
    while keeping top & bottom structural rings intact."""
    z_top, z_bot = 28.0, -276.0
    h = z_top - z_bot
    z_mid = (z_top + z_bot) / 2.0
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_OUT, h)
            Cylinder(HULL_R_IN, h + 2.0, mode=Mode.SUBTRACT)
        # Wide viewing window cutout spanning -12 deg .. +115 deg azimuth, Z in [-262, +10]
        with BuildSketch(Plane.XY.offset(-262.0)):
            Polygon([
                (0.0, 0.0),
                (120.0 * math.cos(math.radians(-12.0)), 120.0 * math.sin(math.radians(-12.0))),
                (130.0, 130.0),
                (120.0 * math.cos(math.radians(115.0)), 120.0 * math.sin(math.radians(115.0))),
            ], align=None)
        extrude(amount=272.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "hull_bay_190mm_window"
    s.color = COL_HULL
    return s


def build_thrust_bulkhead():
    """6 mm 7075-T6 / carbon-honeycomb upper thrust bulkhead with weight-relief pockets & 4x M4 yoke bolts."""
    h = BULKHEAD_Z_TOP - BULKHEAD_Z_BOT
    z_mid = (BULKHEAD_Z_BOT + BULKHEAD_Z_TOP) / 2.0
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_IN - 0.2, h)
        # 6 radial weight-relief pockets
        for k in range(6):
            az = math.radians(k * 60.0 + 30.0)
            with Locations((58.0 * math.cos(az), 58.0 * math.sin(az), z_mid)):
                Cylinder(16.0, h + 2.0, mode=Mode.SUBTRACT)
        # 4x M4 mounting holes for upper Cardan yoke
        for ang in (45.0, 135.0, 225.0, 315.0):
            r = math.radians(ang)
            with Locations((16.0 * math.cos(r), 16.0 * math.sin(r), z_mid)):
                Cylinder(2.1, h + 2.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "thrust_bulkhead_plate"
    s.color = COL_BULKHEAD
    return s


def build_cardan_upper_yoke():
    """Upper 2-DOF Cardan yoke bolted to thrust bulkhead (Z = +14.0), forks along +-X down to Z = 0."""
    with BuildPart() as p:
        # Mounting flange (Z = +10.0 .. +13.9, 0.1 mm seating tolerance to bulkhead)
        with Locations((0, 0, 11.95)):
            Cylinder(21.0, 3.9)
        for ang in (45.0, 135.0, 225.0, 315.0):
            r = math.radians(ang)
            with Locations((16.0 * math.cos(r), 16.0 * math.sin(r), 11.95)):
                Cylinder(2.1, 6.0, mode=Mode.SUBTRACT)
        # Twin fork ears at X = +-(YOKE_EAR_IN + YOKE_EAR_THICK/2) = +-9.25 mm
        for sx in (-1.0, 1.0):
            with Locations((sx * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), 0.0, 5.0)):
                Box(YOKE_EAR_THICK, 13.0, 10.0)
            with Locations((sx * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), 0.0, 0.0)):
                Cylinder(6.5, YOKE_EAR_THICK, rotation=(0, 90, 0))
        # X-axis bearing / pin bore through both ears
        with Locations((0, 0, 0)):
            Cylinder(CARDAN_PIN_R + 0.1, 28.0, rotation=(0, 90, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "cardan_upper_yoke"
    s.color = COL_YOKE_UP
    return s


def build_cardan_spider():
    """Compact 1-piece CNC 316-SS/Ti Cardan spider cross centered at (0, 0, 0)
    with 4 integral Ø5.0 mm trunnions engaging the upper (+-X) & lower (+-Y) yoke bearing bores."""
    with BuildPart() as p:
        Box(SPIDER_HALF * 2.0, SPIDER_HALF * 2.0, SPIDER_HALF * 2.0)
        chamfer(p.edges(), length=1.8)
        # Integral orthogonal trunnion journals (Ø5.0 mm x 23.6 mm span across both forks)
        Cylinder(CARDAN_PIN_R, 23.6, rotation=(0, 90, 0))
        Cylinder(CARDAN_PIN_R, 23.6, rotation=(90, 0, 0))
    s = p.part
    s.label = "cardan_spider_cross"
    s.color = COL_SPIDER
    return s


def build_cardan_lower_yoke():
    """Lower 2-DOF Cardan yoke (forks along +-Y up to Z = 0, flange at Z = -12..-15.9 bolted to 54FCP)."""
    with BuildPart() as p:
        with Locations((0, 0, -13.95)):
            Cylinder(22.0, 3.9)
        # Central 5/16"-18 (Ø8.2 mm) AeroTech forward closure bolt bore
        with Locations((0, 0, -13.95)):
            Cylinder(4.1, 6.0, mode=Mode.SUBTRACT)
        # Twin fork ears at Y = +-9.25 mm
        for sy in (-1.0, 1.0):
            with Locations((0.0, sy * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), -6.0)):
                Box(13.0, YOKE_EAR_THICK, 12.0)
            with Locations((0.0, sy * (YOKE_EAR_IN + YOKE_EAR_THICK / 2.0), 0.0)):
                Cylinder(6.5, YOKE_EAR_THICK, rotation=(90, 0, 0))
        # Y-axis bearing / pin bore through both ears
        with Locations((0, 0, 0)):
            Cylinder(CARDAN_PIN_R + 0.1, 28.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    s = p.part
    s.label = "cardan_lower_yoke"
    s.color = COL_YOKE_LO
    return s


def build_tvc_servo_ring():
    """Upper-mid TVC actuator mounting bulkhead fixed inside Ø186 mm hull (Z = -74..-81 mm),
    carrying 2 orthogonal AGFRC A50BHL low-profile HV servo cradles at 0 deg (+X) and 90 deg (+Y)."""
    z_mid = (TVC_RING_Z_TOP + TVC_RING_Z_BOT) / 2.0
    h_ring = TVC_RING_Z_TOP - TVC_RING_Z_BOT
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(HULL_R_IN - 0.2, h_ring)
            Cylinder(TVC_RING_R_IN, h_ring + 2.0, mode=Mode.SUBTRACT)
        for az in (150.0, 195.0, 240.0, 285.0, 315.0):
            r = math.radians(az)
            with Locations((74.5 * math.cos(r), 74.5 * math.sin(r), z_mid)):
                Cylinder(11.0, h_ring + 2.0, mode=Mode.SUBTRACT)
    ring = p.part

    # 2 orthogonal servo mounting cradles hanging cleanly from ring (Z = -74..-129), strictly Y <= -7.6
    # Servo occupies local X in [56, 76], Y in [-34.0, -7.5], Z in [-124, -84] -> zero overlap!
    y_cradle_c = TVC_SERVO_Y_MIN + TVC_SERVO_H_T / 2.0  # -20.75 mm
    for az in (0.0, 90.0):
        with BuildPart() as cr:
            # Outer back spine (X in [76.2, 80.6], Z in [-129.0, -76.0]) fused into top ring & both ear bosses
            with Locations((TVC_SERVO_R_MIN + TVC_SERVO_THICK_R + 2.4, y_cradle_c, -102.5)):
                Box(4.4, 26.2, 53.0)
            # Top & bottom servo ear flanges extending X in [56.0, 80.6] so they fuse solidly into the spine
            for z_boss in (TVC_SERVO_Z_TOP + 2.3, TVC_SERVO_Z_BOT - 2.3):
                with Locations(((TVC_SERVO_R_MIN + TVC_SERVO_R_MIN + TVC_SERVO_THICK_R + 4.6) / 2.0, y_cradle_c, z_boss)):
                    Box(TVC_SERVO_THICK_R + 4.6, 26.2, 4.4)
                for xh in (TVC_SERVO_R_MIN + 5.0, TVC_SERVO_R_MIN + 15.0):
                    with Locations((xh, y_cradle_c, z_boss)):
                        Cylinder(1.6, 30.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        ring = ring + cr.part.rotate(Axis.Z, az)

    with BuildPart() as clip_p:
        with Locations((0, 0, -102.0)):
            Cylinder(HULL_R_IN - 0.2, 70.0)
    ring = ring & clip_p.part
    ring.label = "tvc_actuator_ring_2x"
    ring.color = COL_TVC_RING
    return ring


# ==============================================================================
# Gimballing Motor & 2-Jaw Blunt Throttle Assembly (all built in motor-local frame)
# ==============================================================================

def build_full_rms54_motor():
    """Full AeroTech RMS-54/852 motor casing + forward & aft closures (Z = -16 .. -259 mm)."""
    with BuildPart() as p:
        # Forward closure (54FCP, Z = -16 .. -28)
        with Locations((0, 0, (FWD_CLOSURE_Z_TOP + FWD_CLOSURE_Z_BOT) / 2.0)):
            Cylinder(CLOSURE_R, FWD_CLOSURE_Z_TOP - FWD_CLOSURE_Z_BOT)
        # Main anodized aluminum casing (Ø54.0 mm, Z = -28 .. -241)
        with Locations((0, 0, (CASING_Z_TOP + CASING_Z_BOT) / 2.0)):
            Cylinder(CASING_R, CASING_Z_TOP - CASING_Z_BOT)
        # Aft closure (54AAC, Ø57.2 mm, Z = -241 .. -259)
        with Locations((0, 0, (AFT_CLOSURE_Z_TOP + AFT_CLOSURE_Z_BOT) / 2.0)):
            Cylinder(CLOSURE_R, AFT_CLOSURE_Z_TOP - AFT_CLOSURE_Z_BOT)
        # Nozzle insert bore at aft end
        with Locations((0, 0, -246.0)):
            Cylinder(NOZZLE_OD_R + 0.1, 40.0, mode=Mode.SUBTRACT)
    s = p.part
    s.label = "aerotech_rms54_852_motor"
    s.color = COL_MOTOR
    return s


def build_nozzle_local():
    """Single-throat graphite De Laval nozzle (d_t=7.0, d_e=19.5) firing downward (-Z) at Z = -263 mm."""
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
    """2-piece bolted split collar clamped on RMS-54/852 casing at Z = -140 mm,
    carrying spherical ball-link clevis lugs at 0 deg (+X) and 90 deg (+Y)."""
    with BuildPart() as base_p:
        with Locations((0, 0, TVC_COLLAR_Z)):
            Cylinder(CASING_R + 3.2, 14.0)
    collar = base_p.part

    # M3 split-clamp ears at 135 deg & 315 deg (built outside base_p so they never fuse unrotated!)
    for az in (135.0, 315.0):
        with BuildPart() as ear:
            with Locations((CASING_R + 6.2, 0.0, TVC_COLLAR_Z)):
                Box(9.0, 8.5, 14.0)
        collar = collar + ear.part.rotate(Axis.Z, az)

    # Two TVC pushrod attachment lugs at 0 deg (+X) and 90 deg (+Y), R = TVC_LUG_R (34.0 mm)
    # Wide double-shear fork straddling Y = +-5.2 mm (gap 7.8 mm clears 3D cross-axis rod swing at +-8 deg!)
    for az in (0.0, 90.0):
        with BuildPart() as lug:
            for yc in (-5.2, 5.2):
                with Locations((TVC_LUG_R - 0.5, yc, TVC_COLLAR_Z)):
                    Box(8.5, 2.6, 10.0)
            with Locations((TVC_LUG_R, 0.0, TVC_COLLAR_Z)):
                Cylinder(TVC_PIN_R + 0.1, 20.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        collar = collar + lug.part.rotate(Axis.Z, az)

    # Subtract motor bore + M3 clamp holes + diagonal 135/315 split cut
    with BuildPart() as bore:
        with Locations((0, 0, TVC_COLLAR_Z)):
            Cylinder(CASING_R + 0.15, 22.0)
    cut_solid = bore.part

    with BuildPart() as slicer:
        if side_px:
            with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, TVC_COLLAR_Z)):
                Box(100.0, 120.0, 30.0)
        else:
            with Locations((50.0 - SPLIT_HALF_GAP, 0.0, TVC_COLLAR_Z)):
                Box(100.0, 120.0, 30.0)
    cut_solid = cut_solid + slicer.part.rotate(Axis.Z, 45.0)

    for az in (135.0, 315.0):
        with BuildPart() as bh:
            with Locations((CASING_R + 7.0, 0.0, TVC_COLLAR_Z)):
                Cylinder(1.7, 16.0, rotation=(90, 0, 0))
        cut_solid = cut_solid + bh.part.rotate(Axis.Z, az)

    half = collar - cut_solid
    half.label = "tvc_gimbal_collar_a" if side_px else "tvc_gimbal_collar_b"
    half.color = COL_TVC_COLLAR if side_px else Color(0.72, 0.56, 0.20)
    return half


def build_throttle_crown_half():
    """One half (+X) of the 2-piece bolted throttle hinge crown on aft closure (Z = -246 mm),
    carrying 1 shielded 1-post anchor at 0 deg (+X) and M3 clamp ears in the open +-Y bays."""
    z_ring = NOZZLE_EXIT_Z + 17.0  # -246.0 mm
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

    # Shielded 1-post cardinal anchor at 0 deg (+X), mirrored cleanly to -Z exhaust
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
    """One half (+X) of the compact 2-piece bolted throttle servo saddle (Z = -175..-223 mm)
    holding 1x AGFRC A50BHL low-profile HV servo tightly within R <= 59 mm."""
    z_mid = (TH_SERVO_Z_TOP + TH_SERVO_Z_BOT) / 2.0  # -199.0 mm
    y_c = TH_SERVO_Y_MIN + TH_SERVO_H_Y / 2.0        # -20.75 mm
    with BuildPart() as p:
        with Locations((0, 0, z_mid)):
            Cylinder(CASING_R + 3.0, 52.0)
        for sy in (-1.0, 1.0):
            with Locations((3.75, sy * (CASING_R + 5.8), z_mid)):
                Box(7.0, 10.0, 52.0)
        # Compact servo cradle at 0 deg (+X) strictly behind Y = -7.6 mm
        with Locations((TH_SERVO_X_MIN - 2.0, y_c, z_mid)):
            Box(4.0, 26.2, 52.0)
        for z_boss in (TH_SERVO_Z_TOP + 2.8, TH_SERVO_Z_BOT - 2.8):
            with Locations((TH_SERVO_X_MIN + TH_SERVO_THICK_X / 2.0, y_c, z_boss)):
                Box(TH_SERVO_THICK_X, 24.0, 4.8)
            for xh in (TH_SERVO_X_MIN + 5.0, TH_SERVO_X_MIN + 15.0):
                with Locations((xh, y_c, z_boss)):
                    Cylinder(1.6, 28.0, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
    half = p.part
    with BuildPart() as trim_p:
        with Locations((0, 0, z_mid)):
            Cylinder(CASING_R + 0.15, 62.0)
        with Locations((-50.0 + SPLIT_HALF_GAP, 0.0, z_mid)):
            Box(100.0, 120.0, 70.0)
        for sy in (-1.0, 1.0):
            for zb in (z_mid + 18.0, z_mid - 18.0):
                with Locations((3.75, sy * (CASING_R + 7.0), zb)):
                    Cylinder(1.7, 16.0, rotation=(0, 90, 0))
    half = half - trim_p.part
    half.label = "throttle_saddle_half_px"
    half.color = COL_TH_SADDLE
    return half


def build_blunt_throttle_paddle_local():
    """v6 Blunt Clamshell Throttle-Only Paddle (mirrored cleanly to -Z exhaust, built in local pivot frame).
    - 24.8 mm wide blunt butt-joint nose (0.5 mm thermal gap, 4.6 mm thick stagnation wall)
    - Concave 94-deg radial turning bucket venting out open +-Y bays (>18x A_t spill area)
    - Blind central 1-post ceramic pocket shielding anchor & pushrod 100% from Mach 3.1 exhaust."""
    z0 = NOZZLE_EXIT_Z
    # Build in closed (+58 deg) motor-local orientation, then rotate to 0 deg pivot frame
    pts_closed = [
        (0.25, z0 - 16.8),
        (2.4,  z0 - 17.8),
        (6.5,  z0 - 18.2),
        (11.5, z0 - 17.2),
        (15.8, z0 - 14.6),
        (19.6, z0 - 10.6),
        (20.6, z0 - 6.2),
        (21.4, z0 + 0.4),
        (26.2, z0 + 1.2),
        (33.0, z0 - 6.0),
        (44.8, z0 - 7.2),
        (44.8, z0 - 15.2),
        (36.5, z0 - 16.4),
        (27.5, z0 - 16.8),
        (19.5, z0 - 19.8),
        (12.2, z0 - 22.0),
        (5.2,  z0 - 22.4),
        (0.25, z0 - 21.4),
    ]
    with BuildPart() as p:
        with BuildSketch(Plane.XZ):
            Polygon(pts_closed, align=None)
        extrude(amount=12.4, both=True)
    pc = p.part

    with BuildPart() as plan_mask:
        with BuildSketch(Plane.XY.offset(z0 - 40.0)):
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

    # Blind central 1-post pocket opening upward/rearward (+Z / +X)
    with BuildPart() as pocket:
        with Locations((TH_HINGE_X, 0.0, TH_HINGE_Z)):
            Cylinder(4.4, 6.4, rotation=(90, 0, 0))
        with BuildSketch(Plane.XZ):
            Polygon([
                (24.5, TH_HINGE_Z),
                (24.5, z0 + 3.0),
                (45.5, z0 + 10.5),
                (45.5, z0 - 12.2),
                (31.5, z0 - 12.2),
                (25.5, z0 - 7.6),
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
    # Translate pivot to origin and rotate from closed (+58 deg) back to 0 deg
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


def build_3d_ball_link_rod(p1, axis1, p2, axis2, radius, pin_r, color, label):
    """Build a true 3D spherical ball-link pushrod connecting p1 -> p2 with real drilled
    pin bores along axis1 (horn pin) and axis2 (tilted collar lug pin) and flat eyelet cheeks."""
    v1 = Vector(*p1)
    v2 = Vector(*p2)
    dv = v2 - v1
    L = dv.length
    mid = (v1 + v2) * 0.5
    z_hat = dv.normalized()
    pl_rod = Plane(origin=mid, z_dir=z_hat)
    pl_e1 = Plane(origin=v1, z_dir=Vector(*axis1).normalized())
    pl_e2 = Plane(origin=v2, z_dir=Vector(*axis2).normalized())

    # Rod shaft + twin rod-end eyelets aligned with their pin axes (compact 3.2 mm eye thickness)
    with BuildPart() as p:
        with BuildSketch(pl_rod):
            Circle(radius)
        extrude(amount=max(0.5, L / 2.0 - 2.3), both=True)
        with BuildSketch(pl_e1):
            Circle(pin_r + 1.25)
        extrude(amount=1.6, both=True)
        with BuildSketch(pl_e2):
            Circle(pin_r + 1.25)
        extrude(amount=1.6, both=True)
        # Drill exact clearance bores along both pin axes
        with BuildSketch(pl_e1):
            Circle(pin_r + 0.1)
        extrude(amount=4.0, both=True, mode=Mode.SUBTRACT)
        with BuildSketch(pl_e2):
            Circle(pin_r + 0.1)
        extrude(amount=4.0, both=True, mode=Mode.SUBTRACT)
    s = p.part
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
# Full v6 Assembly Builder (Simultaneous 2-Axis Gimbal TVC + Blunt 2-Jaw Throttle!)
# ==============================================================================

def build_v6_assembly(pitch_deg, yaw_deg, throttle_deg, include_hull=True):
    solids = []

    # 1. Fixed Airframe & Upper Gimbal Hardware
    if include_hull:
        solids.append(build_hull_viewing_window())
    solids.append(build_thrust_bulkhead())
    solids.append(build_cardan_upper_yoke())
    solids.append(build_tvc_servo_ring())

    # 2. 1-Piece CNC Cardan Spider Cross with 4 integral trunnions (rotates with outer X-axis yaw)
    spider = build_cardan_spider().rotate(Axis.X, yaw_deg)
    solids.append(spider)

    # 3. Full Gimballing Motor + Collar + 2-Jaw Blunt Throttle Assembly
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
        motor_parts.append(build_link_bar_2d((hx, hz), (px, pz), 6.2, TH_ROD_THICK, LINK_PIN_R, 0.0, COL_ROD, f"rod_throttle_{idx}", az))
        pt = pad_local.rotate(Axis.Y, throttle_deg).translate(Vector(TH_HINGE_X, 0.0, TH_HINGE_Z)).rotate(Axis.Z, az)
        pt.label = f"paddle_throttle_{idx}"
        pt.color = COL_PADDLE
        motor_parts.append(pt)
        motor_parts.append(build_pin_axis((TH_HINGE_X, 0.0, TH_HINGE_Z), HINGE_PIN_R, 16.4, (90, 0, 0), f"pin_hinge_th_{idx}").rotate(Axis.Z, az))
        motor_parts.append(build_pin_axis((px, 0.0, pz), LINK_PIN_R, 16.0, (90, 0, 0), f"pin_paddle_th_{idx}").rotate(Axis.Z, az))
        motor_parts.append(build_pin_axis((hx, -1.9, hz), LINK_PIN_R, 8.2, (90, 0, 0), f"pin_servo_th_{idx}").rotate(Axis.Z, az))

    # Apply full 2-DOF Cardan gimbal transform to every part on the motor!
    for mp in motor_parts:
        t_mp = apply_cardan(mp, pitch_deg, yaw_deg)
        t_mp.label = mp.label
        t_mp.color = mp.color
        solids.append(t_mp)

    # 4. 2x Orthogonal Fixed TVC Servos (0 deg +X, 90 deg +Y) + Horns + 3D Spherical Ball-Link Pushrods
    tvc_stats = []
    lug_locals = [(TVC_LUG_R, 0.0, TVC_COLLAR_Z), (0.0, TVC_LUG_R, TVC_COLLAR_Z)]
    pin_axes_local = [(0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)]
    for idx, (az, lug_loc, pax_loc) in enumerate(zip((0.0, 90.0), lug_locals, pin_axes_local), start=1):
        lug_w = cardan_transform_point(lug_loc, pitch_deg, yaw_deg)
        pax_lug_w = cardan_transform_point(pax_loc, pitch_deg, yaw_deg)
        ha, (hu, hz), hw, cv = solve_tvc_3d_ik(lug_w, az)
        tvc_stats.append({"ch": f"TVC{idx}", "az": az, "horn_deg": round(ha, 2), "cos_val": cv})
        solids.append(build_servo_box(
            TVC_SERVO_R_MIN, TVC_SERVO_THICK_R, TVC_SERVO_Y_MIN, TVC_SERVO_H_T,
            TVC_SERVO_Z_BOT, TVC_SERVO_LEN_Z, TVC_SHAFT_R, TVC_SHAFT_Z,
            COL_TVC_SERVO, f"servo_tvc_{idx}", az,
        ))
        # Horn at local Y = -5.4 mm (thick 2.4 -> Y in [-6.6, -4.2], 2.6 mm side air gap to swinging 3D rod!)
        solids.append(build_link_bar_2d((TVC_SHAFT_R, TVC_SHAFT_Z), (hu, hz), 7.6, 2.4, TVC_PIN_R, -5.4, COL_TVC_HORN, f"horn_tvc_{idx}", az))
        # 3D ball-link pushrod with drilled eyelets along both pin axes
        solids.append(build_3d_ball_link_rod(hw, pax_loc, lug_w, pax_lug_w, 1.35, TVC_PIN_R, COL_ROD, f"rod_tvc_{idx}"))
        # Servo horn pin (Y in [-6.6, +1.6])
        solids.append(build_pin_axis((hu, -2.5, hz), TVC_PIN_R, 8.2, (90, 0, 0), f"pin_tvc_horn_{idx}").rotate(Axis.Z, az))
        # Collar lug pin (rides on motor collar across Y in [-6.6, +6.6])
        lug_pin = apply_cardan(build_pin_axis((TVC_LUG_R, 0.0, TVC_COLLAR_Z), TVC_PIN_R, 13.2, (90, 0, 0), f"pin_tvc_lug_{idx}").rotate(Axis.Z, az), pitch_deg, yaw_deg)
        lug_pin.label = f"pin_tvc_lug_{idx}"
        lug_pin.color = COL_PIN
        solids.append(lug_pin)

    return solids, {
        "solid_count": len(solids),
        "pitch_deg": pitch_deg,
        "yaw_deg": yaw_deg,
        "throttle_deg": throttle_deg,
        "tvc": tvc_stats,
        "throttle": th_stats,
    }


if __name__ == "__main__":
    # 4 critical simultaneous envelope poses:
    # 1) Neutral + open throttle (-20 deg)
    sol_neut, info_neut = build_v6_assembly(0.0, 0.0, THROTTLE_OPEN_DEG, True)
    # 2) Full +8.0 deg Pitch TVC + open throttle (-20 deg)
    sol_p8, info_p8 = build_v6_assembly(8.0, 0.0, THROTTLE_OPEN_DEG, True)
    # 3) Full 8.0 deg Diagonal TVC (+5.66, +5.66 deg) + SIMULTANEOUS 100% Blunt Shutoff (+58 deg)!
    sol_sim, info_sim = build_v6_assembly(5.66, 5.66, THROTTLE_CLOSE_DEG, True)
    # 4) Neutral + Full Blunt Shutoff (+58 deg)
    sol_shut, info_shut = build_v6_assembly(0.0, 0.0, THROTTLE_CLOSE_DEG, True)

    comp_neut = Compound(label="m2_tvc_v6_neutral", children=sol_neut)
    comp_p8 = Compound(label="m2_tvc_v6_pitch8_open", children=sol_p8)
    comp_sim = Compound(label="m2_tvc_v6_diag8_shutoff", children=sol_sim)
    comp_shut = Compound(label="m2_tvc_v6_shutoff", children=sol_shut)

    export_step(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v6_neutral.step"))
    export_stl(comp_neut, os.path.join(OUT_DIR, "m2_tvc_v6_neutral.stl"))
    export_step(comp_p8, os.path.join(OUT_DIR, "m2_tvc_v6_pitch8_open.step"))
    export_stl(comp_p8, os.path.join(OUT_DIR, "m2_tvc_v6_pitch8_open.stl"))
    export_step(comp_sim, os.path.join(OUT_DIR, "m2_tvc_v6_diag8_shutoff.step"))
    export_stl(comp_sim, os.path.join(OUT_DIR, "m2_tvc_v6_diag8_shutoff.stl"))
    export_step(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v6_shutoff.step"))
    export_stl(comp_shut, os.path.join(OUT_DIR, "m2_tvc_v6_shutoff.stl"))

    # Individual prototyping parts
    for name, fn in [
        ("cardan_upper_yoke_v6", build_cardan_upper_yoke),
        ("cardan_spider_v6", build_cardan_spider),
        ("cardan_lower_yoke_v6", build_cardan_lower_yoke),
        ("tvc_actuator_ring_v6", build_tvc_servo_ring),
        ("tvc_gimbal_collar_a_v6", lambda: build_tvc_gimbal_collar_half(True)),
        ("paddle_throttle_blunt_v6", build_blunt_throttle_paddle_local),
    ]:
        shp = fn()
        export_step(shp, os.path.join(OUT_DIR, f"{name}.step"))
        export_stl(shp, os.path.join(OUT_DIR, f"{name}.stl"))

    part = comp_sim
    print(json.dumps({
        "tvc_rod_len_mm": TVC_ROD_LEN,
        "th_rod_len_mm": TH_ROD_LEN,
        "neutral": info_neut,
        "pitch8": info_p8,
        "diag8_shutoff": info_sim,
    }))
