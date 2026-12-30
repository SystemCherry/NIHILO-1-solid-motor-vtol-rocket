import json
import math
import os
import sys
import bpy
import mathutils

ROOT = r"c:\Cherry's projects\Solid Motor VTOL Rocket"
ANIM_DIR = os.path.join(ROOT, "cad", "nihilo_1", "anim_parts")
FLIGHT_JSON = os.path.join(ROOT, "data", "nihilo_1_flight.json")
BLEND_OUT = os.path.join(ROOT, "cad", "nihilo_1", "nihilo_1_simunimation.blend")
MEDIA_DIR = os.path.join(ROOT, "media")
PREVIEW_DIR = os.path.join(MEDIA_DIR, "nihilo_1_anim_previews")
os.makedirs(PREVIEW_DIR, exist_ok=True)

# Mode selected via file flag (simpler than env vars across MCP worker)
MODE_FILE = os.path.join(ROOT, "cad", "nihilo_1", "_anim_mode.txt")
MODE = open(MODE_FILE, "r", encoding="utf-8").read().strip() if os.path.exists(MODE_FILE) else "preview"

# ==============================================================================
# Exact v6.1 Closed-Form 3D Kinematics (copied 1:1 from sim/build_tvc_v6_1_cad.py,
# pure Python math so Blender needs zero external build123d import!)
# ==============================================================================
V61_PIVOT_Z_M = 1.787
LEG_R_HINGE_M = 0.080
LEG_Z_HINGE_M = 2.060
FIN_ROOT_Z0_M = 0.065

TVC_COLLAR_Z = -162.0
TVC_LUG_R = 35.5
TVC_SWIVEL_OFF = 13.0
TVC_SWIVEL_U = 72.0
TVC_V_HORN = 12.0
TVC_SWIVEL_V = -TVC_V_HORN
TVC_U_SHAFT = -12.0
TVC_SHAFT_Z = -124.0
TVC_HORN_R = 20.0
TVC_ROD_LEN = 40.0

NOZZLE_EXIT_Z = -263.0
TH_HINGE_X = 25.5
TH_HINGE_Z = NOZZLE_EXIT_Z - 3.5
TH_SHAFT_X = 29.5 + 10.0
TH_SHAFT_Z = NOZZLE_EXIT_Z + 44.0 + 10.0
TH_HORN_R = 12.0
TH_ROD_LEN = 53.9

PIN_T_CLOSED_DX = 15.5
PIN_T_CLOSED_DZ = -6.5
_c58, _s58 = math.cos(math.radians(58.0)), math.sin(math.radians(58.0))
PIN_T_DX = PIN_T_CLOSED_DX * _c58 - PIN_T_CLOSED_DZ * _s58
PIN_T_DZ = PIN_T_CLOSED_DX * _s58 + PIN_T_CLOSED_DZ * _c58


def _rot_y(v, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return (v[0]*c + v[2]*s, v[1], -v[0]*s + v[2]*c)

def _rot_x(v, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return (v[0], v[1]*c - v[2]*s, v[1]*s + v[2]*c)

def _rot_z(v, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return (v[0]*c - v[1]*s, v[0]*s + v[1]*c, v[2])

def _dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]

def cardan_transform_point(pt, pitch_deg, yaw_deg):
    return _rot_x(_rot_y(pt, -pitch_deg), yaw_deg)

def cardan_inv_point(pt, pitch_deg, yaw_deg):
    return _rot_y(_rot_x(pt, -yaw_deg), pitch_deg)

def solve_swivel_turret_ik(lug_local, az_deg, pitch_deg, yaw_deg):
    pv = cardan_transform_point(lug_local, pitch_deg, yaw_deg)
    pvs = _rot_z(pv, -az_deg)
    dx_xy = pvs[0] - TVC_SWIVEL_U
    dy_xy = pvs[1] - TVC_SWIVEL_V
    dist_xy = math.hypot(dx_xy, dy_xy)
    u_v = -math.sqrt(max(1.0, dist_xy**2 - TVC_V_HORN**2))
    psi = math.atan2(dy_xy, dx_xy) - math.atan2(TVC_V_HORN, u_v)
    psi = (psi + math.pi) % (2.0 * math.pi) - math.pi
    psi_deg = math.degrees(psi)

    tot_az = az_deg + psi_deg
    u_hat = _rot_z((1.0, 0.0, 0.0), tot_az)
    n_hat = _rot_z((0.0, 1.0, 0.0), tot_az)

    n_c = cardan_inv_point(n_hat, pitch_deg, yaw_deg)
    alpha = math.atan2(-n_c[0], n_c[1])
    x_a_w = cardan_transform_point((math.cos(alpha), math.sin(alpha), 0.0), pitch_deg, yaw_deg)
    if _dot(x_a_w, u_hat) < 0.0:
        alpha += math.pi
        x_a_w = (-x_a_w[0], -x_a_w[1], -x_a_w[2])
    y_a_w = cardan_transform_point((-math.sin(alpha), math.cos(alpha), 0.0), pitch_deg, yaw_deg)
    z_c_w = cardan_transform_point((0.0, 0.0, 1.0), pitch_deg, yaw_deg)
    beta = math.atan2(_dot(n_hat, z_c_w), _dot(n_hat, y_a_w))

    ph = (
        pv[0] + TVC_SWIVEL_OFF * x_a_w[0],
        pv[1] + TVC_SWIVEL_OFF * x_a_w[1],
        pv[2] + TVC_SWIVEL_OFF * x_a_w[2],
    )
    sw_w = _rot_z((TVC_SWIVEL_U, TVC_SWIVEL_V, 0.0), az_deg)
    dp = (ph[0] - sw_w[0], ph[1] - sw_w[1], ph[2] - sw_w[2])
    u_h = _dot(dp, u_hat)
    z_h = ph[2]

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
        "psi_deg": psi_deg,
        "alpha_deg": math.degrees(alpha),
        "beta_deg": math.degrees(beta),
        "horn_deg": math.degrees(horn_ang),
        "rod_deg": math.degrees(rod_ang),
        "hu_loc": hu_loc,
        "hz_loc": hz_loc,
    }

def solve_throttle_ik(jaw_deg):
    a = math.radians(jaw_deg); c, s = math.cos(a), math.sin(a)
    px = TH_HINGE_X + PIN_T_DX * c + PIN_T_DZ * s
    pz = TH_HINGE_Z - PIN_T_DX * s + PIN_T_DZ * c
    dx, dz = px - TH_SHAFT_X, pz - TH_SHAFT_Z
    d = math.hypot(dx, dz)
    raw = (TH_HORN_R**2 + d**2 - TH_ROD_LEN**2) / (2.0 * TH_HORN_R * d)
    v = max(-1.0, min(1.0, raw))
    ang = math.atan2(dz, dx) + math.acos(v)
    hx = TH_SHAFT_X + TH_HORN_R * math.cos(ang)
    hz = TH_SHAFT_Z + TH_HORN_R * math.sin(ang)
    rod_ang = math.degrees(math.atan2(pz - hz, px - hx))
    return math.degrees(ang), (hx, hz), rod_ang


# ==============================================================================
# Build Scene (only if creating fresh or in preview mode; render modes can load .blend!)
# ==============================================================================
with open(FLIGHT_JSON, "r", encoding="utf-8") as f:
    sim = json.load(f)

summary = sim["summary"]
frames = sim["frames"]
TOTAL_FRAMES = len(frames)

if MODE in ("render_3p", "render_bay") and os.path.exists(BLEND_OUT):
    bpy.ops.wm.open_mainfile(filepath=BLEND_OUT)
    scene = bpy.context.scene
else:
    # Fresh empty Blender scene
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    col = bpy.context.collection

    def mk_mat(name, rgba, metal=0.1, rough=0.38, emission=0.0):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        bsdf = m.node_tree.nodes.get("Principled BSDF")
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Metallic"].default_value = metal
        bsdf.inputs["Roughness"].default_value = rough
        if emission > 0:
            bsdf.inputs["Emission Color"].default_value = rgba
            bsdf.inputs["Emission Strength"].default_value = emission
        return m

    def mk_emissive(name, rgba, strength=18.0):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        nt = m.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = rgba
        em.inputs["Strength"].default_value = strength
        nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
        return m

    mats = {
        "hull": mk_mat("Mat_Hull_Alu", (0.82, 0.85, 0.89, 1.0), metal=0.72, rough=0.28),
        "carbon": mk_mat("Mat_Carbon", (0.09, 0.10, 0.12, 1.0), metal=0.15, rough=0.34),
        "avionics": mk_mat("Mat_Avionics", (0.08, 0.44, 0.25, 1.0), metal=0.2, rough=0.45),
        "wing": mk_mat("Mat_Wing", (0.74, 0.78, 0.83, 1.0), metal=0.35, rough=0.32),
        "flap": mk_mat("Mat_Flap_Orange", (0.95, 0.36, 0.06, 1.0), metal=0.15, rough=0.30),
        "foot": mk_mat("Mat_Foot_Gold", (0.88, 0.62, 0.14, 1.0), metal=0.75, rough=0.30),
        "fairing": mk_mat("Mat_Fairing", (0.93, 0.95, 0.97, 1.0), metal=0.10, rough=0.24),
        "m1": mk_mat("Mat_M1_Red", (0.62, 0.16, 0.12, 1.0), metal=0.45, rough=0.38),
        "nozzle": mk_mat("Mat_Graphite", (0.14, 0.15, 0.18, 1.0), metal=0.35, rough=0.48),
        "bulkhead": mk_mat("Mat_Bulkhead", (0.22, 0.26, 0.32, 1.0), metal=0.78, rough=0.35),
        "alu_cnc": mk_mat("Mat_CNC_Alu", (0.78, 0.82, 0.86, 1.0), metal=0.88, rough=0.22),
        "gold_cnc": mk_mat("Mat_CNC_Gold", (0.88, 0.65, 0.18, 1.0), metal=0.88, rough=0.24),
        "steel": mk_mat("Mat_Steel", (0.58, 0.62, 0.68, 1.0), metal=0.92, rough=0.22),
        "motor_k185": mk_mat("Mat_K185W", (0.13, 0.16, 0.21, 1.0), metal=0.65, rough=0.32),
        "tvc_servo": mk_mat("Mat_Servo_Teal", (0.04, 0.56, 0.60, 1.0), metal=0.45, rough=0.28),
        "tvc_horn": mk_mat("Mat_Horn_Orange", (0.96, 0.40, 0.06, 1.0), metal=0.70, rough=0.24),
        "tvc_rod": mk_mat("Mat_Rod_800N", (0.90, 0.93, 0.96, 1.0), metal=0.92, rough=0.18),
        "th_servo": mk_mat("Mat_Servo_Blue", (0.10, 0.36, 0.78, 1.0), metal=0.45, rough=0.28),
        "th_horn": mk_mat("Mat_Horn_Red", (0.88, 0.14, 0.14, 1.0), metal=0.72, rough=0.25),
        "jaw": mk_mat("Mat_Ceramic_Jaw", (0.28, 0.29, 0.32, 1.0), metal=0.12, rough=0.42),
        "flame_m1": mk_emissive("Mat_Flame_M1", (1.0, 0.42, 0.06, 1.0), 8.5),
        "flame_m1_core": mk_emissive("Mat_Flame_M1_Core", (1.0, 0.88, 0.55, 1.0), 16.0),
        "flame_m2_main": mk_emissive("Mat_Flame_M2_Main", (0.12, 0.62, 1.0, 1.0), 8.0),
        "flame_m2_core": mk_emissive("Mat_Flame_M2_Core", (0.88, 0.96, 1.0, 1.0), 16.0),
        "flame_bleed": mk_emissive("Mat_Flame_Bleed", (1.0, 0.09, 0.01, 1.0), 7.5),
        "flame_spill": mk_emissive("Mat_Flame_Spill", (1.0, 0.32, 0.02, 1.0), 7.0),
    }

    def load_stl(stem, name, mat, parent=None, scale_mm_to_m=0.001):
        path = os.path.join(ANIM_DIR, f"{stem}.stl")
        if hasattr(bpy.ops.wm, "stl_import"):
            bpy.ops.wm.stl_import(filepath=path, global_scale=scale_mm_to_m)
        else:
            bpy.ops.import_mesh.stl(filepath=path, global_scale=scale_mm_to_m)
        obj = bpy.context.active_object
        obj.name = name
        obj.data.materials.clear()
        obj.data.materials.append(mat)
        # Smooth CNC-machined cylindrical shading with crisp 35-deg hard edges!
        mesh = obj.data
        mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
        es = obj.modifiers.new(name="AutoSharp", type="EDGE_SPLIT")
        es.split_angle = math.radians(35.0)
        es.use_edge_angle = True
        if parent is not None:
            obj.parent = parent
        return obj

    def mk_empty(name, parent=None, loc=(0, 0, 0), rot_deg=(0, 0, 0), rot_mode="XYZ"):
        em = bpy.data.objects.new(name, None)
        em.rotation_mode = rot_mode
        em.location = loc
        if rot_mode != "QUATERNION":
            em.rotation_euler = tuple(math.radians(a) for a in rot_deg)
        if parent is not None:
            em.parent = parent
        col.objects.link(em)
        return em

    # ---------------- ROOT RIGID BODIES ----------------
    rocket_root = mk_empty("Rocket_Root", rot_mode="QUATERNION")
    # Body_Frame sits inside Rocket_Root so rocket_root sits at CG (we shift Body_Frame by -z_cg each frame!)
    body_frame = mk_empty("Rocket_Body_Frame", parent=rocket_root)
    fairing_root = mk_empty("Fairing_Root", rot_mode="QUATERNION")
    m1_root = mk_empty("M1_Root", rot_mode="QUATERNION")

    # ---------------- AIRFRAME STATIC PARTS ----------------
    load_stl("nihilo_hull", "NIHILO_Hull_190mm", mats["hull"], parent=body_frame)
    load_stl("nihilo_carbon_rings", "NIHILO_Carbon_Rings", mats["carbon"], parent=body_frame)
    load_stl("nihilo_avionics", "NIHILO_Avionics_Bay", mats["avionics"], parent=body_frame)
    load_stl("nihilo_wings", "NIHILO_Glide_Wings", mats["wing"], parent=body_frame)

    # Fairing & M1 Booster (attached to their ejectable roots, offset so body Z=0 matches Rocket_Body_Frame!)
    fair_mesh = load_stl("nihilo_fairing", "NIHILO_Fairing_Ogive", mats["fairing"], parent=fairing_root)
    m1_case_mesh = load_stl("nihilo_m1_casing", "NIHILO_M1_N2000W", mats["m1"], parent=m1_root)
    m1_noz_mesh = load_stl("nihilo_m1_nozzle", "NIHILO_M1_Nozzle", mats["nozzle"], parent=m1_root)

    # ---------------- 4x ARTICULATED AERO WING FLAPS ----------------
    flap_nodes = []
    for idx, az in enumerate((0.0, 90.0, 180.0, 270.0), start=1):
        az_node = mk_empty(f"Flap_Station_{idx}", parent=body_frame, loc=(0, 0, FIN_ROOT_Z0_M - 0.003), rot_deg=(0, 0, az))
        fl = load_stl("nihilo_flap_unit", f"NIHILO_Aero_Flap_{idx}", mats["flap"], parent=az_node)
        flap_nodes.append(fl)

    # ---------------- 4x HINGED CARBON LANDING LEGS ----------------
    leg_nodes = []
    for idx, az in enumerate((45.0, 135.0, 225.0, 315.0), start=1):
        az_node = mk_empty(f"Leg_Az_{idx}", parent=body_frame, rot_deg=(0, 0, az))
        hinge = mk_empty(f"Leg_Hinge_{idx}", parent=az_node, loc=(LEG_R_HINGE_M, 0.0, LEG_Z_HINGE_M))
        load_stl("nihilo_leg_strut_unit", f"NIHILO_Leg_Strut_{idx}", mats["carbon"], parent=hinge)
        load_stl("nihilo_leg_foot_unit", f"NIHILO_Leg_Foot_{idx}", mats["foot"], parent=hinge)
        leg_nodes.append(hinge)

    # ---------------- v6.1 TVC BAY (EXACT 47-PART KINEMATIC HIERARCHY!) ----------------
    # Mounted inside body_frame at Z = 1.787 m, flipped 180 deg about X (exact match to build_nihilo_1_cad.py!)
    v61_root = mk_empty("V61_Bay_Root", parent=body_frame, loc=(0.0, 0.0, V61_PIVOT_Z_M), rot_deg=(180.0, 0.0, 0.0))

    load_stl("v61_bulkhead", "V61_Thrust_Bulkhead", mats["bulkhead"], parent=v61_root)
    load_stl("v61_upper_yoke", "V61_Cardan_Upper_Yoke", mats["alu_cnc"], parent=v61_root)
    load_stl("v61_tvc_ring", "V61_TVC_Bearing_Ring", mats["bulkhead"], parent=v61_root)
    load_stl("v61_bearings", "V61_Bearings_6000_2RS", mats["steel"], parent=v61_root)

    # Cardan Spider (outer yaw about X)
    spider_node = load_stl("v61_cardan_spider", "V61_Cardan_Spider", mats["gold_cnc"], parent=v61_root)

    # Full Gimballing Motor Node (outer yaw X -> inner pitch -Y: in Blender 'YXZ' applies Y first then X!)
    # Wait: Blender Euler('XYZ') applies X then Y then Z in extrinsic? No! Intrinsic ZYX = Rz*Ry*Rx!
    # We need R_world = Rx(yaw_deg) @ Ry(-pitch_deg) -> in Blender, Euler((yaw, -pitch, 0), 'YXZ') = Rx @ Ry!
    # Verify: in mathutils, Euler((rx, ry, rz), 'YXZ').to_matrix() = Rz @ Rx @ Ry! With rz=0 -> Rx(yaw) @ Ry(-pitch)!
    motor_node = mk_empty("V61_Motor_Gimbal_Node", parent=v61_root, rot_mode="YXZ")
    load_stl("v61_motor_casing", "V61_K185W_Casing", mats["motor_k185"], parent=motor_node)
    load_stl("v61_nozzle", "V61_Graphite_Nozzle", mats["nozzle"], parent=motor_node)
    load_stl("v61_motor_alu_hardware", "V61_Motor_Alu_Hardware", mats["alu_cnc"], parent=motor_node)
    load_stl("v61_motor_gold_hardware", "V61_Motor_Gold_Collar_Saddle", mats["gold_cnc"], parent=motor_node)
    load_stl("v61_th_servos", "V61_Throttle_Servos_2x", mats["th_servo"], parent=motor_node)

    # 2x Free-Bearing Swivel Turret Channels (0 deg Pitch, 90 deg Yaw)
    tvc_channels = []
    lug_locals = [(TVC_LUG_R, 0.0, TVC_COLLAR_Z), (0.0, TVC_LUG_R, TVC_COLLAR_Z)]
    for idx, (az, lug_loc) in enumerate(zip((0.0, 90.0), lug_locals), start=1):
        az_base = mk_empty(f"V61_TVC_Station_{idx}", parent=v61_root, rot_deg=(0, 0, az))
        turret_pivot = mk_empty(f"V61_Turret_Pivot_{idx}", parent=az_base, loc=(TVC_SWIVEL_U*0.001, TVC_SWIVEL_V*0.001, 0.0))
        load_stl("v61_turret_cradle", f"V61_Turret_Cradle_{idx}", mats["alu_cnc"], parent=turret_pivot)
        load_stl("v61_turret_servo", f"V61_TVC_Servo_{idx}", mats["tvc_servo"], parent=turret_pivot)
        horn_node = mk_empty(f"V61_TVC_Horn_Pivot_{idx}", parent=turret_pivot, loc=(TVC_U_SHAFT*0.001, 0.0, TVC_SHAFT_Z*0.001))
        load_stl("v61_tvc_horn", f"V61_TVC_Horn_{idx}", mats["tvc_horn"], parent=horn_node)
        rod_node = mk_empty(f"V61_TVC_Rod_Pivot_{idx}", parent=turret_pivot)
        load_stl("v61_tvc_rod", f"V61_TVC_Rod_800N_{idx}", mats["tvc_rod"], parent=rod_node)

        # 3-pin collar swivel on motor_node at lug_loc
        sblk_node = mk_empty(f"V61_Swivel_Block_Pivot_{idx}", parent=motor_node, loc=(lug_loc[0]*0.001, lug_loc[1]*0.001, lug_loc[2]*0.001))
        load_stl("v61_swivel_block", f"V61_Swivel_Block_{idx}", mats["steel"], parent=sblk_node)
        cfork_node = mk_empty(f"V61_Swivel_Fork_Pivot_{idx}", parent=sblk_node)
        load_stl("v61_swivel_fork", f"V61_Swivel_Fork_{idx}", mats["gold_cnc"], parent=cfork_node)

        tvc_channels.append({
            "az": az, "lug_loc": lug_loc,
            "turret": turret_pivot, "horn": horn_node, "rod": rod_node,
            "sblk": sblk_node, "cfork": cfork_node,
        })

    # 2x Simultaneous Blunt Throttle Jaws + Red Horns + Pushrods (riding ON motor_node at 0 & 180 deg)
    th_channels = []
    for idx, az in enumerate((0.0, 180.0), start=1):
        th_az = mk_empty(f"V61_TH_Station_{idx}", parent=motor_node, rot_deg=(0, 0, az))
        jaw_node = mk_empty(f"V61_TH_Jaw_Pivot_{idx}", parent=th_az, loc=(TH_HINGE_X*0.001, 0.0, TH_HINGE_Z*0.001))
        load_stl("v61_th_jaw", f"V61_Blunt_Jaw_{idx}", mats["jaw"], parent=jaw_node)
        th_horn_node = mk_empty(f"V61_TH_Horn_Pivot_{idx}", parent=th_az, loc=(TH_SHAFT_X*0.001, 0.0, TH_SHAFT_Z*0.001))
        load_stl("v61_th_horn", f"V61_TH_Horn_{idx}", mats["th_horn"], parent=th_horn_node)
        th_rod_node = mk_empty(f"V61_TH_Rod_Pivot_{idx}", parent=th_az)
        load_stl("v61_th_rod", f"V61_TH_Rod_{idx}", mats["tvc_rod"], parent=th_rod_node)
        th_channels.append({"jaw": jaw_node, "horn": th_horn_node, "rod": th_rod_node})

    # ---------------- EXHAUST PLUMES (M1 + M2 GIMBALLED MAIN + BLEED + RADIAL SPILL!) ----------------
    def make_cone(name, r1, r2, depth, mat, parent, loc=(0, 0, 0), rot_deg=(0, 0, 0), shift_z=0.5):
        bpy.ops.mesh.primitive_cone_add(vertices=24, radius1=r1, radius2=r2, depth=depth, location=(0, 0, 0))
        c = bpy.context.active_object
        c.name = name
        for v in c.data.vertices:
            v.co.z = (v.co.z + shift_z * depth)
        c.data.materials.append(mat)
        c.location = loc
        c.rotation_euler = tuple(math.radians(a) for a in rot_deg)
        c.parent = parent
        return c

    # M1 Launch Booster Plume (points -Z from aft nozzle at Z = -0.058 m)
    flame_m1_outer = make_cone("Flame_M1_Outer", 0.048, 0.145, 1.0, mats["flame_m1"], body_frame, loc=(0, 0, -0.058), rot_deg=(180, 0, 0))
    flame_m1_core = make_cone("Flame_M1_Core", 0.026, 0.060, 0.55, mats["flame_m1_core"], body_frame, loc=(0, 0, -0.058), rot_deg=(180, 0, 0))

    # M2 Gimballed Plume (parented directly to motor_node at Z_v61 = -263 mm, pointing -Z_v61!)
    m2_noz_loc = (0.0, 0.0, NOZZLE_EXIT_Z * 0.001)
    flame_m2_main = make_cone("Flame_M2_Main", 0.011, 0.055, 1.0, mats["flame_m2_main"], motor_node, loc=m2_noz_loc, rot_deg=(180, 0, 0))
    flame_m2_core = make_cone("Flame_M2_Core", 0.008, 0.022, 0.55, mats["flame_m2_core"], motor_node, loc=m2_noz_loc, rot_deg=(180, 0, 0))
    # Supersonic closed-jaw bleed jet (glowing crimson-orange tongue squeezing past closed jaws!)
    flame_m2_bleed = make_cone("Flame_M2_Bleed", 0.013, 0.036, 0.65, mats["flame_bleed"], motor_node, loc=(0.0, 0.0, (NOZZLE_EXIT_Z - 16.0)*0.001), rot_deg=(180, 0, 0))
    # 2x Radial spill jets blasting out +-Y open bays when blunt jaws throttle/close!
    flame_spill_py = make_cone("Flame_M2_Spill_PY", 0.009, 0.038, 0.35, mats["flame_spill"], motor_node, loc=(0.0, 0.012, (NOZZLE_EXIT_Z - 10.0)*0.001), rot_deg=(-90, 0, 0))
    flame_spill_ny = make_cone("Flame_M2_Spill_NY", 0.009, 0.038, 0.35, mats["flame_spill"], motor_node, loc=(0.0, -0.012, (NOZZLE_EXIT_Z - 10.0)*0.001), rot_deg=(90, 0, 0))

    # Dynamic exhaust glow light attached to motor_node just past nozzle exit!
    plume_lt_d = bpy.data.lights.new("Plume_Glow_Light", type="POINT")
    plume_lt_d.energy = 0.0
    plume_lt_d.shadow_soft_size = 0.04
    plume_lt_d.color = (1.0, 0.65, 0.30)
    plume_lt = bpy.data.objects.new("Plume_Glow_Light", plume_lt_d)
    plume_lt.location = (0.0, 0.0, (NOZZLE_EXIT_Z - 35.0) * 0.001)
    plume_lt.parent = motor_node
    col.objects.link(plume_lt)

    # ---------------- LAUNCH / LANDING PAD ENVIRONMENT ----------------
    bpy.ops.mesh.primitive_plane_add(size=6000.0, location=(0, 0, -0.06))
    ground = bpy.context.active_object
    ground.name = "Desert_Ground"
    gmat = bpy.data.materials.new("Mat_Ground")
    gmat.use_nodes = True
    gnt = gmat.node_tree
    gbsdf = gnt.nodes.get("Principled BSDF")
    gbsdf.inputs["Metallic"].default_value = 0.0
    gbsdf.inputs["Roughness"].default_value = 0.94
    gcoord = gnt.nodes.new("ShaderNodeTexCoord")
    gnoise = gnt.nodes.new("ShaderNodeTexNoise")
    gnoise.inputs["Scale"].default_value = 45.0
    gnoise.inputs["Detail"].default_value = 6.0
    gmix = gnt.nodes.new("ShaderNodeMix")
    gmix.data_type = "RGBA"
    gmix.inputs["A"].default_value = (0.34, 0.25, 0.17, 1.0)
    gmix.inputs["B"].default_value = (0.50, 0.39, 0.26, 1.0)
    gnt.links.new(gcoord.outputs["Object"], gnoise.inputs["Vector"])
    gnt.links.new(gnoise.outputs["Fac"], gmix.inputs["Factor"])
    gnt.links.new(gmix.outputs["Result"], gbsdf.inputs["Base Color"])
    ground.data.materials.append(gmat)

    bpy.ops.mesh.primitive_cylinder_add(vertices=64, radius=12.5, depth=0.08, location=(0, 0, -0.04))
    pad = bpy.context.active_object
    pad.name = "Launch_Landing_Pad"
    pad.data.materials.append(mk_mat("Mat_Pad_Concrete", (0.24, 0.26, 0.29, 1.0), metal=0.05, rough=0.82))

    def add_ring(name, r_in, r_out, z_top, rgba, em=0.0):
        bpy.ops.mesh.primitive_torus_add(
            major_radius=0.5*(r_in + r_out), minor_radius=0.5*(r_out - r_in),
            major_segments=64, minor_segments=10, location=(0, 0, z_top),
        )
        rg = bpy.context.active_object
        rg.name = name
        rg.scale = (1.0, 1.0, 0.08)
        rg.data.materials.append(mk_mat(f"Mat_{name}", rgba, metal=0.0, rough=0.45, emission=em))

    add_ring("Pad_Ring_10m", 9.85, 10.15, 0.004, (0.85, 0.88, 0.92, 1.0), em=0.3)
    add_ring("Pad_Ring_4m_Bullseye", 3.88, 4.12, 0.004, (0.14, 0.86, 0.36, 1.0), em=1.6)
    add_ring("Pad_Ring_1p5m_Core", 1.42, 1.58, 0.004, (0.98, 0.78, 0.12, 1.0), em=2.0)

    # 6.0 m Launch Rail Tower tilted 3.8 deg at 122 deg azimuth (exact match to mission config!)
    rail_tilt = math.radians(3.8)
    rail_az = math.radians(122.0)
    rail_axis = mathutils.Vector((-math.sin(rail_az), math.cos(rail_az), 0.0))
    q_rail = mathutils.Quaternion(rail_axis, rail_tilt)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0))
    rail = bpy.context.active_object
    rail.name = "Launch_Rail_6m"
    rail.scale = (0.045, 0.045, 6.2)
    rail_off = q_rail @ mathutils.Vector((-0.14, 0.0, 3.0))
    rail.location = rail_off
    rail.rotation_mode = "QUATERNION"
    rail.rotation_quaternion = q_rail
    rail.data.materials.append(mats["steel"])

    # ---------------- SKY, SUN & INTERNAL BAY ENGINEERING LED LIGHTS ----------------
    world = bpy.data.worlds.new("NIHILO_Sky")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    bg = nt.nodes.get("Background")
    wcoord = nt.nodes.new("ShaderNodeTexCoord")
    wsep = nt.nodes.new("ShaderNodeSeparateXYZ")
    wramp = nt.nodes.new("ShaderNodeValToRGB")
    wramp.color_ramp.elements[0].position = 0.0
    wramp.color_ramp.elements[0].color = (0.52, 0.68, 0.86, 1.0)
    wramp.color_ramp.elements[1].position = 0.45
    wramp.color_ramp.elements[1].color = (0.10, 0.24, 0.56, 1.0)
    nt.links.new(wcoord.outputs["Generated"], wsep.inputs["Vector"])
    nt.links.new(wsep.outputs["Z"], wramp.inputs["Fac"])
    nt.links.new(wramp.outputs["Color"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.95

    sun_d = bpy.data.lights.new("Sun_Key", type="SUN")
    sun_d.energy = 4.2
    sun_o = bpy.data.objects.new("Sun_Key", sun_d)
    sun_o.rotation_euler = (math.radians(46), math.radians(18), math.radians(-38))
    col.objects.link(sun_o)

    # Internal bay inspection LEDs rigidly mounted INSIDE the Ø186 mm bore of V61_Bay_Root!
    # Tuned for inverse-square proximity (~4-8 cm) so teal servos, orange horns, gold collar & gunmetal casing pop!
    for idx, (lx, ly, lz, energy, rgb) in enumerate([
        (0.055, 0.055, -0.112, 0.22, (0.98, 0.99, 1.0)),
        (-0.062, 0.040, -0.145, 0.18, (0.86, 0.94, 1.0)),
        (0.035, -0.065, -0.215, 0.20, (1.0, 0.93, 0.84)),
        (0.000, 0.000, -0.055, 0.14, (0.95, 0.97, 1.0)),
    ], start=1):
        ld = bpy.data.lights.new(f"Bay_LED_{idx}", type="POINT")
        ld.energy = energy
        ld.color = rgb
        ld.shadow_soft_size = 0.025
        lo = bpy.data.objects.new(f"Bay_LED_{idx}", ld)
        lo.location = (lx, ly, lz)
        lo.parent = v61_root
        col.objects.link(lo)

    # ---------------- DUAL CAMERAS (3RD PERSON + INSIDE TVC BAY!) ----------------
    # Camera 1: Dynamic 3rd-Person Aerospace Tracking Camera
    cam3_d = bpy.data.cameras.new("Cam_3rdPerson")
    cam3_d.lens = 36.0
    cam3_d.clip_start = 0.05
    cam3_d.clip_end = 20000.0
    cam3_o = bpy.data.objects.new("Cam_3rdPerson", cam3_d)
    col.objects.link(cam3_o)

    # Camera 2: Internal Landing Motor Bay Camera (rigidly mounted INSIDE the Ø186 mm hull wall at r=89.0mm!)
    # Seated at az=+43 deg, 3 mm below the TVC Bearing Ring (Z=-110 mm), ultra-wide 9.5 mm aerospace bay lens
    # framing BOTH free-bearing swivel servos + orange horns + 800N flat links + gold collar swivels
    # + full K185W tilting motor + 2 blunt throttle jaws + nozzle exit & glowing exhaust plume below!
    cam_bay_d = bpy.data.cameras.new("Cam_TVCBay_Internal")
    cam_bay_d.lens = 9.5
    cam_bay_d.clip_start = 0.002
    cam_bay_d.clip_end = 15000.0
    cam_bay_o = bpy.data.objects.new("Cam_TVCBay_Internal", cam_bay_d)
    bay_cam_pos = mathutils.Vector((0.0650, 0.0608, -0.110))
    bay_cam_tgt = mathutils.Vector((-0.004, -0.004, -0.204))
    cam_bay_o.location = bay_cam_pos
    # Local +Z of bay camera should align with -Z_v61 (or +Z_v61 upright so motor hangs downward in frame!)
    # Let's make "up" in the bay video be +Z_v61 (bulkhead/Cardan spider at top, servos middle, nozzle & exhaust at bottom!)
    cam_bay_o.rotation_euler = (bay_cam_tgt - bay_cam_pos).to_track_quat("-Z", "Y").to_euler()
    cam_bay_o.parent = v61_root
    col.objects.link(cam_bay_o)

    scene.camera = cam3_o
    scene.frame_start = 1
    scene.frame_end = TOTAL_FRAMES
    scene.render.fps = 24

    # ---------------- BAKE ALL 2,803 FRAMES (1:1 REAL-TIME 24 FPS TRUE TO SIM!) ----------------
    for fi, fr in enumerate(frames, start=1):
        px, py, pz = fr["pos"]
        q_b = mathutils.Quaternion(fr["q"])
        z_cg = fr["z_cg"]

        # Rocket_Root sits at CG world pos; Body_Frame shifts by -z_cg so body Z=0 is exact!
        rocket_root.location = (px, py, pz)
        rocket_root.rotation_quaternion = q_b
        rocket_root.keyframe_insert("location", frame=fi)
        rocket_root.keyframe_insert("rotation_quaternion", frame=fi)

        body_frame.location = (0.0, 0.0, -z_cg)
        body_frame.keyframe_insert("location", frame=fi)

        # Ejectable Fairing & Spent M1 N2000W Casing
        for root_obj, sub, z_sub_cg in (
            (fairing_root, fr["fairing"], 2.38),
            (m1_root, fr["m1_case"], 0.525),
        ):
            if sub is None:
                # Rigidly locked to Rocket_Body_Frame (Z=0 at rocket_root - z_cg)
                w_orig = mathutils.Vector((px, py, pz)) + q_b @ mathutils.Vector((0.0, 0.0, -z_cg))
                root_obj.location = w_orig
                root_obj.rotation_quaternion = q_b
            else:
                q_s = mathutils.Quaternion(sub["q"])
                w_orig = mathutils.Vector(sub["pos"]) + q_s @ mathutils.Vector((0.0, 0.0, -z_sub_cg))
                root_obj.location = w_orig
                root_obj.rotation_quaternion = q_s
            root_obj.keyframe_insert("location", frame=fi)
            root_obj.keyframe_insert("rotation_quaternion", frame=fi)

        # 4x Articulated Aero Wing Flaps (exact flap_x, flap_y, flap_roll from sim!)
        fx_d, fy_d, fr_d = fr["flaps"]
        flap_angles = (fy_d + fr_d, fx_d + fr_d, -fy_d + fr_d, -fx_d + fr_d)
        for fl_obj, ang in zip(flap_nodes, flap_angles):
            fl_obj.rotation_euler = (math.radians(ang), 0.0, 0.0)
            fl_obj.keyframe_insert("rotation_euler", frame=fi)

        # 4x Hinged Carbon Landing Legs
        leg_rad = math.radians(fr["leg_deg"])
        for lg in leg_nodes:
            lg.rotation_euler = (0.0, leg_rad, 0.0)
            lg.keyframe_insert("rotation_euler", frame=fi)

        # EXACT v6.1 TVC BAY KINEMATICS CORRELATED TO SIM TELEMETRY!
        # Newton 3rd law sign match verified: pitch_v61 = -tvc_p, yaw_v61 = +tvc_y
        tvc_p, tvc_y = fr["tvc_deg"]
        pitch_v61 = -tvc_p
        yaw_v61 = tvc_y

        spider_node.rotation_euler = (math.radians(yaw_v61), 0.0, 0.0)
        spider_node.keyframe_insert("rotation_euler", frame=fi)

        # Euler('YXZ') with (yaw_v61, -pitch_v61, 0) applies Ry(-pitch_v61) THEN Rx(yaw_v61) -> exact match!
        motor_node.rotation_euler = (math.radians(yaw_v61), math.radians(-pitch_v61), 0.0)
        motor_node.keyframe_insert("rotation_euler", frame=fi)

        for ch in tvc_channels:
            ik = solve_swivel_turret_ik(ch["lug_loc"], ch["az"], pitch_v61, yaw_v61)
            ch["turret"].rotation_euler = (0.0, 0.0, math.radians(ik["psi_deg"]))
            ch["turret"].keyframe_insert("rotation_euler", frame=fi)

            ch["horn"].rotation_euler = (0.0, math.radians(-ik["horn_deg"]), 0.0)
            ch["horn"].keyframe_insert("rotation_euler", frame=fi)

            ch["rod"].location = (ik["hu_loc"] * 0.001, 0.0, ik["hz_loc"] * 0.001)
            ch["rod"].rotation_euler = (0.0, math.radians(-ik["rod_deg"]), 0.0)
            ch["rod"].keyframe_insert("location", frame=fi)
            ch["rod"].keyframe_insert("rotation_euler", frame=fi)

            ch["sblk"].rotation_euler = (0.0, 0.0, math.radians(ik["alpha_deg"]))
            ch["sblk"].keyframe_insert("rotation_euler", frame=fi)

            ch["cfork"].rotation_euler = (math.radians(ik["beta_deg"]), 0.0, 0.0)
            ch["cfork"].keyframe_insert("rotation_euler", frame=fi)

        # Exact Simultaneous 2-Jaw Blunt Throttle Kinematics (100% -> -20 deg open, 0% -> +58 deg shut!)
        thr_pct = fr["throttle_pct"]
        jaw_deg = 58.0 - (thr_pct / 100.0) * 78.0
        th_horn_deg, (th_hx, th_hz), th_rod_ang = solve_throttle_ik(jaw_deg)
        for ch in th_channels:
            ch["jaw"].rotation_euler = (0.0, math.radians(jaw_deg), 0.0)
            ch["jaw"].keyframe_insert("rotation_euler", frame=fi)

            ch["horn"].rotation_euler = (0.0, math.radians(-th_horn_deg), 0.0)
            ch["horn"].keyframe_insert("rotation_euler", frame=fi)

            ch["rod"].location = (th_hx * 0.001, 0.0, th_hz * 0.001)
            ch["rod"].rotation_euler = (0.0, math.radians(-th_rod_ang), 0.0)
            ch["rod"].keyframe_insert("location", frame=fi)
            ch["rod"].keyframe_insert("rotation_euler", frame=fi)

        # Exhaust Plumes (M1 launch + M2 gimballed main / supersonic 18-20% bleed / radial spill!)
        fm1 = fr["f_m1"]
        if fm1 > 10.0:
            s_l = 0.8 + fm1 / 750.0
            s_w = 0.9 + fm1 / 4500.0
            flick = 1.0 + 0.06 * math.sin(fi * 1.9)
            flame_m1_outer.scale = (s_w, s_w, s_l * flick)
            flame_m1_core.scale = (s_w * 0.9, s_w * 0.9, s_l * 0.95)
        else:
            flame_m1_outer.scale = (0.0001, 0.0001, 0.0001)
            flame_m1_core.scale = (0.0001, 0.0001, 0.0001)
        flame_m1_outer.keyframe_insert("scale", frame=fi)
        flame_m1_core.keyframe_insert("scale", frame=fi)

        f2r = fr["f_m2_raw"]
        f2a = fr["f_m2_actual"]
        flick2 = 1.0 + 0.08 * math.sin(fi * 2.7)
        if f2r > 2.0 and f2a > 1.0:
            is_bleed = thr_pct < 6.0
            if not is_bleed:
                sm_l = (0.28 + f2a / 155.0) * flick2
                sm_w = 0.75 + 0.55 * (f2a / 340.0)
                flame_m2_main.scale = (sm_w, sm_w, sm_l)
                flame_m2_core.scale = (sm_w * 0.85, sm_w * 0.85, sm_l * 0.9)
                flame_m2_bleed.scale = (0.0001, 0.0001, 0.0001)
                # Radial spill scales with (1 - thr_pct/100) * f2r!
                sp_frac = max(0.0, 1.0 - thr_pct / 100.0) * (f2r / 220.0)
                if sp_frac > 0.06:
                    flame_spill_py.scale = (0.5 + 0.6*sp_frac, 0.5 + 0.6*sp_frac, (0.35 + 1.2*sp_frac) * flick2)
                    flame_spill_ny.scale = (0.5 + 0.6*sp_frac, 0.5 + 0.6*sp_frac, (0.35 + 1.2*sp_frac) * flick2)
                else:
                    flame_spill_py.scale = (0.0001, 0.0001, 0.0001)
                    flame_spill_ny.scale = (0.0001, 0.0001, 0.0001)
                plume_lt_d.energy = 14.0 * (f2a / 220.0) * flick2
                plume_lt_d.color = (0.55, 0.82, 1.0)
            else:
                # 0% THROTTLE JAWS CLAMPED SHUT -> CRIMSON 18-20% SUPERSONIC BLEED + SIDE SPILL!
                flame_m2_main.scale = (0.0001, 0.0001, 0.0001)
                flame_m2_core.scale = (0.0001, 0.0001, 0.0001)
                sb_l = (0.30 + (f2a / 35.0) * 0.85) * flick2
                flame_m2_bleed.scale = (0.85, 0.85, sb_l)
                sp_l = (0.45 + (f2r / 140.0) * 1.1) * flick2
                flame_spill_py.scale = (0.85, 0.85, sp_l)
                flame_spill_ny.scale = (0.85, 0.85, sp_l)
                plume_lt_d.energy = 11.0 * (f2r / 100.0) * flick2
                plume_lt_d.color = (1.0, 0.28, 0.10)
        else:
            for fl_o in (flame_m2_main, flame_m2_core, flame_m2_bleed, flame_spill_py, flame_spill_ny):
                fl_o.scale = (0.0001, 0.0001, 0.0001)
            plume_lt_d.energy = 0.0

        for fl_o in (flame_m2_main, flame_m2_core, flame_m2_bleed, flame_spill_py, flame_spill_ny):
            fl_o.keyframe_insert("scale", frame=fi)
        plume_lt_d.keyframe_insert("energy", frame=fi)
        plume_lt_d.keyframe_insert("color", frame=fi)

        # Dynamic 3rd-Person Camera Framing
        st = fr["state"]
        hf = fr["h_foot_agl"]
        p_vec = mathutils.Vector((px, py, pz))
        if st == "LAUNCH" and pz < 18.0:
            c_pos = mathutils.Vector((6.8, -7.2, 2.6))
            c_tgt = mathutils.Vector((px, py, max(1.4, pz)))
        elif st == "LAUNCH":
            c_pos = p_vec + mathutils.Vector((7.5, -8.5, -1.8))
            c_tgt = p_vec
        elif st == "APOGEE_STAGE_FLIP":
            c_pos = p_vec + mathutils.Vector((6.2, -6.8, 1.4))
            c_tgt = p_vec
        elif st in ("HOVERSLAM_PID", "TERMINAL_HOVER_SETTLE", "BLEED_SHUTOFF_SETTLE", "LANDED") and hf < 20.0:
            # Hero pad touchdown camera showing full rocket, 58-deg legs, bullseye rings, and bleed plume!
            c_pos = mathutils.Vector((px + 5.2, py - 5.8, max(1.6, pz * 0.65 + 1.2)))
            c_tgt = mathutils.Vector((px, py, max(1.05, pz)))
        else:
            # Smooth chase during coast & 900 m aero wing-flap glide return
            c_pos = p_vec + mathutils.Vector((6.0, -6.6, 0.8))
            c_tgt = p_vec

        cam3_o.location = c_pos
        cam3_o.rotation_euler = (c_tgt - c_pos).to_track_quat("-Z", "Y").to_euler()
        cam3_o.keyframe_insert("location", frame=fi)
        cam3_o.keyframe_insert("rotation_euler", frame=fi)

    # EEVEE Fast Hardware/Software Render Setup
    try:
        scene.render.engine = "BLENDER_EEVEE_NEXT"
    except TypeError:
        scene.render.engine = "BLENDER_EEVEE"
    if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = 12

    bpy.ops.wm.save_as_mainfile(filepath=BLEND_OUT)
    print(f"SAVED_BLEND: {BLEND_OUT} ({TOTAL_FRAMES} frames)")


# ==============================================================================
# Execute Requested Mode: preview | render_3p | render_bay
# ==============================================================================
cam3_o = bpy.data.objects["Cam_3rdPerson"]
cam_bay_o = bpy.data.objects["Cam_TVCBay_Internal"]

if MODE == "preview":
    scene.render.resolution_x = 960
    scene.render.resolution_y = 540
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"

    # Find key milestone frames automatically from telemetry!
    def find_frame(pred, default=1):
        for i, fr in enumerate(frames, start=1):
            if pred(fr):
                return i
        return default

    f_launch = find_frame(lambda fr: fr["t"] >= 0.8)
    f_flip = find_frame(lambda fr: fr["state"] == "APOGEE_STAGE_FLIP" and fr["t"] >= summary["stage_time_s"] + 0.9)
    f_hoverslam = find_frame(lambda fr: fr["state"] == "HOVERSLAM_PID" and abs(fr["tvc_deg"][0]) + abs(fr["tvc_deg"][1]) > 6.5)
    f_hover = find_frame(lambda fr: fr["state"] == "TERMINAL_HOVER_SETTLE" and fr["throttle_pct"] < 45.0)
    f_bleed = find_frame(lambda fr: fr["state"] == "BLEED_SHUTOFF_SETTLE" and fr["throttle_pct"] < 2.0 and fr["f_m2_actual"] > 5.0)
    f_landed = TOTAL_FRAMES

    shots = [
        (cam3_o, f_launch, "prev_3p_1_launch.png"),
        (cam3_o, f_flip, "prev_3p_2_apogee_flip.png"),
        (cam3_o, f_bleed, "prev_3p_3_bleed_touchdown.png"),
        (cam_bay_o, f_hoverslam, "prev_bay_1_max_gimbal.png"),
        (cam_bay_o, f_hover, "prev_bay_2_mid_throttle.png"),
        (cam_bay_o, f_bleed, "prev_bay_3_bleed_shutoff.png"),
    ]
    for cam, fnum, fname in shots:
        scene.camera = cam
        scene.frame_set(fnum)
        scene.render.filepath = os.path.join(PREVIEW_DIR, fname)
        bpy.ops.render.render(write_still=True)
        fr = frames[fnum - 1]
        print(f"PREVIEW {fname} (frame {fnum}, T+{fr['t']:.2f}s, {fr['state']}, tvc={fr['tvc_deg']}, thr={fr['throttle_pct']}%, f2a={fr['f_m2_actual']}N)")

elif MODE == "render_3p":
    # Full 3rd-person mission video: smart condensed timeline OR 1:1?
    # Render 1:1 real-time for all action segments and 4x glide timelapse? NO — pure Blender frame_step=1 is 1:1 real-time!
    scene.camera = cam3_o
    scene.render.resolution_x = 960
    scene.render.resolution_y = 540
    scene.render.resolution_percentage = 100
    if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = 8
    scene.frame_start = 1
    scene.frame_end = TOTAL_FRAMES
    scene.frame_step = 1
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "VIDEO"
    scene.render.image_settings.file_format = "FFMPEG"
    scene.render.ffmpeg.format = "MPEG4"
    scene.render.ffmpeg.codec = "H264"
    scene.render.ffmpeg.constant_rate_factor = "MEDIUM"
    scene.render.filepath = os.path.join(MEDIA_DIR, "nihilo_1_simunimation_3rd_person.mp4")
    bpy.ops.render.render(animation=True)
    print("DONE_RENDER_3P")

elif MODE == "render_bay":
    # Internal TVC bay video: full active landing bay sequence (T+106.5s -> T+116.78s = 10.3 s @ 24fps):
    # final glide -> 58 deg leg deploy -> K185W ignition -> full v6.1 swivel-turret + Cardan gimbal
    # + 2-jaw throttling + 19.22% crimson bleed shutoff + upright pad touchdown!
    scene.camera = cam_bay_o
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 720
    scene.render.resolution_percentage = 100
    if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
        scene.eevee.taa_render_samples = 16
    f_start = next((i for i, fr in enumerate(frames, start=1) if fr["t"] >= 106.5), 1)
    scene.frame_start = f_start
    scene.frame_end = TOTAL_FRAMES
    scene.frame_step = 1
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "VIDEO"
    scene.render.image_settings.file_format = "FFMPEG"
    scene.render.ffmpeg.format = "MPEG4"
    scene.render.ffmpeg.codec = "H264"
    scene.render.ffmpeg.constant_rate_factor = "HIGH"
    scene.render.filepath = os.path.join(MEDIA_DIR, "nihilo_1_simunimation_tvc_bay.mp4")
    bpy.ops.render.render(animation=True)
    print(f"DONE_RENDER_BAY frames {f_start}..{TOTAL_FRAMES}")
