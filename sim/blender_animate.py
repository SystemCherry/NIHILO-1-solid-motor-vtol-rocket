import json
import math
import os
import bpy
import mathutils

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
JSON_PATH = os.path.join(ROOT, "data", "latest_flight.json")
BLEND_OUT = os.path.join(ROOT, "cad", "mother_rocket_simunimation.blend")
MEDIA_DIR = os.path.join(ROOT, "media")
MP4_OUT = os.path.join(MEDIA_DIR, "vtol_simunimation.mp4")
os.makedirs(MEDIA_DIR, exist_ok=True)

with open(JSON_PATH, "r", encoding="utf-8") as f:
    sim = json.load(f)

summary = sim["summary"]
frames = sim["frames"]
TOTAL_FRAMES = len(frames)

scene = bpy.context.scene
col = bpy.context.collection

for obj in list(bpy.data.objects):
    if (obj.type in ("CAMERA", "LIGHT")
        or obj.name.startswith("Stowed_Landing_Leg_")
        or obj.name.startswith("Ceramic_PWM_TVC_Paddle_")
        or obj.name.startswith("Fin_Flap_")):
        bpy.data.objects.remove(obj, do_unlink=True)


def mk_mat(name, rgba, metal=0.0, rough=0.45, emission=0.0):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = rgba
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Roughness"].default_value = rough
    if emission > 0:
        bsdf.inputs["Emission Color"].default_value = rgba
        bsdf.inputs["Emission Strength"].default_value = emission
    return m


def make_flame_mat(name, col_rgba, strength=22.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = col_rgba
    em.inputs["Strength"].default_value = strength
    nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
    return m


mat_carbon = mk_mat("Carbon_Struct", (0.08, 0.09, 0.10, 1.0), metal=0.1, rough=0.35)
mat_foot = mk_mat("Leg_Footpad", (0.22, 0.24, 0.26, 1.0), metal=0.6, rough=0.4)
mat_ceramic = mk_mat("Ceramic_Paddle", (0.94, 0.92, 0.86, 1.0), metal=0.0, rough=0.25)
mat_flap = mk_mat("Fin_Flap", (0.88, 0.30, 0.08, 1.0), metal=0.1, rough=0.40)
mat_sensor = mk_mat("Laser_Housing", (0.15, 0.15, 0.18, 1.0), metal=0.5, rough=0.35)

Z_PIVOT = 1.35
rocket_root = bpy.data.objects.new("Rocket_Root", None)
rocket_root.rotation_mode = "QUATERNION"
col.objects.link(rocket_root)

fairing_root = bpy.data.objects.new("Fairing_Root", None)
fairing_root.rotation_mode = "QUATERNION"
col.objects.link(fairing_root)

m1_root = bpy.data.objects.new("M1_Root", None)
m1_root.rotation_mode = "QUATERNION"
col.objects.link(m1_root)

for obj in list(bpy.data.objects):
    if obj.type != "MESH":
        continue
    for v in obj.data.vertices:
        v.co = obj.matrix_world @ v.co
    obj.matrix_world = mathutils.Matrix.Identity(4)
    obj.location = (0.0, 0.0, -Z_PIVOT)
    if obj.name == "Ejectable_Payload_Fairing":
        obj.parent = fairing_root
    elif obj.name in {"M1_Launch_Motor_75mm", "M1_Nozzle"}:
        obj.parent = m1_root
    else:
        obj.parent = rocket_root

leg_objs = []
for i in range(4):
    ang = i * math.pi * 0.5
    h = bpy.data.objects.new(f"Leg_Hinge_{i+1}", None)
    h.location = (0.084 * math.cos(ang), 0.084 * math.sin(ang), 2.040 - Z_PIVOT)
    h.rotation_euler = (0.0, 0.0, ang)
    h.parent = rocket_root
    col.objects.link(h)
    bpy.ops.mesh.primitive_cylinder_add(vertices=12, radius=0.008, depth=0.520, location=(0, 0, 0))
    leg = bpy.context.active_object
    leg.name = f"Landing_Leg_{i+1}"
    for v in leg.data.vertices:
        v.co.z += 0.260
    leg.data.materials.append(mat_carbon)
    leg.rotation_mode = "XYZ"
    leg.parent = h
    bpy.ops.mesh.primitive_cylinder_add(vertices=16, radius=0.026, depth=0.012, location=(0, 0, 0.520))
    pad_disk = bpy.context.active_object
    pad_disk.name = f"Footpad_{i+1}"
    pad_disk.data.materials.append(mat_foot)
    pad_disk.parent = leg
    leg_objs.append(leg)

paddle_objs = []
for i in range(4):
    ang = i * math.pi * 0.5 + math.pi * 0.25
    h = bpy.data.objects.new(f"Paddle_Hinge_{i+1}", None)
    h.location = (0.042 * math.cos(ang), 0.042 * math.sin(ang), 2.065 - Z_PIVOT)
    h.rotation_euler = (0.0, 0.0, ang)
    h.parent = rocket_root
    col.objects.link(h)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0))
    pd = bpy.context.active_object
    pd.name = f"Ceramic_Paddle_{i+1}"
    for v in pd.data.vertices:
        v.co.x *= 0.012
        v.co.y *= 0.028
        v.co.z = (v.co.z + 0.5) * 0.042
    pd.data.materials.append(mat_ceramic)
    pd.rotation_mode = "XYZ"
    pd.parent = h
    paddle_objs.append(pd)

flap_objs = []
for i in range(4):
    ang = i * math.pi * 0.5
    h = bpy.data.objects.new(f"Flap_Hinge_{i+1}", None)
    h.location = (0.175 * math.cos(ang), 0.175 * math.sin(ang), 0.030 - Z_PIVOT)
    h.rotation_euler = (0.0, 0.0, ang)
    h.parent = rocket_root
    col.objects.link(h)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0))
    fl = bpy.context.active_object
    fl.name = f"Fin_Flap_{i+1}"
    for v in fl.data.vertices:
        v.co.x *= 0.14
        v.co.y *= 0.010
        v.co.z *= 0.032
    fl.data.materials.append(mat_flap)
    fl.rotation_mode = "XYZ"
    fl.parent = h
    flap_objs.append(fl)

bpy.ops.mesh.primitive_cylinder_add(vertices=16, radius=0.014, depth=0.022, location=(0.056, 0.0, 2.055 - Z_PIVOT))
sens = bpy.context.active_object
sens.name = "Bottom_Laser_Sensor"
sens.data.materials.append(mat_sensor)
sens.parent = rocket_root

bpy.ops.mesh.primitive_cylinder_add(vertices=8, radius=0.004, depth=1.0, location=(0.056, 0.0, 2.066 - Z_PIVOT))
laser_beam = bpy.context.active_object
laser_beam.name = "Laser_Sensor_Beam"
for v in laser_beam.data.vertices:
    v.co.z += 0.5
laser_beam.data.materials.append(make_flame_mat("Mat_Laser", (1.0, 0.12, 0.12, 1.0), 10.0))
laser_beam.parent = rocket_root

bpy.ops.mesh.primitive_cone_add(vertices=20, radius1=0.072, radius2=0.010, depth=1.0)
flame_m1 = bpy.context.active_object
flame_m1.name = "Flame_M1"
for v in flame_m1.data.vertices:
    v.co.z = -(v.co.z + 0.5)
flame_m1.location = (0.0, 0.0, -0.045 - Z_PIVOT)
flame_m1.data.materials.append(make_flame_mat("Mat_Flame_M1", (1.0, 0.62, 0.18, 1.0), 22.0))
flame_m1.parent = rocket_root

bpy.ops.mesh.primitive_cone_add(vertices=20, radius1=0.064, radius2=0.010, depth=1.0)
flame_m2 = bpy.context.active_object
flame_m2.name = "Flame_M2"
for v in flame_m2.data.vertices:
    v.co.z = v.co.z + 0.5
flame_m2.location = (0.0, 0.0, 2.075 - Z_PIVOT)
flame_m2.data.materials.append(make_flame_mat("Mat_Flame_M2", (1.0, 0.80, 0.30, 1.0), 26.0))
flame_m2.parent = rocket_root

bpy.ops.mesh.primitive_plane_add(size=1600.0, location=(0, 0, -0.082))
ground = bpy.context.active_object
ground.data.materials.append(mk_mat("Ground_Mat", (0.20, 0.22, 0.19, 1.0), rough=0.95))

bpy.ops.mesh.primitive_cylinder_add(vertices=64, radius=8.0, depth=0.080, location=(0, 0, -0.040))
pad = bpy.context.active_object
pad.data.materials.append(mk_mat("Pad_Mat", (0.27, 0.29, 0.31, 1.0), rough=0.85))


def add_flat_ring(name, r_in, r_out, z_top, mat):
    bpy.ops.mesh.primitive_torus_add(major_radius=0.5*(r_in + r_out), minor_radius=0.5*(r_out - r_in), major_segments=64, minor_segments=12, location=(0, 0, z_top))
    rg = bpy.context.active_object
    rg.scale = (1.0, 1.0, 0.08)
    rg.name = name
    rg.data.materials.append(mat)


add_flat_ring("Pad_Ring_5m", 4.90, 5.10, 0.002, mk_mat("Ring_White", (0.88, 0.90, 0.92, 1.0), rough=0.6))
add_flat_ring("Pad_Ring_2p5m", 2.40, 2.60, 0.002, mk_mat("Ring_Green", (0.14, 0.78, 0.34, 1.0), rough=0.5, emission=1.1))
add_flat_ring("Pad_Ring_1m", 0.92, 1.08, 0.002, mk_mat("Ring_Core", (0.18, 0.94, 0.40, 1.0), rough=0.4, emission=1.8))

world = bpy.data.worlds.new("SkyWorld")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes.get("Background")
bg.inputs["Color"].default_value = (0.34, 0.52, 0.76, 1.0)
bg.inputs["Strength"].default_value = 0.85

sun_d = bpy.data.lights.new("Sun", type="SUN")
sun_d.energy = 3.5
sun_o = bpy.data.objects.new("Sun", sun_d)
sun_o.rotation_euler = (math.radians(48), math.radians(15), math.radians(-35))
col.objects.link(sun_o)

cam_d = bpy.data.cameras.new("ChaseCam")
cam_d.lens = 35
cam_d.clip_end = 15000.0
cam_o = bpy.data.objects.new("ChaseCam", cam_d)
col.objects.link(cam_o)
scene.camera = cam_o

scene.frame_start = 1
scene.frame_end = TOTAL_FRAMES
scene.render.fps = 24

for fi, fr in enumerate(frames, start=1):
    px, py, pz = fr["pos"]
    q_b = mathutils.Quaternion(fr["q"])
    pivot_w = mathutils.Vector((px, py, pz)) + q_b @ mathutils.Vector((0.0, 0.0, Z_PIVOT - fr["z_cg"]))
    rocket_root.location = pivot_w
    rocket_root.rotation_quaternion = q_b
    rocket_root.keyframe_insert("location", frame=fi)
    rocket_root.keyframe_insert("rotation_quaternion", frame=fi)

    for root_obj, sub in ((fairing_root, fr["fairing"]), (m1_root, fr["m1_case"])):
        if sub is None:
            root_obj.location = pivot_w
            root_obj.rotation_quaternion = q_b
        else:
            root_obj.location = mathutils.Vector(sub["pos"])
            root_obj.rotation_quaternion = mathutils.Quaternion(sub["q"])
        root_obj.keyframe_insert("location", frame=fi)
        root_obj.keyframe_insert("rotation_quaternion", frame=fi)

    leg_r = math.radians(fr["leg_deg"])
    for leg in leg_objs:
        leg.rotation_euler = (0.0, leg_r, 0.0)
        leg.keyframe_insert("rotation_euler", frame=fi)

    for i, pd in enumerate(paddle_objs):
        pd.rotation_euler = (0.0, math.radians(-fr["paddles"][i]), 0.0)
        pd.keyframe_insert("rotation_euler", frame=fi)

    fx, fy = fr["flaps"]
    for i, fl in enumerate(flap_objs):
        fl.rotation_euler = (0.0, math.radians(fx if i in (1, 3) else fy), 0.0)
        fl.keyframe_insert("rotation_euler", frame=fi)

    s_agl = fr["sensor_agl"]
    laser_beam.scale = (1.0, 1.0, max(0.02, s_agl + 0.38)) if (s_agl is not None and s_agl < 10.0 and fr["state"] != "LAUNCH") else (0.001, 0.001, 0.001)
    laser_beam.keyframe_insert("scale", frame=fi)

    fm1 = fr["f_m1"]
    flame_m1.scale = (1.0 + 0.0004 * fm1, 1.0 + 0.0004 * fm1, 0.45 + fm1 / 950.0) if fm1 > 5.0 else (0.001, 0.001, 0.001)
    flame_m1.keyframe_insert("scale", frame=fi)

    fm2_raw, feff = fr["f_m2_raw"], fr["f_m2_eff"]
    f_ax = abs(feff[2])
    if f_ax > 8.0 and fm2_raw > 8.0 and fr["state"] not in ("LANDED", "LANDING_CUTOFF_SETTLE"):
        s_w = 0.8 + 0.55 * (f_ax / max(1.0, fm2_raw))
        flame_m2.scale = (s_w, s_w, 0.22 + f_ax / 240.0)
        flame_m2.rotation_euler = (math.atan2(feff[1], max(10.0, f_ax)) * 1.4, math.atan2(-feff[0], max(10.0, f_ax)) * 1.4, 0.0)
    else:
        flame_m2.scale = (0.001, 0.001, 0.001)
        flame_m2.rotation_euler = (0.0, 0.0, 0.0)
    flame_m2.keyframe_insert("scale", frame=fi)
    flame_m2.keyframe_insert("rotation_euler", frame=fi)

    h_foot = fr["h_foot_agl"]
    if fr["state"] == "LAUNCH" and pz < 8.0:
        cam_pos, look_tgt = mathutils.Vector((5.8, -6.2, 2.0)), mathutils.Vector((0.0, 0.0, 1.4))
    elif h_foot < 4.0 and fr["state"] != "LAUNCH":
        cam_pos, look_tgt = mathutils.Vector((px + 4.8, py - 5.2, 1.35)), mathutils.Vector((px, py, max(0.95, pz)))
    elif fr["state"] == "DESCENT_FLIP":
        cam_pos, look_tgt = pivot_w + mathutils.Vector((7.5, -7.5, 1.5)), pivot_w
    else:
        cam_pos, look_tgt = pivot_w + mathutils.Vector((8.5, -9.0, 0.6)), pivot_w

    cam_o.location = cam_pos
    cam_o.rotation_euler = (look_tgt - cam_pos).to_track_quat("-Z", "Y").to_euler()
    cam_o.keyframe_insert("location", frame=fi)
    cam_o.keyframe_insert("rotation_euler", frame=fi)

try:
    scene.render.engine = "BLENDER_EEVEE_NEXT"
except TypeError:
    scene.render.engine = "BLENDER_EEVEE"

if hasattr(scene, "eevee") and hasattr(scene.eevee, "taa_render_samples"):
    scene.eevee.taa_render_samples = 8

scene.render.resolution_x = 854
scene.render.resolution_y = 480
scene.render.resolution_percentage = 100
bpy.ops.wm.save_as_mainfile(filepath=BLEND_OUT)

if hasattr(scene.render.image_settings, "media_type"):
    scene.render.image_settings.media_type = "VIDEO"
scene.render.image_settings.file_format = "FFMPEG"
scene.render.ffmpeg.format = "MPEG4"
scene.render.ffmpeg.codec = "H264"
scene.render.ffmpeg.constant_rate_factor = "MEDIUM"
scene.render.filepath = MP4_OUT
bpy.ops.render.render(animation=True)
