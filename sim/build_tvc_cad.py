import math
import os
import bpy
import bmesh
import mathutils

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_CAD = os.path.join(ROOT, "cad", "tvc_assembly")
OUT_MEDIA = os.path.join(ROOT, "media")
os.makedirs(OUT_CAD, exist_ok=True)
os.makedirs(OUT_MEDIA, exist_ok=True)

# Exact COTS & calculated dimensions (meters, nozzle exit plane at Z = 0.0, exhaust -> +Z)
R_MOTOR = 0.0270          # 54 mm OD AeroTech RMS-54/852 casing
L_MOTOR = 0.2113          # 211.3 mm case length
R_CLOSURE = 0.0286        # 57.2 mm 54AAC aft closure OD
R_NOZ_OD = 0.0252         # 50.4 mm (1.985 in) single-throat nozzle insert OD
R_THROAT = 0.0035         # 7.00 mm throat diameter
R_EXIT = 0.00975          # 19.50 mm exit diameter

R_HINGE = 0.0180          # 18.0 mm radial hinge offset
Z_HINGE = 0.0020          # +2.0 mm downstream of nozzle exit plane
R_HORN_PADDLE = 0.0240    # 24.0 mm rear shielded paddle horn
R_HORN_SERVO = 0.0140     # 14.0 mm 25T aluminum servo horn
R_SPLINE = 0.0420         # spline radial station
Z_SPLINE = -0.0560        # spline Z station on motor body
T_LINK = 0.0140           # tangential offset plane keeping pushrod completely straight

R_HULL_ID = 0.0930        # 186 mm inner hull radius
R_HULL_OD = 0.0950        # 190 mm outer hull radius
CLOSE_DEG = 58.0


def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    return bpy.context.scene, bpy.context.collection


def mk_mat(name, rgba, metal=0.0, rough=0.4, alpha=1.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = rgba
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Roughness"].default_value = rough
    if alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
    return m


def add_hollow_cyl(col, name, r_in, r_out, z0, z1, mat, verts=48):
    bm = bmesh.new()
    ob, ot, ib, it = [], [], [], []
    for i in range(verts):
        a = 2.0 * math.pi * i / verts
        ca, sa = math.cos(a), math.sin(a)
        ob.append(bm.verts.new((r_out * ca, r_out * sa, z0)))
        ot.append(bm.verts.new((r_out * ca, r_out * sa, z1)))
        ib.append(bm.verts.new((r_in * ca, r_in * sa, z0)))
        it.append(bm.verts.new((r_in * ca, r_in * sa, z1)))
    for i in range(verts):
        j = (i + 1) % verts
        bm.faces.new((ob[i], ob[j], ot[j], ot[i]))
        bm.faces.new((ib[j], ib[i], it[i], it[j]))
        bm.faces.new((ot[i], ot[j], it[j], it[i]))
        bm.faces.new((ib[i], ib[j], ob[j], ob[i]))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def build_single_throat_nozzle(col, mat):
    # Profile revolved around Z: OD=50.4mm, converging cone -> 7.0mm throat -> 15 deg diverging to 19.5mm exit at z=0
    profile = [
        (R_NOZ_OD, -0.045),
        (R_NOZ_OD, -0.004),
        (0.0170, 0.000),
        (R_EXIT, 0.000),
        (R_THROAT, -0.0233),
        (R_THROAT, -0.0263),
        (0.0145, -0.045),
    ]
    bm = bmesh.new()
    segs = 48
    rings = []
    for r, z in profile:
        rings.append([bm.verts.new((r * math.cos(2 * math.pi * i / segs), r * math.sin(2 * math.pi * i / segs), z)) for i in range(segs)])
    for k in range(len(rings)):
        kn = (k + 1) % len(rings)
        for i in range(segs):
            inext = (i + 1) % segs
            bm.faces.new((rings[k][i], rings[k][inext], rings[kn][inext], rings[kn][i]))
    me = bpy.data.meshes.new("SingleThroat_Graphite_Nozzle")
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new("SingleThroat_Graphite_Nozzle", me)
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def build_hinge_crown(col, mat):
    # Clamps onto 54AAC aft closure with 4 narrow double-shear clevis forks and 4 wide open 90-deg exhaust corridors
    parts = []
    ring = add_hollow_cyl(col, "Nozzle_Hinge_Crown_Ring", R_CLOSURE - 0.0005, R_CLOSURE + 0.0045, -0.020, -0.002, mat, 48)
    parts.append(ring)
    for i in range(4):
        ang = i * math.pi * 0.5
        for side in (-1, 1):
            t_off = side * 0.0075  # 15 mm inner gap for paddle carrier boss + dry bushings
            bm = bmesh.new()
            # Tapered arm rising from closure ring to hinge pin (r=18mm, z=+2mm)
            bmesh.ops.create_cube(bm, size=1.0)
            for v in bm.verts:
                v.co.x = (R_HINGE + 0.006) + (v.co.x * 0.020)
                v.co.y = t_off + (v.co.y * 0.0038)
                v.co.z = -0.005 + (v.co.z * 0.024)
            me = bpy.data.meshes.new(f"Clevis_Fork_{i+1}_{side}")
            bm.to_mesh(me)
            bm.free()
            fk = bpy.data.objects.new(me.name, me)
            fk.rotation_euler = (0, 0, ang)
            fk.data.materials.append(mat)
            col.objects.link(fk)
            parts.append(fk)
        # M4 double-shear hinge pin at (r=18.0mm, z=+2.0mm)
        bpy.ops.mesh.primitive_cylinder_add(vertices=16, radius=0.0022, depth=0.022, location=(R_HINGE, 0.0, Z_HINGE))
        pin = bpy.context.active_object
        pin.name = f"Hinge_Pin_M4_{i+1}"
        pin.rotation_euler = (math.pi * 0.5, 0.0, ang)
        pin.location = (R_HINGE * math.cos(ang), R_HINGE * math.sin(ang), Z_HINGE)
        pin.data.materials.append(mat)
        parts.append(pin)
    return parts


def build_servo_clamp_collar(col, mat):
    # Split 7075-Al clamp ring around 54 mm motor casing + 4 radial mounting gussets
    parts = [add_hollow_cyl(col, "Servo_Clamp_Collar_Ring", R_MOTOR, R_MOTOR + 0.0050, -0.094, -0.048, mat, 48)]
    for i in range(4):
        ang = i * math.pi * 0.5
        bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0))
        g = bpy.context.active_object
        g.name = f"Servo_Bracket_{i+1}"
        g.scale = (0.012, 0.024, 0.046)
        g.location = (0.036 * math.cos(ang), 0.036 * math.sin(ang), -0.071)
        g.rotation_euler = (0, 0, ang)
        g.data.materials.append(mat)
        parts.append(g)
    return parts


def build_graphite_paddle_mesh(name, mat):
    # 2-Zone Compound Clamshell Paddle in LOCAL hinge frame:
    # Hinge at (0,0,0), axis along local Y (tangential).
    # Rotating by -58 deg around Y swings tip inward to meet centerline (r=0, z=+14.5mm)!
    # Side flanks mitered to 45 deg so all 4 paddles form a tight 90-deg quadrant radial diverter!
    bm = bmesh.new()
    # Profile slices along local paddle axis (nearly vertical at 0 deg OPEN -> outside Ø19.5mm plume!)
    # When rotated by -58 deg around local Y, tip swings cleanly inward to centerline (r=0, z=+14.5mm)!
    slices = [
        (0.000,  0.000, 0.0095, 0.0060),  # Hinge root (r=18.0mm, z=+2.0mm)
        (0.001,  0.006, 0.0090, 0.0060),  # Outer edge clear of Ø19.5mm exit cone
        (0.000,  0.013, 0.0076, 0.0056),  # Concave radial-diverter bowl (R=14.5mm)
        (-0.002, 0.019, 0.0046, 0.0048),  # Tip oblique-shock TVC ramp (22 deg entry)
        (-0.004, 0.0235, 0.0012, 0.0032), # Mitered apex tip meeting neighbors at r=0 when closed!
    ]
    rings = []
    for xf, zf, hw, tb in slices:
        # 4-corner cross section with beveled back wall (45-deg miter tapers width at front!)
        hw_front = max(0.0008, hw * 0.82)
        v0 = bm.verts.new((xf, -hw_front, zf))       # front inner-left
        v1 = bm.verts.new((xf, +hw_front, zf))       # front inner-right
        v2 = bm.verts.new((xf + tb, +hw, zf - 0.0025)) # back outer-right
        v3 = bm.verts.new((xf + tb, -hw, zf - 0.0025)) # back outer-left
        rings.append((v0, v1, v2, v3))
    for k in range(len(rings) - 1):
        r0, r1 = rings[k], rings[k + 1]
        for j in range(4):
            jn = (j + 1) % 4
            bm.faces.new((r0[j], r0[jn], r1[jn], r1[j]))
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    obj.data.materials.append(mat)
    return obj


def build_carrier_shoe(col, mat, idx, parent):
    # External 316-SS carrier shoe cradling back of graphite paddle + shielded 24mm rear horn!
    bm = bmesh.new()
    # Spine plate + hinge boss + rear horn arm at t = T_LINK
    bmesh.ops.create_cube(bm, size=1.0, matrix=mathutils.Matrix.Translation((0.0055, 0.0, 0.006)) @ mathutils.Matrix.Diagonal((0.0035, 0.013, 0.016, 1.0)))
    bmesh.ops.create_cube(bm, size=1.0, matrix=mathutils.Matrix.Translation((R_HORN_PADDLE * 0.5, T_LINK, -0.001)) @ mathutils.Matrix.Diagonal((R_HORN_PADDLE, 0.004, 0.007, 1.0)))
    bmesh.ops.create_cone(bm, cap_ends=True, segments=16, radius1=0.0045, radius2=0.0045, depth=0.013,
                          matrix=mathutils.Matrix.Rotation(math.pi * 0.5, 4, 'X'))
    me = bpy.data.meshes.new(f"SS316_Carrier_Shoe_{idx}")
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(me.name, me)
    obj.data.materials.append(mat)
    obj.parent = parent
    col.objects.link(obj)
    return obj


def build_servo_unit(col, mat_body, mat_horn, idx, ang):
    # DS3235 PRO: 40.0 x 20.0 x 38.5 mm, body mounted radially on motor clamp collar
    h = bpy.data.objects.new(f"Servo_Mount_{idx}", None)
    h.location = (R_SPLINE * math.cos(ang), R_SPLINE * math.sin(ang), Z_SPLINE)
    h.rotation_euler = (0.0, 0.0, ang)
    col.objects.link(h)

    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.008, 0.0, -0.012))
    body = bpy.context.active_object
    body.name = f"DS3235_Pro_Servo_{idx}"
    body.scale = (0.0385, 0.0200, 0.0400)
    body.data.materials.append(mat_body)
    body.parent = h

    # 25T aluminum servo horn extending radially outward at t = T_LINK
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(R_HORN_SERVO * 0.5, T_LINK, 0.0))
    horn = bpy.context.active_object
    horn.name = f"Al_25T_Horn_{idx}"
    horn.scale = (R_HORN_SERVO + 0.004, 0.0035, 0.0065)
    horn.data.materials.append(mat_horn)
    horn.parent = h
    return h, horn


def connect_pushrod(col, mat_rod, mat_link, p0, p1, name):
    vec = p1 - p0
    mid = (p0 + p1) * 0.5
    bpy.ops.mesh.primitive_cylinder_add(vertices=12, radius=0.0016, depth=vec.length, location=mid)
    rod = bpy.context.active_object
    rod.name = name
    rod.rotation_euler = vec.to_track_quat('Z', 'Y').to_euler()
    rod.data.materials.append(mat_rod)
    for k, pt in enumerate((p0, p1)):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=12, ring_count=8, radius=0.0030, location=pt)
        bl = bpy.context.active_object
        bl.name = f"{name}_BallLink_{k+1}"
        bl.data.materials.append(mat_link)
    return rod


def build_assembly(pose_angles_deg):
    scene, col = reset_scene()

    mat_motor   = mk_mat("Anodized_Al_54mm", (0.14, 0.16, 0.20, 1.0), metal=0.85, rough=0.30)
    mat_alu     = mk_mat("Al7075_Bracket",   (0.74, 0.78, 0.82, 1.0), metal=0.90, rough=0.26)
    mat_ss      = mk_mat("SS304_Hardware",   (0.66, 0.68, 0.70, 1.0), metal=0.92, rough=0.28)
    mat_graph   = mk_mat("Isostatic_Graphite",(0.10, 0.10, 0.11, 1.0), metal=0.18, rough=0.52)
    mat_servo   = mk_mat("DS3235_RedAlu",    (0.62, 0.12, 0.12, 1.0), metal=0.70, rough=0.32)
    mat_horn    = mk_mat("Horn_GoldAlu",     (0.85, 0.62, 0.18, 1.0), metal=0.85, rough=0.28)
    mat_hull    = mk_mat("Hull_190mm_Ghost", (0.75, 0.85, 0.96, 1.0), metal=0.10, rough=0.30, alpha=0.22)

    # Core static hardware
    add_hollow_cyl(col, "AeroTech_RMS54_852_Case", 0.023, R_MOTOR, -L_MOTOR, -0.012, mat_motor, 48)
    add_hollow_cyl(col, "Aft_Closure_54AAC", 0.022, R_CLOSURE, -0.022, 0.000, mat_motor, 48)
    noz = build_single_throat_nozzle(col, mat_graph)
    crown_parts = build_hinge_crown(col, mat_ss)
    collar_parts = build_servo_clamp_collar(col, mat_alu)

    # Reference 190 mm mother-rocket hull ring
    add_hollow_cyl(col, "Hull_190mm_Ghost_Ring", R_HULL_ID, R_HULL_OD, -0.105, -0.005, mat_hull, 64)

    paddle_sample = None
    carrier_sample = None
    for i, p_deg in enumerate(pose_angles_deg):
        ang = i * math.pi * 0.5
        hinge = bpy.data.objects.new(f"Paddle_Hinge_{i+1}", None)
        hinge.location = (R_HINGE * math.cos(ang), R_HINGE * math.sin(ang), Z_HINGE)
        hinge.rotation_euler = (0.0, -math.radians(p_deg), ang)
        col.objects.link(hinge)

        pd = build_graphite_paddle_mesh(f"Isostatic_Graphite_Paddle_{i+1}", mat_graph)
        pd.parent = hinge
        col.objects.link(pd)
        cs = build_carrier_shoe(col, mat_ss, i + 1, hinge)
        if i == 0:
            paddle_sample, carrier_sample = pd, cs

        sh, horn = build_servo_unit(col, mat_servo, mat_horn, i + 1, ang)
        # Update matrix so exact world ball-link endpoints align perfectly!
        bpy.context.view_layer.update()
        p_paddle_ear = hinge.matrix_world @ mathutils.Vector((R_HORN_PADDLE, T_LINK, -0.001))
        # Match servo horn rotation roughly via 1.714x lever ratio
        s_rot_deg = p_deg * 1.15
        horn.rotation_euler = (0.0, -math.radians(s_rot_deg * 0.45), 0.0)
        bpy.context.view_layer.update()
        p_servo_ear = sh.matrix_world @ (mathutils.Matrix.Rotation(-math.radians(s_rot_deg * 0.45), 4, 'Y') @ mathutils.Vector((R_HORN_SERVO, T_LINK, 0.0)))
        connect_pushrod(col, mat_ss, mat_horn, p_servo_ear, p_paddle_ear, f"SS304_Pushrod_M3_{i+1}")

    # Studio lighting
    world = bpy.data.worlds.new("Studio")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.11, 0.14, 0.18, 1.0)
    bg.inputs["Strength"].default_value = 0.85

    for lpos, energy in [((0.25, -0.25, 0.25), 14.0), ((-0.25, -0.15, 0.10), 8.0), ((0.0, 0.25, 0.15), 9.0)]:
        ld = bpy.data.lights.new("L", type="AREA")
        ld.energy = energy
        ld.size = 0.25
        lo = bpy.data.objects.new("L", ld)
        lo.location = lpos
        lo.rotation_euler = (mathutils.Vector((0.0, 0.0, -0.02)) - lo.location).to_track_quat('-Z', 'Y').to_euler()
        col.objects.link(lo)

    cam_d = bpy.data.cameras.new("Cam")
    cam_d.lens = 50
    cam_o = bpy.data.objects.new("Cam", cam_d)
    col.objects.link(cam_o)
    scene.camera = cam_o

    try:
        scene.render.engine = "BLENDER_EEVEE_NEXT"
    except TypeError:
        scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 960
    scene.render.resolution_y = 720
    scene.render.image_settings.file_format = "PNG"
    return scene, cam_o, noz, crown_parts, collar_parts, paddle_sample, carrier_sample


def aim_and_render(scene, cam_o, pos, target, out_png):
    cam_o.location = pos
    cam_o.rotation_euler = (mathutils.Vector(target) - cam_o.location).to_track_quat('-Z', 'Y').to_euler()
    scene.render.filepath = out_png
    bpy.ops.render.render(write_still=True)


def export_selected_stl(objs, path):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True)


# --- Pose 1: Open / TVC pose (Paddle 1 pitched 30 deg for TVC, others 0 deg fully open!) ---
scene, cam_o, noz, crown_parts, collar_parts, pd0, cs0 = build_assembly([30.0, 0.0, 0.0, 0.0])
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_CAD, "m2_tvc_system.blend"))
bpy.ops.export_scene.gltf(filepath=os.path.join(OUT_CAD, "m2_tvc_open.glb"), export_format="GLB")
export_selected_stl([noz], os.path.join(OUT_CAD, "single_throat_54mm_nozzle.stl"))
export_selected_stl(crown_parts, os.path.join(OUT_CAD, "ss304_nozzle_hinge_crown.stl"))
export_selected_stl(collar_parts, os.path.join(OUT_CAD, "al7075_servo_clamp_collar.stl"))
export_selected_stl([pd0], os.path.join(OUT_CAD, "graphite_paddle.stl"))
export_selected_stl([cs0], os.path.join(OUT_CAD, "ss316_paddle_carrier.stl"))

aim_and_render(scene, cam_o, (0.16, -0.17, 0.065), (0.0, 0.0, -0.025), os.path.join(OUT_MEDIA, "tvc_1_open_tvc_pose.png"))
aim_and_render(scene, cam_o, (0.0, -0.01, 0.34), (0.0, 0.0, -0.02), os.path.join(OUT_MEDIA, "tvc_3_hull_clearance_top.png"))

# --- Pose 2: Full Clamp-Shut Radial Diverter pose (All 4 paddles at 58 deg) ---
scene2, cam_o2, *_ = build_assembly([CLOSE_DEG, CLOSE_DEG, CLOSE_DEG, CLOSE_DEG])
bpy.ops.export_scene.gltf(filepath=os.path.join(OUT_CAD, "m2_tvc_closed.glb"), export_format="GLB")
aim_and_render(scene2, cam_o2, (0.11, -0.12, 0.075), (0.0, 0.0, 0.005), os.path.join(OUT_MEDIA, "tvc_2_closed_diverter_pose.png"))
print("TVC_CAD_DONE")
