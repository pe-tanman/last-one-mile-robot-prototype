"""Detailed 3D model of the Go2 Courier in Blender: Unitree's Go2 meshes (from unitree_mujoco, posed by MuJoCo)
plus a part-by-part model of the belt-floor cargo module, its rear gate / ramp / hatch mechanism.

  python3 blender_go2_courier.py            # needs `pip install bpy`; writes ../out/go2/*.png, go2_courier.blend, go2_courier.glb
Dimensions come from go2_courier.MOD, the same numbers the simulation validated.
"""
import os, sys, math
import numpy as np
import bpy
from mathutils import Matrix, Vector
from bpy_extras.object_utils import world_to_camera_view

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mujoco
import go2_courier as G

OUT = os.path.join(HERE, "..", "out", "go2")
os.makedirs(OUT, exist_ok=True)
M = G.MOD


# ---------------------------------------------------------------- materials
def mat(name, rgb, rough=0.5, metal=0.0, transmission=0.0, emission=None, alpha=1.0, ior=1.45, coat=0.0):
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*rgb, 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    for key in ("Transmission Weight", "Transmission"):
        if key in b.inputs:
            b.inputs[key].default_value = transmission; break
    if "IOR" in b.inputs:
        b.inputs["IOR"].default_value = ior
    for key in ("Coat Weight", "Clearcoat"):
        if key in b.inputs and coat:
            b.inputs[key].default_value = coat; break
    if emission is not None:
        for key in ("Emission Color", "Emission"):
            if key in b.inputs:
                b.inputs[key].default_value = (*emission, 1); break
        if "Emission Strength" in b.inputs:
            b.inputs["Emission Strength"].default_value = 6.0
    if alpha < 1:
        b.inputs["Alpha"].default_value = alpha
    return m


def materials():
    return dict(
        go2_white=mat("Go2 shell (white PC/ABS)", (0.82, 0.83, 0.84), 0.32, coat=0.3),
        go2_gray=mat("Go2 leg cover (gray)", (0.36, 0.38, 0.43), 0.45, 0.2),
        go2_black=mat("Go2 black plastic", (0.025, 0.025, 0.028), 0.55),
        go2_metal=mat("Go2 aluminium", (0.80, 0.82, 0.84), 0.32, 1.0),
        alu=mat("6063 extrusion, clear anodized", (0.78, 0.79, 0.80), 0.3, 1.0),
        alu_dark=mat("Aluminium, black anodized", (0.05, 0.05, 0.055), 0.35, 0.9),
        graphite=mat("Powder coat, graphite", (0.06, 0.065, 0.07), 0.62),
        orange=mat("Powder coat, safety orange", (0.90, 0.33, 0.05), 0.42, coat=0.2),
        pc=mat("Polycarbonate window, smoke", (0.55, 0.62, 0.66), 0.04, transmission=0.92, ior=1.58),
        uhmw=mat("UHMW-PE slide face", (0.90, 0.90, 0.87), 0.38),
        rubber=mat("EPDM rubber", (0.02, 0.02, 0.022), 0.88),
        belt=mat("PU belt, black, fine texture", (0.03, 0.03, 0.035), 0.7),
        steel=mat("Stainless fasteners", (0.72, 0.72, 0.74), 0.25, 1.0),
        led=mat("LED status bar", (0.05, 0.9, 0.85), 0.2, emission=(0.1, 1.0, 0.9)),
        lens=mat("Sensor lens", (0.01, 0.01, 0.02), 0.05, coat=1.0),
        pcb=mat("PCB, green", (0.05, 0.25, 0.12), 0.5),
        copper=mat("Cable, orange sheath", (0.85, 0.35, 0.08), 0.5),
        cardboard=mat("Corrugated cardboard", (0.62, 0.45, 0.28), 0.85),
        tape=mat("Packing tape", (0.78, 0.66, 0.44), 0.3),
        label=mat("Shipping label", (0.95, 0.95, 0.93), 0.6),
        floor=mat("Studio floor", (0.55, 0.56, 0.57), 0.55),
        concrete=mat("Porch concrete", (0.66, 0.64, 0.60), 0.85),
        mat_door=mat("Coir door mat", (0.30, 0.20, 0.12), 0.95),
        brick=mat("Brick", (0.50, 0.26, 0.20), 0.9),
        door=mat("Door, painted", (0.20, 0.08, 0.07), 0.45, coat=0.4),
    )


# ---------------------------------------------------------------- geometry helpers
COL = {}


def collection(name):
    if name not in COL:
        c = bpy.data.collections.new(name); bpy.context.scene.collection.children.link(c); COL[name] = c
    return COL[name]


def _link(obj, coll):
    for c in obj.users_collection:
        c.objects.unlink(obj)
    collection(coll).objects.link(obj)


def box(name, center, size, material, frame=Matrix(), bevel=0.0015, coll="cargo module", rot=None, segments=2):
    bpy.ops.mesh.primitive_cube_add(size=1)
    o = bpy.context.object; o.name = name
    o.scale = Vector(size)
    bpy.ops.object.transform_apply(scale=True)
    o.matrix_world = frame @ Matrix.Translation(Vector(center)) @ (rot or Matrix())
    if bevel > 0:
        b = o.modifiers.new("bevel", "BEVEL"); b.width = bevel; b.segments = segments; b.limit_method = "ANGLE"
    o.data.materials.append(material)
    _link(o, coll)
    return o


def cyl(name, center, radius, length, axis, material, frame=Matrix(), coll="cargo module", verts=48, bevel=0.0008):
    bpy.ops.mesh.primitive_cylinder_add(radius=radius, depth=length, vertices=verts)
    o = bpy.context.object; o.name = name
    rot = {"x": Matrix.Rotation(math.pi / 2, 4, "Y"), "y": Matrix.Rotation(math.pi / 2, 4, "X"), "z": Matrix()}[axis]
    o.matrix_world = frame @ Matrix.Translation(Vector(center)) @ rot
    if bevel > 0:
        b = o.modifiers.new("bevel", "BEVEL"); b.width = bevel; b.segments = 2; b.limit_method = "ANGLE"
    for p in o.data.polygons:
        p.use_smooth = True
    o.data.materials.append(material)
    _link(o, coll)
    return o


def bolt(name, center, axis, frame, mats, r=0.0025, coll="cargo module"):
    return cyl(name, center, r, 0.0025, axis, mats["steel"], frame, coll, verts=6, bevel=0.0004)


def extrusion(name, p0, p1, mats, frame, s=0.02, coll="cargo module"):
    """20x20 mm T-slot aluminium extrusion between two points (axis-aligned), with dark slot inlays on its 4 faces."""
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0; c = (p0 + p1) / 2
    ax = max(range(3), key=lambda i: abs(d[i]))
    size = [s, s, s]; size[ax] = abs(d[ax])
    parts = [box(name, c, size, mats["alu"], frame, 0.0012, coll)]
    for k in range(3):
        if k == ax:
            continue
        for sgn in (1, -1):
            off = [0, 0, 0]; off[k] = sgn * s / 2
            sz = [0.0062, 0.0062, 0.0062]; sz[ax] = abs(d[ax]) - 0.004; sz[k] = 0.001
            parts.append(box(f"{name} slot", c + Vector(off), sz, mats["alu_dark"], frame, 0.0, coll))
    return parts


# ---------------------------------------------------------------- the Go2 from MuJoCo
def go2_pose(height=0.27, pitch=0.0, gate=0.0, hatch=0.0, ext=0.0, base_xy=(0, 0), yaw=0.0):
    d_, a_, _, _ = G.go2_parts()
    xml = f'<mujoco>{G.model_header(d_, a_)}<worldbody>{G.robot_xml((base_xy[0], base_xy[1], height), yaw)}</worldbody><actuator>{G.robot_actuators()}</actuator></mujoco>'
    m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
    G.set_stance(m, d, G.stance(height, pitch))
    d.qpos[2] = height
    c, s = math.cos(pitch / 2), math.sin(pitch / 2)
    qp = np.array([c, 0, -s, 0])                     # nose-up pitch
    qy = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    w1, x1, y1, z1 = qy; w2, x2, y2, z2 = qp
    d.qpos[3:7] = (w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2, w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2)
    for j, v in (("gate_j", gate), ("hatch_j", hatch), ("ext_j", ext)):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = v
    mujoco.mj_forward(m, d)
    return m, d


def add_go2_meshes(m, d, mats, coll="Go2"):
    """Unitree's visual meshes (geom group 2), in world coordinates, with materials by the model's material name."""
    look = {"white": mats["go2_white"], "gray": mats["go2_gray"], "black": mats["go2_black"], "metal": mats["go2_metal"]}
    objs = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2:
            continue
        mid = m.geom_dataid[g]
        va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        V = m.mesh_vert[va:va + vn]
        F = m.mesh_face[fa:fa + fn]
        R = d.geom_xmat[g].reshape(3, 3); p = d.geom_xpos[g]
        W = V @ R.T + p
        me = bpy.data.meshes.new(f"go2_{m.mesh(mid).name}")
        me.from_pydata(W.tolist(), [], F.tolist())
        me.update()
        for poly in me.polygons:
            poly.use_smooth = True
        o = bpy.data.objects.new(f"Go2 {m.body(m.geom_bodyid[g]).name} {m.mesh(mid).name}", me)
        matname = m.material(m.geom_matid[g]).name if m.geom_matid[g] >= 0 else "black"
        o.data.materials.append(look.get(matname, mats["go2_black"]))
        collection(coll).objects.link(o)
        if hasattr(me, "set_sharp_from_angle"):
            me.set_sharp_from_angle(angle=math.radians(35))
        objs.append(o)
    return objs


def body_frame(m, d, name):
    b = m.body(name).id
    R = d.xmat[b].reshape(3, 3); p = d.xpos[b]
    F = Matrix(((R[0, 0], R[0, 1], R[0, 2], p[0]), (R[1, 0], R[1, 1], R[1, 2], p[1]), (R[2, 0], R[2, 1], R[2, 2], p[2]), (0, 0, 0, 1)))
    return F


# ---------------------------------------------------------------- the cargo module, part by part
def build_module(m, d, mats, explode=0.0, parcel=None, labels=None):
    """All parts in the Go2 base frame (same numbers as the sim). explode > 0 spreads the parts upward for an exploded view."""
    B = body_frame(m, d, "base")
    Gt = body_frame(m, d, "gate")
    Ht = body_frame(m, d, "hatch")
    Ex = body_frame(m, d, "ramp_ext")
    lab = labels if labels is not None else {}
    e = explode
    E = lambda k: Matrix.Translation(Vector((0, 0, k * e)))
    x0, x1, hw, z0, z1, fl = M["x0"], M["x1"], M["hw"], M["z0"], M["z1"], M["floor"]
    xc, L = (x0 + x1) / 2, x1 - x0
    s = 0.02
    # 1. mount: clamp plate on the Go2 back + 4 standoffs with nuts
    F0 = B @ E(0)
    box("Mount plate (3 mm 6061, clamps to the Go2 back rails)", (0.0, 0, 0.0585), (0.30, 0.085, 0.003), mats["alu_dark"], F0, 0.001)
    for sx in (1, -1):
        for sy in (1, -1):
            cyl("Standoff M5 x 25", (sx * 0.11, sy * 0.035, (0.06 + z0) / 2), 0.0075, z0 - 0.06, "z", mats["steel"], F0, verts=6)
            cyl("Nut", (sx * 0.11, sy * 0.035, 0.0615), 0.0065, 0.004, "z", mats["steel"], F0, verts=6)
    lab["Mount plate + standoffs"] = F0 @ Vector((0.11, 0.035, (0.06 + z0) / 2))
    # 2. electronics bay (under the belt): tray, vents, controller board, motor driver, harness to the Go2
    F1 = B @ E(1)
    box("Electronics bay tray", (xc, 0, z0 + 0.0175), (L, 2 * hw, 0.035), mats["graphite"], F1, 0.002)
    for k in range(9):
        box("Vent slot", (xc - 0.16 + k * 0.04, hw + 0.0005, z0 + 0.0175), (0.022, 0.001, 0.012), mats["alu_dark"], F1, 0.0005)
        box("Vent slot", (xc - 0.16 + k * 0.04, -hw - 0.0005, z0 + 0.0175), (0.022, 0.001, 0.012), mats["alu_dark"], F1, 0.0005)
    box("Controller board (MCU + belt/gate drivers)", (0.05, 0.05, z0 + 0.012), (0.10, 0.07, 0.0016), mats["pcb"], F1, 0)
    box("Motor driver heat sink", (-0.05, 0.05, z0 + 0.016), (0.05, 0.05, 0.01), mats["alu_dark"], F1, 0.0008)
    box("DC-DC 28.8 V to 24 V", (-0.06, -0.06, z0 + 0.015), (0.06, 0.04, 0.012), mats["alu"], F1, 0.001)
    cyl("Cable gland", (x0 + 0.04, -hw - 0.006, z0 + 0.0175), 0.007, 0.014, "y", mats["go2_black"], F1, verts=6)
    # harness: from the gland down to the Go2's rear expansion port
    pts = [F1 @ Vector((x0 + 0.04, -hw - 0.014, z0 + 0.0175)), B @ Vector((x0 + 0.02, -0.12, 0.02)), B @ Vector((-0.16, -0.06, 0.03))]
    cu = bpy.data.curves.new("harness", "CURVE"); cu.dimensions = "3D"; cu.bevel_depth = 0.0045; cu.bevel_resolution = 4
    sp = cu.splines.new("BEZIER"); sp.bezier_points.add(len(pts) - 1)
    for bp, p in zip(sp.bezier_points, pts):
        bp.co = p; bp.handle_left_type = bp.handle_right_type = "AUTO"
    ho = bpy.data.objects.new("Power/CAN harness to the Go2 expansion port", cu); ho.data.materials.append(mats["copper"]); collection("cargo module").objects.link(ho)
    lab["Electronics bay (MCU, drivers, DC-DC)"] = F1 @ Vector((-0.06, -hw, z0 + 0.0175))
    # 3. belt floor: side frames, drive drum (motorized pulley) at the rear, idler at the front, belt, support rollers
    F2 = B @ E(2)
    drum_x, idl_x = M["in_x0"] + 0.022, M["in_x1"] - 0.02
    bz = fl - 0.022
    for sy in (1, -1):
        box("Belt side frame", ((drum_x + idl_x) / 2, sy * (M["in_hw"] - 0.004), bz), (idl_x - drum_x + 0.05, 0.004, 0.034), mats["alu_dark"], F2, 0.0008)
        for xx in (drum_x, idl_x):
            cyl("Bearing", (xx, sy * (M["in_hw"] - 0.001), bz), 0.011, 0.006, "y", mats["steel"], F2, verts=32)
    cyl("Motorized drum pulley (24 V BLDC, belt drive)", (drum_x, 0, bz), 0.02, 2 * M["in_hw"] - 0.02, "y", mats["alu"], F2)
    cyl("Idler drum", (idl_x, 0, bz), 0.016, 2 * M["in_hw"] - 0.02, "y", mats["alu"], F2)
    for k in range(4):
        cyl("Belt support roller", (drum_x + 0.06 + k * 0.065, 0, bz + 0.004), 0.009, 2 * M["in_hw"] - 0.03, "y", mats["steel"], F2, verts=24)
    box("PU belt, top run", ((drum_x + idl_x) / 2, 0, fl - 0.0015), (idl_x - drum_x, 2 * M["in_hw"] - 0.024, 0.003), mats["belt"], F2, 0.0005)
    box("PU belt, return run", ((drum_x + idl_x) / 2, 0, bz - 0.0185), (idl_x - drum_x, 2 * M["in_hw"] - 0.024, 0.003), mats["belt"], F2, 0.0005)
    for xx, r in ((drum_x, 0.0215), (idl_x, 0.0175)):
        cyl("PU belt wrap", (xx, 0, bz), r, 2 * M["in_hw"] - 0.024, "y", mats["belt"], F2, verts=48)
    for k in range(10):                                              # belt cleats
        box("Belt cleat (low)", (drum_x + 0.025 + k * 0.035, 0, fl + 0.0012), (0.004, 2 * M["in_hw"] - 0.04, 0.0025), mats["belt"], F2, 0.0005)
    lab["Belt floor: motorized drum + PU belt"] = F2 @ Vector((drum_x, M["in_hw"], bz))
    # 4. frame: 20x20 extrusions on the 12 edges + corner brackets
    F3 = B @ E(3)
    xa, xb, ya, za, zb = x0 + s / 2, x1 - s / 2, hw - s / 2, z0 + 0.035 + s / 2, z1 - s / 2
    for sy in (1, -1):
        extrusion("Extrusion, lower rail", (xa, sy * ya, za), (xb, sy * ya, za), mats, F3)
        extrusion("Extrusion, upper rail", (xa + M["hatch"], sy * ya, zb), (xb, sy * ya, zb), mats, F3)
        for xx in (xa, xb):
            extrusion("Extrusion, post", (xx, sy * ya, za + s / 2), (xx, sy * ya, zb - s / 2), mats, F3)
        for xx, zz in ((xa, za), (xb, za), (xb, zb)):
            box("Corner bracket", (xx + (0.012 if xx == xa else -0.012), sy * (ya - 0.0105), zz + 0.012 * (1 if zz == za else -1)), (0.018, 0.002, 0.018), mats["steel"], F3, 0.0005)
    for xx in (xb,):
        extrusion("Extrusion, front cross", (xx, -ya + s / 2, za), (xx, ya - s / 2, za), mats, F3)
        extrusion("Extrusion, front top cross", (xx, -ya + s / 2, zb), (xx, ya - s / 2, zb), mats, F3)
    extrusion("Extrusion, hatch header", (xa + M["hatch"], -ya + s / 2, zb), (xa + M["hatch"], ya - s / 2, zb), mats, F3)
    lab["20x20 T-slot frame"] = F3 @ Vector((xb, ya, (za + zb) / 2))
    # 5. side windows (polycarbonate) with screws, front wall with bump stop + ToF, roof with handle + LED bar
    F4 = B @ E(4)
    for sy in (1, -1):
        box("Side window, 3 mm smoke polycarbonate", (xc, sy * (hw - 0.002), (za + zb) / 2), (L - 2 * s, 0.003, zb - za - s), mats["pc"], F4, 0.0008)
        for xx in (xa + 0.025, xb - 0.025):
            for zz in (za + 0.02, zb - 0.02):
                bolt("Window screw", (xx, sy * (hw + 0.0005), zz), "y", F4, mats)
    box("Front wall", (x1 - 0.012, 0, (za + zb) / 2), (0.004, 2 * hw - 2 * s, zb - za - s), mats["graphite"], F4, 0.001)
    box("Bump stop, EPDM", (M["in_x1"] + 0.006, 0, fl + 0.05), (0.012, 0.18, 0.05), mats["rubber"], F4, 0.003)
    box("ToF presence sensor", (M["in_x1"] + 0.001, 0.0, fl + 0.105), (0.006, 0.03, 0.016), mats["go2_black"], F4, 0.001)
    cyl("ToF lens", (M["in_x1"] - 0.0025, 0.0, fl + 0.105), 0.004, 0.002, "x", mats["lens"], F4, verts=24)
    box("Roof panel", ((x0 + M["hatch"] + x1) / 2, 0, z1 - 0.003), (L - M["hatch"], 2 * hw, 0.006), mats["orange"], F4, 0.0015)
    box("LED status bar", ((x0 + M["hatch"] + x1) / 2, hw + 0.001, z1 - 0.012), (L - M["hatch"] - 0.04, 0.002, 0.006), mats["led"], F4, 0.0005)
    box("LED status bar", ((x0 + M["hatch"] + x1) / 2, -hw - 0.001, z1 - 0.012), (L - M["hatch"] - 0.04, 0.002, 0.006), mats["led"], F4, 0.0005)
    for sx in (-1, 1):
        cyl("Handle post", (0.02 + sx * 0.07, 0, z1 + 0.012), 0.006, 0.024, "z", mats["alu_dark"], F4)
    cyl("Carry handle", (0.02, 0, z1 + 0.026), 0.009, 0.16, "x", mats["rubber"], F4)
    lab["Polycarbonate windows"] = F4 @ Vector((xc, hw, (za + zb) / 2))
    lab["Bump stop + ToF sensor"] = F4 @ Vector((M["in_x1"], 0, fl + 0.105))
    # 6. clamshell hatch (rear roof) on a piano hinge, with a small linear actuator
    FH = E(5) @ Ht
    hl = M["hatch"]
    box("Roof hatch", (-hl / 2, 0, -0.003), (hl, 2 * hw, 0.006), mats["orange"], FH, 0.0015)
    cyl("Piano hinge", (0, 0, 0), 0.004, 2 * hw - 0.02, "y", mats["steel"], FH, verts=16)
    box("Hatch actuator (12 V linear, 50 mm)", (-0.07, hw - 0.03, -0.03), (0.08, 0.016, 0.016), mats["go2_black"], FH, 0.002)
    lab["Clamshell hatch (lifts for tall parcels)"] = FH @ Vector((-hl / 2, 0, 0))
    # 7. rear gate: aluminium plate with UHMW face, side rails, 3 powered rollers, hinge barrel, servo + link
    FG = E(5) @ Gt
    gl = M["gate_len"]
    box("Gate plate, 4 mm aluminium", (-0.008, 0, gl / 2), (0.004, 2 * M["in_hw"], gl), mats["orange"], FG, 0.001)
    box("Gate slide face, UHMW-PE", (-0.003, 0, gl / 2), (0.004, 2 * M["in_hw"] - 0.03, gl - 0.01), mats["uhmw"], FG, 0.0006)
    for sy in (1, -1):
        box("Gate side rail", (0.012, sy * (M["in_hw"] - 0.006), gl / 2), (0.024, 0.008, gl), mats["alu_dark"], FG, 0.001)
    for k, gz in enumerate((0.045, 0.100, 0.155)):
        cyl("Gate powered roller", (-0.001, 0, gz), 0.012, 2 * M["in_hw"] - 0.03, "y", mats["rubber"], FG, verts=32)
    cyl("Gate hinge barrel", (0, 0, 0), 0.007, 2 * M["in_hw"] + 0.02, "y", mats["steel"], FG, verts=24)
    box("Gate servo (35 kg cm, smart servo)", (0.01, M["in_hw"] + 0.022, 0.02), (0.04, 0.02, 0.02), mats["go2_black"], FG, 0.002)
    box("Gate servo link", (0.0, M["in_hw"] + 0.012, 0.045), (0.006, 0.004, 0.05), mats["alu"], FG, 0.0006)
    box("Gate latch", (0.008, 0, gl - 0.01), (0.012, 0.03, 0.01), mats["steel"], FG, 0.001)
    lab["Rear gate: UHMW slide, powered rollers, servo"] = FG @ Vector((-0.003, -M["in_hw"], gl * 0.7))
    # 8. telescoping ramp extension (behind the gate) with rubber tip
    FX = E(6) @ Ex
    box("Ramp extension, aluminium", (0, 0, (gl - 0.024) / 2), (0.006, 2 * (M["in_hw"] - 0.012), gl - 0.024), mats["alu"], FX, 0.001)
    cyl("Ramp tip bumper, EPDM", (0, 0, gl - 0.024), 0.008, 2 * (M["in_hw"] - 0.015), "y", mats["rubber"], FX, verts=24)
    lab["Telescoping ramp + rubber tip"] = FX @ Vector((0, M["in_hw"] - 0.015, gl - 0.024))
    # parcel
    if parcel is not None:
        P, PF = parcel
        box("Parcel", (0, 0, 0), (P["L"], P["W"], P["H"]), mats["cardboard"], PF, 0.003, coll="parcel")
        box("Parcel tape", (0, 0, P["H"] / 2 + 0.0004), (P["L"] + 0.002, 0.048, 0.001), mats["tape"], PF, 0, coll="parcel")
        box("Parcel tape", (P["L"] / 2 + 0.0004, 0, 0), (0.001, 0.048, P["H"]), mats["tape"], PF, 0, coll="parcel")
        box("Shipping label", (-0.04, 0.04, P["H"] / 2 + 0.0012), (0.10, 0.07, 0.0008), mats["label"], PF, 0, coll="parcel")
    return lab


# ---------------------------------------------------------------- scene, lights, cameras
def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    COL.clear()
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"; sc.cycles.device = "CPU"; sc.cycles.samples = int(os.environ.get("SAMPLES", 96))
    try:
        sc.cycles.use_denoising = True
    except Exception:
        pass
    sc.render.resolution_x, sc.render.resolution_y = int(os.environ.get("RES_X", 1600)), int(os.environ.get("RES_Y", 1000))
    vt = [i.identifier for i in sc.view_settings.bl_rna.properties["view_transform"].enum_items]
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.exposure = -0.55
    w = bpy.data.worlds.new("studio"); sc.world = w; w.use_nodes = True
    bg = w.node_tree.nodes["Background"]; bg.inputs["Color"].default_value = (0.86, 0.88, 0.9, 1); bg.inputs["Strength"].default_value = 0.35
    return sc


def lights(target=(0, 0, 0.3)):
    t = Vector(target)
    for name, loc, energy, size in (("key", (1.6, -1.4, 1.9), 260, 1.6), ("fill", (-1.4, -1.6, 1.0), 70, 2.2), ("rim", (-0.8, 1.8, 1.6), 200, 1.2)):
        L = bpy.data.lights.new(name, "AREA"); L.energy = energy; L.size = size
        o = bpy.data.objects.new(name, L); o.location = Vector(loc) + t * 0
        o.rotation_euler = (t - o.location).to_track_quat("-Z", "Y").to_euler()
        bpy.context.scene.collection.objects.link(o)


def floor(material, size=12):
    bpy.ops.mesh.primitive_plane_add(size=size, location=(0, 0, 0))
    o = bpy.context.object; o.name = "floor"; o.data.materials.append(material)


def camera(loc, look, lens=50):
    cd = bpy.data.cameras.new("cam"); cd.lens = lens
    c = bpy.data.objects.new("cam", cd); bpy.context.scene.collection.objects.link(c)
    c.location = Vector(loc); c.rotation_euler = (Vector(look) - c.location).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.camera = c
    return c


def render(path):
    bpy.context.scene.render.filepath = path
    bpy.ops.render.render(write_still=True)


def annotate(png, labels, cam, title):
    """Leader-line labels drawn in 2D from projected 3D anchor points."""
    from PIL import Image, ImageDraw, ImageFont
    im = Image.open(png).convert("RGB"); dr = ImageDraw.Draw(im)
    try:
        f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 22)
        fb = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 30)
    except Exception:
        f = fb = ImageFont.load_default()
    sc = bpy.context.scene; W, H = im.size
    pts = []
    for text, p in labels.items():
        v = world_to_camera_view(sc, cam, p)
        pts.append((text, v.x * W, (1 - v.y) * H))
    left = sorted([p for p in pts if p[1] < W * 0.5], key=lambda p: p[2])
    right = sorted([p for p in pts if p[1] >= W * 0.5], key=lambda p: p[2])
    for side, group in (("L", left), ("R", right)):
        n = len(group)
        for k, (text, x, y) in enumerate(group):
            ty = 110 + k * (H - 180) / max(1, n - 1) if n > 1 else y
            tx = 30 if side == "L" else W - 30
            tw = dr.textlength(text, font=f)
            ax = tx + (tw + 14 if side == "L" else -tw - 14)
            dr.line([(x, y), (ax, ty)], fill=(30, 40, 50), width=2)
            dr.ellipse([x - 5, y - 5, x + 5, y + 5], fill=(230, 90, 20))
            dr.text((tx if side == "L" else tx - tw, ty - 12), text, font=f, fill=(20, 28, 36))
    dr.text((30, 28), title, font=fb, fill=(10, 60, 70))
    im.save(png)


# ---------------------------------------------------------------- views
def parcel_frame(m, d, P, where):
    B = body_frame(m, d, "base")
    if where == "bay":
        return B @ Matrix.Translation(Vector((M["in_x1"] - P["L"] / 2 - 0.01, 0, M["floor"] + P["H"] / 2)))
    if where == "slide":                         # on the gate/ramp, part way down
        Gt = body_frame(m, d, "gate")
        return Gt @ Matrix.Translation(Vector((P["H"] / 2 + 0.002, 0, 0.17))) @ Matrix.Rotation(math.pi / 2, 4, "Y")
    if where == "loading":
        Gt = body_frame(m, d, "gate")
        return Gt @ Matrix.Translation(Vector((P["H"] / 2 + 0.002, 0, 0.1))) @ Matrix.Rotation(math.pi / 2, 4, "Y")


def scene_robot(pose, mats, parcel_where=None, explode=0.0, P=dict(L=0.33, W=0.24, H=0.15)):
    m, d = go2_pose(**pose)
    add_go2_meshes(m, d, mats)
    pf = parcel_frame(m, d, P, parcel_where) if parcel_where else None
    lab = build_module(m, d, mats, explode=explode, parcel=(P, pf) if pf is not None else None)
    return m, d, lab


def add_mujoco_scene(m, d, mats, skip_names=("wall_R", "roof", "street"), coll="van loader"):
    """Every visual geom of a MuJoCo model as a Blender object (boxes, cylinders, capsules, spheres, meshes), colored by rgba."""
    cache = {}
    def rgba_mat(rgba):
        key = tuple(np.round(rgba, 2))
        if key not in cache:
            r, g_, b_, a = key
            cache[key] = mat(f"sim rgba {key}", (r ** 2.2, g_ ** 2.2, b_ ** 2.2), 0.5, 0.3 if max(r, g_, b_) - min(r, g_, b_) < 0.05 else 0.0)
        return cache[key]
    for g in range(m.ngeom):
        nm = m.geom(g).name
        if nm in skip_names or m.geom_group[g] == 3 or m.geom_rgba[g][3] < 0.2:
            continue
        t, sz = m.geom_type[g], m.geom_size[g]
        R = d.geom_xmat[g].reshape(3, 3); p = d.geom_xpos[g]
        Fm = Matrix(((R[0, 0], R[0, 1], R[0, 2], p[0]), (R[1, 0], R[1, 1], R[1, 2], p[1]), (R[2, 0], R[2, 1], R[2, 2], p[2]), (0, 0, 0, 1)))
        if t == mujoco.mjtGeom.mjGEOM_MESH:
            continue                                       # Go2 meshes are added by add_go2_meshes
        material = rgba_mat(m.geom_rgba[g])
        if t == mujoco.mjtGeom.mjGEOM_BOX:
            box(nm or "part", (0, 0, 0), 2 * sz, material, Fm, 0.0015 if min(sz) > 0.004 else 0, coll)
        elif t in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE):
            cyl(nm or "part", (0, 0, 0), sz[0], 2 * sz[1], "z", material, Fm, coll, verts=32)
        elif t == mujoco.mjtGeom.mjGEOM_SPHERE:
            bpy.ops.mesh.primitive_uv_sphere_add(radius=sz[0]); o = bpy.context.object; o.matrix_world = Fm
            o.data.materials.append(material); _link(o, coll)


def export_glb(path):
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True, export_apply=True)


if __name__ == "__main__":
    only = sys.argv[1:]  # optional list of view names
    views = {
        "hero": dict(pose=dict(height=0.27), parcel="bay", cam=((1.05, -1.0, 0.72), (0.0, 0.0, 0.3), 45), title=None),
        "loading": dict(pose=dict(height=0.22, gate=-math.pi / 2 + math.radians(22), hatch=1.4), parcel="loading",
                        cam=((-1.1, -0.85, 0.75), (-0.25, 0.0, 0.3), 45), title=None),
        "dropoff": dict(pose=dict(height=0.17, pitch=math.radians(6), gate=-math.pi / 2 - math.radians(20), hatch=1.4, ext=M["ext_len"]),
                        parcel="slide", cam=((-1.15, -0.95, 0.55), (-0.35, 0.0, 0.18), 45), title=None),
        "exploded": dict(pose=dict(height=0.27, gate=-math.pi / 2, hatch=0.6, ext=0.09), parcel=None, explode=0.09,
                         cam=((1.55, -1.75, 1.35), (-0.05, 0.0, 0.62), 40), title="Go2 Courier cargo module, exploded"),
    }
    if not only or "van" in only:
        import van_conveyor as VC
        sc = reset(); mats = materials()
        vc = VC.VanConveyor(seed=0, n=6)
        snap = {}
        orig = vc.sim.step
        def grab(n=1):
            orig(n)
            if vc.carry == 1 and "feed" in vc.sim.status and "q" not in snap and vc.pos(1)[0] > VC.TAB_X1 + 0.05:
                snap["q"] = vc.d.qpos.copy()
        vc.sim.step = grab
        vc.load(0); vc.remove(0); vc.load(1)
        vc.d.qpos[:] = snap["q"]; mujoco.mj_forward(vc.m, vc.d)
        add_mujoco_scene(vc.m, vc.d, mats)
        add_go2_meshes(vc.m, vc.d, mats)
        floor(mats["concrete"], 30)
        lights((2.5, 0, 0.8))
        sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN")); sun.data.energy = 2.2
        sun.rotation_euler = (math.radians(40), math.radians(12), math.radians(-40)); bpy.context.scene.collection.objects.link(sun)
        cam = camera((4.75, -2.05, 1.95), (3.05, 0.0, 0.85), 32)
        render(os.path.join(OUT, "van_conveyor.png"))
        bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "van_conveyor.blend"))
        print("rendered van", flush=True)
    for name, v in views.items():
        if only and name not in only:
            continue
        sc = reset(); mats = materials()
        m, d, lab = scene_robot(v["pose"], mats, v.get("parcel"), v.get("explode", 0.0))
        floor(mats["floor"])
        lights()
        cam = camera(*v["cam"])
        png = os.path.join(OUT, f"go2_courier_{name}.png")
        render(png)
        if name == "exploded":
            annotate(png, lab, cam, v["title"])
        if name == "hero":
            bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "go2_courier.blend"))
            export_glb(os.path.join(OUT, "go2_courier.glb"))
        print("rendered", name, flush=True)
