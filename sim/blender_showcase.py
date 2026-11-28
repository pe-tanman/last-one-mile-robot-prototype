"""Lay out the three robot GLBs side by side in Blender, save a .blend and render a PNG.
Usage: python3 blender_showcase.py   (needs `pip install bpy`, or run inside Blender: blender -P blender_showcase.py)"""
import os, json, math
import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "..", "out", "models")
OUT = os.path.join(HERE, "..", "out", "blender")
os.makedirs(OUT, exist_ok=True)
dims = json.load(open(os.path.join(MODELS, "dimensions.json")))
LABEL = {"tracker": "A. Tracker (tracks + flippers)", "tristar": "B. Tri-Star (tumbling wheels)",
         "rocker": "C. Rocker-bogie (6 wheels)", "quad_s": "D-S. Quadruped small",
         "quad_m": "D-M. Quadruped medium", "quad_l": "D-L. Quadruped large"}
# (design, x, y): wheeled/tracked concepts in the back row, quadrupeds in front
LAYOUT = [("tracker", -1.7, 1.0), ("tristar", 0.0, 1.0), ("rocker", 1.7, 1.0),
          ("quad_s", -1.7, -1.0), ("quad_m", 0.0, -1.0), ("quad_l", 1.7, -1.0)]

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
for name, gx, gy in LAYOUT:
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(MODELS, f"{name}.glb"))
    new = [o for o in bpy.data.objects if o not in before]
    root = bpy.data.objects.new(name, None); sc.collection.objects.link(root)
    for o in new:
        if o.parent is None: o.parent = root
    root.rotation_euler = (-math.pi / 2, 0, 0)   # GLBs are Z-up; the glTF importer assumes Y-up
    bpy.context.view_layer.update()
    pts = [o.matrix_world @ Vector(c) for o in new if o.type == "MESH" for c in o.bound_box]
    mn = Vector([min(p[k] for p in pts) for k in range(3)]); mx = Vector([max(p[k] for p in pts) for k in range(3)])
    ctr = (mn + mx) / 2
    root.location = Vector((gx - ctr.x, gy - ctr.y, -mn.z))
    bpy.context.view_layer.update()
    d = dims[name]
    bpy.ops.object.text_add(location=(gx, gy - 0.75, 0.002))
    t = bpy.context.object; t.name = f"label_{name}"
    t.data.body = f"{LABEL[name]}\n{d['length_m']:.2f} x {d['width_m']:.2f} x {d['height_m']:.2f} m, {d['mass_with_parcel_kg']} kg"
    t.data.size = 0.085; t.data.align_x = "CENTER"
    m = bpy.data.materials.new("label"); m.use_nodes = True
    m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.02, 0.02, 0.02, 1); t.data.materials.append(m)

bpy.ops.mesh.primitive_plane_add(size=16)
g = bpy.context.object; g.name = "ground"
gm = bpy.data.materials.new("concrete"); gm.use_nodes = True
gm.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.75, 0.74, 0.71, 1)
g.data.materials.append(gm)

cam_data = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cam_data); sc.collection.objects.link(cam)
cam.location = (3.4, -6.4, 3.6)
cam.rotation_euler = (Vector((0, 0, 0.3)) - cam.location).to_track_quat("-Z", "Y").to_euler()
cam_data.lens = 38; sc.camera = cam
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN")); sun.data.energy = 3.5
sun.rotation_euler = (math.radians(40), math.radians(15), math.radians(30)); sc.collection.objects.link(sun)
world = bpy.data.worlds.new("w"); sc.world = world; world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.85, 0.9, 1.0, 1)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.6

sc.render.engine = "CYCLES"; sc.cycles.device = "CPU"; sc.cycles.samples = 48
sc.render.resolution_x, sc.render.resolution_y = 1600, 900
sc.render.filepath = os.path.join(OUT, "robots_lineup.png")
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "robots_lineup.blend"))
bpy.ops.render.render(write_still=True)
print("saved", OUT)
