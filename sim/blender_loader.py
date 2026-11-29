"""Render the van loading system GLBs in Blender (cutaway views) and save a .blend with both poses.

  python3 blender_loader.py     # needs `pip install bpy`; writes ../out/blender/van_loader_{loading,deployed}.png + van_loader.blend
"""
import os, math
import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "..", "out", "models")
OUT = os.path.join(HERE, "..", "out", "blender")
os.makedirs(OUT, exist_ok=True)


def mat(name, rgba, rough=0.6):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = rgba; b.inputs["Roughness"].default_value = rough
    return m


def load(pose, offset_y):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(MODELS, f"van_loader_{pose}.glb"))
    new = [o for o in bpy.data.objects if o not in before]
    root = bpy.data.objects.new(f"van_loader_{pose}", None); bpy.context.scene.collection.objects.link(root)
    for o in new:
        if o.parent is None:
            o.parent = root
    root.rotation_euler = (-math.pi / 2, 0, 0)        # GLB is Z-up; the importer assumes Y-up
    root.location = (0, offset_y, 0)
    return root


bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
roots = {"loading": load("loading", 0.0), "deployed": load("deployed", 6.0)}

bpy.ops.mesh.primitive_plane_add(size=40, location=(2, 3, 0))
g = bpy.context.object; g.name = "street"; g.data.materials.append(mat("asphalt", (0.16, 0.16, 0.17, 1), 0.9))

world = bpy.data.worlds.new("w"); sc.world = world; world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.82, 0.88, 0.96, 1)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.7
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN")); sun.data.energy = 3.2
sun.rotation_euler = (math.radians(35), math.radians(10), math.radians(-35)); sc.collection.objects.link(sun)
lamp = bpy.data.objects.new("cabin_light", bpy.data.lights.new("cabin_light", "AREA"))
lamp.data.energy = 120; lamp.data.size = 2.5; lamp.location = (1.65, 0, 2.4); sc.collection.objects.link(lamp)

cam_data = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cam_data); sc.collection.objects.link(cam)
cam_data.lens = 30; sc.camera = cam
sc.render.engine = "CYCLES"; sc.cycles.device = "CPU"; sc.cycles.samples = 64
sc.render.resolution_x, sc.render.resolution_y = 1600, 900

views = {
    "loading": dict(show="loading", loc=(4.6, -3.9, 3.0), look=(1.9, 0.0, 1.0)),
    "deployed": dict(show="deployed", loc=(6.9, 2.4, 2.3), look=(3.4, 6.0, 0.7)),
}
for name, v in views.items():
    for k, r in roots.items():
        for o in [r] + list(r.children_recursive):
            o.hide_render = (k != v["show"])
    cam.location = Vector(v["loc"])
    cam.rotation_euler = (Vector(v["look"]) - cam.location).to_track_quat("-Z", "Y").to_euler()
    sc.render.filepath = os.path.join(OUT, f"van_loader_{name}.png")
    bpy.ops.render.render(write_still=True)
for r in roots.values():
    for o in [r] + list(r.children_recursive):
        o.hide_render = False
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "van_loader.blend"))
print("saved", OUT)
