"""Export each robot concept as GLB + STL and render a 4-view sheet with key dimensions.

  python export_models.py            # writes ../out/models/<design>.glb/.stl and ../out/<design>_sheet.png
"""
import os, sys, math, json
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco, trimesh
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robots as R
import quadruped as Q

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out")
NAMES = dict(tracker="A. Tracker: rubber tracks + front flippers",
             tristar="B. Tri-Star: four tumbling wheel clusters",
             rocker="C. Rocker: six hub-motor wheels on a rocker-bogie",
             quad_s="D-S. Quadruped, small: 0.22 m thigh/shin",
             quad_m="D-M. Quadruped, medium: 0.30 m thigh/shin",
             quad_l="D-L. Quadruped, large: 0.38 m thigh/shin")


def standing_pose(meta):
    """Joint angles for a quadruped standing at its nominal walking height, feet under the hips."""
    e = meta.extra
    c = Q.QuadController.__new__(Q.QuadController); c.L = e["leg"]
    a, q1, q2 = c.ik(np.array([0.0, 0.0, -e["h_nom"] + e["foot_r"] * 0]))
    pose = {}
    for nm, _, _ in Q.LEGS:
        pose.update({f"{nm}_abd": a, f"{nm}_hip": q1, f"{nm}_knee": q2})
    return pose


def studio_model(design, pose=None):
    rxml, meta = R.BUILDERS[design]()
    bx, bz = meta.extra["bay"]
    z0 = meta.spawn_z
    if "leg" in meta.extra:                          # quadruped: stand at walking height
        z0 = meta.extra["h_nom"] + meta.extra["foot_r"]
        pose = pose or standing_pose(meta)
    pkg = R.package_xml((bx - 0.03, 0, z0 + bz + 0.11))
    xml = f"""<mujoco><compiler angle="radian" autolimits="true"/>
<visual><global offwidth="1600" offheight="1200"/><quality shadowsize="4096"/><headlight ambient="0.45 0.45 0.45" diffuse="0.45 0.45 0.45"/></visual>
<asset><texture type="skybox" builtin="gradient" rgb1="0.85 0.9 0.96" rgb2="1 1 1" width="128" height="128"/><texture name="g" type="2d" builtin="checker" rgb1="0.86 0.87 0.88" rgb2="0.80 0.81 0.83" width="256" height="256"/>
<material name="g" texture="g" texrepeat="8 8"/></asset>
<worldbody><light directional="true" pos="0 0 5" dir="-0.3 0.4 -1" castshadow="true" diffuse="0.6 0.6 0.6"/>
<geom type="plane" size="5 5 0.1" material="g" contype="1" conaffinity="2"/>
<body name="robot" pos="0 0 {z0}"><freejoint/>{rxml}</body>{pkg}</worldbody>
<equality>{meta.extra.get('equality','')}</equality></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    if pose:
        for jn, val in pose.items():
            d.qpos[m.jnt_qposadr[m.joint(jn).id]] = val
    mujoco.mj_forward(m, d)
    return m, d, meta


def to_trimesh(m, d):
    meshes = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == 0:
            continue
        t, s = m.geom_type[g], m.geom_size[g]
        if t == mujoco.mjtGeom.mjGEOM_BOX:
            mesh = trimesh.creation.box(extents=2 * s)
        elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
            mesh = trimesh.creation.cylinder(radius=s[0], height=2 * s[1], sections=40)
        elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
            mesh = trimesh.creation.capsule(radius=s[0], height=2 * s[1], count=[16, 16])
        elif t == mujoco.mjtGeom.mjGEOM_SPHERE:
            mesh = trimesh.creation.icosphere(radius=s[0], subdivisions=2)
        elif t == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
            mesh = trimesh.creation.icosphere(radius=1, subdivisions=2); mesh.apply_scale(s)
        else:
            continue
        T = np.eye(4); T[:3, :3] = d.geom_xmat[g].reshape(3, 3); T[:3, 3] = d.geom_xpos[g]
        mesh.apply_transform(T)
        mesh.visual.face_colors = (np.array(m.geom_rgba[g]) * 255).astype(np.uint8)
        meshes.append(mesh)
    return meshes


def render_sheet(design, m, d, meta, dims):
    r = mujoco.Renderer(m, 600, 800)
    cam = mujoco.MjvCamera()
    rid = m.body("robot").id
    views = [("3/4 front", 210, -22, 2.1), ("side", 90, -4, 2.0), ("top", 90, -89, 2.0), ("3/4 rear", 30, -25, 2.1)]
    imgs = []
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 26)
        small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 20)
    except Exception:
        font = small = ImageFont.load_default()
    for name, az, el, dist in views:
        cam.lookat[:] = d.xpos[rid] + np.array([0, 0, 0.12]); cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam)
        im = Image.fromarray(r.render()); ImageDraw.Draw(im).text((14, 10), name, font=small, fill=(40, 40, 40))
        imgs.append(im)
    sheet = Image.new("RGB", (1600, 1300), (255, 255, 255))
    for i, im in enumerate(imgs):
        sheet.paste(im, ((i % 2) * 800, 85 + (i // 2) * 585))
    dr = ImageDraw.Draw(sheet)
    dr.text((20, 12), NAMES[design], font=font, fill=(10, 60, 70))
    dr.text((20, 1262), "Parameters (sim/robots.py): " + ", ".join(f"{k}={v}" for k, v in meta.params.items()), font=small, fill=(90, 90, 90))
    dr.text((20, 52), f"L {dims[0]:.2f} m  x  W {dims[1]:.2f} m  x  H {dims[2]:.2f} m   |   mass about {dims[3]:.0f} kg with a 4 kg parcel",
            font=small, fill=(60, 60, 60))
    sheet.save(os.path.join(OUT, f"{design}_sheet.png"))


if __name__ == "__main__":
    os.makedirs(os.path.join(OUT, "models"), exist_ok=True)
    summary = {}
    for design in R.BUILDERS:
        m, d, meta = studio_model(design)
        meshes = to_trimesh(m, d)
        scene = trimesh.Scene(meshes)
        scene.export(os.path.join(OUT, "models", f"{design}.glb"))
        trimesh.util.concatenate(meshes).export(os.path.join(OUT, "models", f"{design}.stl"))
        lo, hi = scene.bounds
        mass = float(sum(m.body_mass[1:]))
        dims = (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], mass)
        summary[design] = dict(length_m=round(dims[0], 3), width_m=round(dims[1], 3), height_m=round(dims[2], 3),
                               mass_with_parcel_kg=round(mass, 1), params=meta.params)
        render_sheet(design, m, d, meta, dims)
        print(design, summary[design])
    json.dump(summary, open(os.path.join(OUT, "models", "dimensions.json"), "w"), indent=1)
