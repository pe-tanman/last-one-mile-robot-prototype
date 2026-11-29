"""Export the van loading system as 3D models (GLB + STL) in two poses, from the live simulation state.

  python export_loader.py      # writes ../out/models/van_loader_loading.glb|stl and van_loader_deployed.glb|stl
The models are cutaways: the near (right) wall and the roof are left out so the inside is visible.
"""
import os, sys, json
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import loader

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out", "models")
SKIP = {"wall_R", "roof", "street"}


def to_meshes(m, d):
    meshes = []
    for g in range(m.ngeom):
        if m.geom(g).name in SKIP or m.geom_rgba[g][3] < 0.05 or m.geom_group[g] == 3:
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
        else:
            continue
        T = np.eye(4); T[:3, :3] = d.geom_xmat[g].reshape(3, 3); T[:3, 3] = d.geom_xpos[g]
        mesh.apply_transform(T)
        mesh.visual.face_colors = (np.array(m.geom_rgba[g]) * 255).astype(np.uint8)
        meshes.append(mesh)
    return meshes


def export(name, m, d):
    meshes = to_meshes(m, d)
    trimesh.Scene(meshes).export(os.path.join(OUT, f"{name}.glb"))
    trimesh.util.concatenate(meshes).export(os.path.join(OUT, f"{name}.stl"))
    print("wrote", name, len(meshes), "parts")


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    L = loader.Loader("quad_l", seed=2, n=8)
    snap = {}
    orig = L.step

    def step(k=1):                    # capture the state mid-place of parcel 2 (parcel hanging over the open tray)
        orig(k)
        if L.status == "parcel 2: place" and "loading" not in snap and L.carry is not None:
            snap["loading"] = (L.d.qpos.copy(), L.d.time)
    L.step = step
    L.d.ctrl[L.ax["lid"]] = 1.9
    L.wait(1.0)
    for i in range(2):
        L.load(i)
        if i == 0:
            L.deliver(0)
    L.d.ctrl[L.ax["lid"]] = 0.0
    dep = L.deploy()
    export("van_loader_deployed", L.m, L.d)
    q, t = snap["loading"]
    L.d.qpos[:] = q
    mujoco.mj_forward(L.m, L.d)
    export("van_loader_loading", L.m, L.d)
    dims = dict(van_interior_m=[loader.VAN_L, 2 * loader.VAN_HW, loader.VAN_H], cargo_floor_m=loader.FLOOR,
                shelf_top_above_floor_m=round(loader.SHELF_TOP - loader.FLOOR, 2), shelf_length_per_side_m=round(loader.VAN_L - 0.1, 2),
                gantry_axes=["X 0.1-3.15 m", "Y +-0.72 m", "Z 1.25 m stroke", "wrist yaw +-180 deg"],
                lift=dict(slide_out_m=loader.LIFT_OUT, lower_m=round(loader.FLOOR - 0.02, 2), platform_m=[1.32, 0.80]),
                max_parcel_m=loader.TRAY_MAX)
    json.dump(dims, open(os.path.join(OUT, "van_loader_dimensions.json"), "w"), indent=1)
