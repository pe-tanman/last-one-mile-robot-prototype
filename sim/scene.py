"""Parametric suburban Texas single-family house delivery course (MuJoCo MJCF).

Layout (x points from the street toward the house, z up, meters):
  street (z=0) -> driveway apron / curb cut -> public sidewalk -> sloped driveway
  -> turn left onto the front walkway (with a heaved-slab lip) -> turn right
  -> porch steps -> porch -> front door (drop spot on the mat).
All dimensions are parameters so obstacles can be swept.
"""
import math

DEFAULTS = dict(
    curb_h=0.15,          # 6 in curb (typical US barrier curb)
    curb_cut=True,        # driveway apron (curb cut) at the robot's entry point
    apron_len=0.9,        # length of the driveway apron ramp
    sidewalk_w=1.2,       # 4 ft public sidewalk
    drive_rise=0.15,      # driveway climbs this much...
    drive_ramp_len=3.0,   # ...over this run (5% grade)
    walk_x=6.5,           # centerline x of the walkway leg that leaves the driveway
    walk_y_end=5.0,       # where the walkway turns toward the porch
    heave_lip=0.02,       # slab lip from expansive clay soil heave (0 = none)
    n_steps=3,            # number of risers up to the porch
    riser=0.18,           # 7 in riser (IRC max is 7.75 in = 0.197 m)
    tread=0.28,           # 11 in tread (IRC min is 10 in = 0.254 m)
    step_x=8.0,           # x where the first riser starts
    step_w=1.2,           # width of the steps
    porch_depth=1.6,
    porch_w=2.4,
    mat_h=0.015,          # door mat thickness
    friction=1.0,         # tire-on-dry-concrete; use ~0.6 for wet
    grass_friction=0.6,
)

CONCRETE = "0.78 0.77 0.74 1"


def _box(name, center, half, mat=None, rgba=None, euler=None, friction=None,
         contype=1, conaffinity=2, group=0):
    a = f'<geom name="{name}" type="box" pos="{center[0]:.4f} {center[1]:.4f} {center[2]:.4f}" '
    a += f'size="{half[0]:.4f} {half[1]:.4f} {half[2]:.4f}" '
    if euler is not None:
        a += f'euler="{euler[0]:.5f} {euler[1]:.5f} {euler[2]:.5f}" '
    if mat:
        a += f'material="{mat}" '
    if rgba:
        a += f'rgba="{rgba}" '
    if friction is not None:
        a += f'friction="{friction} 0.005 0.0001" '
    a += f'contype="{contype}" conaffinity="{conaffinity}" group="{group}"/>'
    return a


def _ramp(name, x0, x1, z0, z1, y0, y1, mat, friction, th=0.1):
    """Box whose top surface runs from (x0,z0) to (x1,z1)."""
    ang = math.atan2(z1 - z0, x1 - x0)
    L = math.hypot(x1 - x0, z1 - z0)
    mx, mz = (x0 + x1) / 2, (z0 + z1) / 2
    nx, nz = -math.sin(ang), math.cos(ang)
    c = (mx - th * nx, (y0 + y1) / 2, mz - th * nz)
    return _box(name, c, (L / 2 + 0.002, (y1 - y0) / 2, th), mat=mat,
                euler=(0, -ang, 0), friction=friction)


def course_geometry(p):
    """Derived numbers the controllers and scorers need."""
    z_top = p["curb_h"] + p["drive_rise"]
    porch_x0 = p["step_x"] + (p["n_steps"] - 1) * p["tread"]
    wall_x = porch_x0 + p["porch_depth"]
    porch_z = z_top + p["n_steps"] * p["riser"]
    path = [(-1.4, -0.6), (-0.8, 0.0), (0.6, 0.0), (p["walk_x"], 0.0), (p["walk_x"], p["walk_y_end"]),
            (p["step_x"] - 0.9, p["walk_y_end"]), (wall_x - 0.55, p["walk_y_end"])]
    return dict(z_top=z_top, porch_x0=porch_x0, wall_x=wall_x, porch_z=porch_z,
                path=path, porch_y=p["walk_y_end"], start=(-1.4, -0.6, 0.0))


def scene_xml(p=None):
    p = {**DEFAULTS, **(p or {})}
    g = course_geometry(p)
    ch, f, gf = p["curb_h"], p["friction"], p["grass_friction"]
    z_top = g["z_top"]
    x_side = 0.9 + p["sidewalk_w"]           # end of the sidewalk
    x_flat = x_side + p["drive_ramp_len"]    # top of the driveway ramp
    wall_x = g["wall_x"]
    W = 12.0                                 # half width of the lot model
    dw = 1.5                                 # driveway half width (10 ft driveway)
    geoms = []
    # --- street side: curb, parkway grass, apron
    if p["curb_cut"]:
        geoms.append(_ramp("apron", 0.0, p["apron_len"], 0.0, ch, -dw, dw, "concrete", f))
        for s, (y0, y1) in enumerate([(-W, -dw), (dw, W)]):
            geoms.append(_box(f"parkway{s}", (p["apron_len"] / 2 + 0.08, (y0 + y1) / 2, ch / 2),
                              (p["apron_len"] / 2 - 0.08, (y1 - y0) / 2, ch / 2), mat="grass", friction=gf))
            geoms.append(_box(f"curb{s}", (0.08, (y0 + y1) / 2, ch / 2), (0.08, (y1 - y0) / 2, ch / 2),
                              mat="concrete", friction=f))
    else:
        geoms.append(_box("parkway", (p["apron_len"] / 2 + 0.08, 0, ch / 2),
                          (p["apron_len"] / 2 - 0.08, W, ch / 2), mat="grass", friction=gf))
        geoms.append(_box("curb", (0.08, 0, ch / 2), (0.08, W, ch / 2), mat="concrete", friction=f))
        geoms.append(_box("drive_lip", (p["apron_len"] / 2 + 0.08, 0, ch / 2 + 0.001),
                          (p["apron_len"] / 2 - 0.08, dw, ch / 2), mat="concrete", friction=f))
    # --- public sidewalk (full width)
    geoms.append(_box("sidewalk", ((0.9 + x_side) / 2, 0, ch / 2), (p["sidewalk_w"] / 2, W, ch / 2),
                      mat="concrete", friction=f))
    # --- sloped driveway and the sloped lawn beside it
    geoms.append(_ramp("drive_ramp", x_side, x_flat, ch, z_top, -dw, dw, "concrete", f))
    geoms.append(_ramp("lawn_ramp0", x_side, x_flat, ch - 0.002, z_top - 0.002, -W, -dw, "grass", gf))
    geoms.append(_ramp("lawn_ramp1", x_side, x_flat, ch - 0.002, z_top - 0.002, dw, W, "grass", gf))
    xe = wall_x + 6.0
    geoms.append(_box("drive_flat", ((x_flat + xe) / 2, 0, z_top / 2), ((xe - x_flat) / 2, dw, z_top / 2),
                      mat="concrete", friction=f))
    for s, (y0, y1) in enumerate([(-W, -dw), (dw, W)]):
        geoms.append(_box(f"lawn{s}", ((x_flat + xe) / 2, (y0 + y1) / 2, z_top / 2 - 0.001),
                          ((xe - x_flat) / 2, (y1 - y0) / 2, z_top / 2), mat="grass", friction=gf))
    # --- front walkway: leg 1 along +y, leg 2 along +x to the steps
    wx, wy = p["walk_x"], p["walk_y_end"]
    hw = 0.5  # 40 in wide walkway
    y_lip0, y_lip1 = 2.6, 3.4
    zt = z_top + 0.002
    geoms.append(_box("walk1a", (wx, (dw + y_lip0) / 2, zt / 2), (hw, (y_lip0 - dw) / 2, zt / 2), mat="concrete", friction=f))
    zl = zt + p["heave_lip"]
    geoms.append(_box("walk1_heave", (wx, (y_lip0 + y_lip1) / 2, zl / 2), (hw, (y_lip1 - y_lip0) / 2, zl / 2),
                      mat="concrete2", friction=f))
    geoms.append(_box("walk1b", (wx, (y_lip1 + wy + hw) / 2, zt / 2), (hw, (wy + hw - y_lip1) / 2, zt / 2),
                      mat="concrete", friction=f))
    geoms.append(_box("walk2", ((wx + hw + p["step_x"]) / 2, wy, zt / 2), ((p["step_x"] - wx - hw) / 2, hw, zt / 2),
                      mat="concrete", friction=f))
    # --- porch steps (solid stacked blocks) and porch slab
    for i in range(1, p["n_steps"] + 1):
        x0 = p["step_x"] + (i - 1) * p["tread"]
        top = z_top + i * p["riser"]
        half_y = (p["porch_w"] if i == p["n_steps"] else p["step_w"]) / 2
        geoms.append(_box(f"step{i}", ((x0 + wall_x) / 2, wy, top / 2), ((wall_x - x0) / 2, half_y, top / 2),
                          mat="concrete2" if i % 2 else "concrete", friction=f))
    pz = g["porch_z"]
    geoms.append(_box("door_mat", (wall_x - 0.4, wy, pz + p["mat_h"] / 2), (0.3, 0.45, p["mat_h"] / 2),
                      rgba="0.35 0.22 0.15 1", friction=1.0))
    # --- house, door, garage (collidable walls)
    geoms.append(_box("house", (wall_x + 4.0, wy + 3.5, 1.5 + pz / 2), (4.0, 5.0, 1.5 + pz / 2), mat="brick"))
    geoms.append(_box("door", (wall_x - 0.01, wy, pz + 1.02), (0.02, 0.46, 1.02), rgba="0.30 0.12 0.10 1"))
    geoms.append(_box("garage", (wall_x + 6.0, -0.3, 1.4), (4.6, 2.2, 1.4), mat="brick"))
    geoms.append(_box("garage_door", (wall_x + 1.39, -0.3, z_top + 1.1), (0.02, 1.6, 1.1), rgba="0.92 0.92 0.9 1",
                      contype=0, conaffinity=0))
    geoms.append(_box("roof", (wall_x + 4.0, wy + 1.0, 3.4 + pz), (4.6, 7.6, 0.25), rgba="0.32 0.30 0.30 1",
                      contype=0, conaffinity=0))
    # decorative bushes, tree, mailbox (no collision)
    deco = []
    for k, (bx, by) in enumerate([(p["step_x"] + 0.3, wy - 1.7), (p["step_x"] + 0.3, wy + 1.7),
                                  (wall_x - 0.4, wy - 1.9), (wall_x - 0.4, wy + 1.9)]):
        deco.append(f'<geom type="ellipsoid" size="0.4 0.4 0.3" pos="{bx} {by} {z_top + 0.15}" rgba="0.18 0.38 0.16 1" contype="0" conaffinity="0"/>')
    deco.append(f'<geom type="cylinder" size="0.12 1.4" pos="3.8 4.5 {z_top + 1.2}" rgba="0.36 0.25 0.15 1" contype="0" conaffinity="0"/>')
    deco.append(f'<geom type="sphere" size="1.4" pos="3.8 4.5 {z_top + 3.2}" rgba="0.22 0.42 0.18 1" contype="0" conaffinity="0"/>')
    deco.append(f'<geom type="box" size="0.03 0.03 0.5" pos="0.4 -2.2 {ch + 0.5}" rgba="0.2 0.2 0.2 1" contype="0" conaffinity="0"/>')
    deco.append(f'<geom type="box" size="0.25 0.12 0.12" pos="0.4 -2.2 {ch + 1.05}" rgba="0.15 0.2 0.35 1" contype="0" conaffinity="0"/>')
    # the delivery vehicle parked at the curb (visual only)
    deco.append('<geom type="box" size="1.0 2.4 0.9" pos="-1.35 -4.1 1.05" rgba="0.92 0.93 0.95 1" contype="0" conaffinity="0"/>')
    deco.append('<geom type="box" size="1.0 0.02 0.7" pos="-1.35 -1.69 1.05" rgba="0.15 0.17 0.2 1" contype="0" conaffinity="0"/>')
    for wy_ in (-2.4, -5.8):
        for wx_ in (-0.38, -2.32):
            deco.append(f'<geom type="cylinder" size="0.36 0.12" pos="{wx_} {wy_} 0.36" euler="1.5708 0 0" rgba="0.08 0.08 0.08 1" contype="0" conaffinity="0"/>')
    return "\n".join(geoms + deco), g, p


ASSETS = """
<texture name="sky" type="skybox" builtin="gradient" rgb1="0.62 0.78 0.95" rgb2="0.95 0.97 1.0" width="256" height="256"/>
<texture name="asphalt" type="2d" builtin="flat" rgb1="0.20 0.20 0.22" mark="random" random="0.15" markrgb="0.35 0.35 0.35" width="256" height="256"/>
<texture name="grass" type="2d" builtin="flat" rgb1="0.33 0.52 0.22" mark="random" random="0.25" markrgb="0.45 0.62 0.28" width="256" height="256"/>
<texture name="concrete" type="2d" builtin="flat" rgb1="0.80 0.79 0.76" mark="random" random="0.08" markrgb="0.68 0.67 0.65" width="128" height="128"/>
<texture name="brick" type="2d" builtin="checker" rgb1="0.62 0.36 0.28" rgb2="0.70 0.44 0.34" width="64" height="64"/>
<material name="asphalt" texture="asphalt" texrepeat="12 12"/>
<material name="grass" texture="grass" texrepeat="6 6" texuniform="true"/>
<material name="concrete" texture="concrete" texrepeat="2 2" texuniform="true"/>
<material name="concrete2" texture="concrete" texrepeat="2 2" texuniform="true" rgba="0.93 0.93 0.93 1"/>
<material name="brick" texture="brick" texrepeat="10 6" texuniform="true"/>
"""
