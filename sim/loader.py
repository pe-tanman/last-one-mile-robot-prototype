"""In-van loading system: staging shelves + 4-axis ceiling gantry with a suction pad + slide-out rear lift.

The delivery robot docks on a platform at the rear doorway of a high-roof cargo van. Parcels sit on waist-high
staging shelves along both walls, pre-sorted in delivery order. For each delivery the gantry
  1. moves over the next parcel (X along the van, Y across), turns its wrist to the parcel's yaw,
  2. lowers the suction pad onto the parcel top and grips it (MuJoCo adhesion actuator),
  3. lifts, travels along the shelf side, then across to the robot (keeps clear of the open tray lid),
  4. lowers the parcel square into the robot's self-leveling tray and releases it 1.5 cm above the tray floor.
Then the tray lid closes, the platform slides out of the rear doorway and lowers 0.55 m to the street.

  python loader.py                                  # load 6 parcels into quad_l, then deploy; prints JSON
  python loader.py --robot tracker --video ../out/videos/loader.mp4
  python loader.py --grade 0.05 --crown 0.02 --seed 3   # van parked on a 5% hill with a 2% road crown
Coordinates: x from the front bulkhead toward the rear doors, y to the van's left, z up from the street.
"""
import argparse, json, math, os, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robots as R
import quadruped as Q
from robots import RC, VIS

FLOOR = 0.55                 # cargo floor height above the street
VAN_L, VAN_HW, VAN_H = 3.30, 0.875, 1.90
SHELF_TOP = FLOOR + 0.62     # staging shelf surface
SHELF_IN = 0.42              # |y| of the shelf's aisle edge
SHELF_Y = 0.65               # |y| of parcel centers on the shelves
Z_RAIL = FLOOR + 1.80        # gantry Y-rail height (under the roof)
PAD_DROP = 0.16              # pad bottom below the rail at Z stroke 0
DOCK_X = 2.62                # platform center when stowed
PLAT_TOP = FLOOR + 0.04
LIFT_OUT = 1.60              # platform slide-out travel (hind knees must clear the floor edge before lowering)
TRAY_MAX = dict(L=0.46, W=0.32, H=0.24)      # largest parcel the cargo tray takes (inner 0.52 x 0.36, walls 0.20)

PARCEL = 'contype="7" conaffinity="7" group="2"'
PAD = 'contype="4" conaffinity="4" group="2"'
WORLD = 'contype="1" conaffinity="2"'


def _box(name, c, h, rgba, extra=""):
    return (f'<geom name="{name}" type="box" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}" size="{h[0]:.4f} {h[1]:.4f} {h[2]:.4f}" '
            f'rgba="{rgba}" {extra}/>')


def van_xml():
    """Van shell, shelves with lips, gantry rails. The near (right, -y) wall and roof are see-through for viewing."""
    g = []
    W = WORLD + ' friction="0.8 0.005 0.0001"'
    # chassis, cargo floor, walls, roof, bulkhead
    g.append(_box("van_chassis", (VAN_L / 2, 0, FLOOR - 0.17), (VAN_L / 2 + 0.05, VAN_HW + 0.05, 0.15), "0.25 0.27 0.30 1", VIS))
    g.append(_box("floor", (VAN_L / 2, 0, FLOOR - 0.01), (VAN_L / 2, VAN_HW, 0.01), "0.36 0.37 0.38 1", W))
    g.append(_box("wall_L", (VAN_L / 2, VAN_HW + 0.02, FLOOR + VAN_H / 2), (VAN_L / 2, 0.02, VAN_H / 2), "0.93 0.94 0.95 1", W))
    g.append(_box("wall_R", (VAN_L / 2, -VAN_HW - 0.02, FLOOR + VAN_H / 2), (VAN_L / 2, 0.02, VAN_H / 2), "0.93 0.94 0.95 0.12", W))
    g.append(_box("roof", (VAN_L / 2, 0, FLOOR + VAN_H + 0.02), (VAN_L / 2, VAN_HW + 0.04, 0.02), "0.93 0.94 0.95 0.08", W))
    g.append(_box("bulkhead", (-0.02, 0, FLOOR + VAN_H / 2), (0.02, VAN_HW, VAN_H / 2), "0.80 0.81 0.83 1", W))
    for k, x in enumerate((0.55, VAN_L - 0.55)):
        for s in (1, -1):
            g.append(f'<geom type="cylinder" pos="{x} {s*(VAN_HW-0.05):.3f} 0.36" size="0.36 0.11" zaxis="0 1 0" rgba="0.08 0.08 0.09 1" {VIS}/>')
    # staging shelves (cabinet + aisle lip + wall lip), both sides
    for s, side in ((1, "L"), (-1, "R")):
        yc = s * (SHELF_IN + VAN_HW) / 2
        hy = (VAN_HW - SHELF_IN) / 2
        g.append(_box(f"shelf_{side}", (VAN_L / 2, yc, (FLOOR + SHELF_TOP) / 2), (VAN_L / 2 - 0.05, hy, (SHELF_TOP - FLOOR) / 2),
                      "0.55 0.60 0.66 1", W))
        g.append(_box(f"lip_{side}", (VAN_L / 2, s * (SHELF_IN + 0.01), SHELF_TOP + 0.02), (VAN_L / 2 - 0.05, 0.01, 0.02),
                      "0.95 0.75 0.10 1", W))
    # gantry X rails on the roof (visual)
    for s in (1, -1):
        g.append(_box(f"xrail_{s}", (VAN_L / 2, s * (VAN_HW - 0.06), Z_RAIL + 0.04), (VAN_L / 2 - 0.05, 0.025, 0.03), "0.20 0.22 0.25 1", VIS))
    # street behind the van
    g.append(f'<geom name="street" type="plane" pos="2 0 0" size="12 8 0.1" rgba="0.27 0.28 0.30 1" {W}/>')
    return "\n".join(g)


def gantry_xml():
    return f'''
<body name="gx" pos="1.6 0 {Z_RAIL + 0.04}" gravcomp="1">
  <joint name="gx_j" type="slide" axis="1 0 0" range="-1.5 1.55" damping="40" armature="2"/>
  <geom type="box" size="0.06 {VAN_HW - 0.04:.3f} 0.035" rgba="0.15 0.42 0.62 1" mass="9" {VIS}/>
  <body name="gy" pos="0 0 -0.06" gravcomp="1">
    <joint name="gy_j" type="slide" axis="0 1 0" range="-0.72 0.72" damping="30" armature="1"/>
    <geom type="box" size="0.09 0.08 0.04" rgba="0.12 0.13 0.15 1" mass="4" {VIS}/>
    <body name="gz" pos="0 0 -0.04" gravcomp="1">
      <joint name="gz_j" type="slide" axis="0 0 -1" range="0 1.25" damping="30" armature="1"/>
      <geom type="box" size="0.03 0.03 0.30" pos="0 0 0.25" rgba="0.80 0.82 0.85 1" mass="3" {VIS}/>
      <body name="wrist" pos="0 0 -0.08" gravcomp="1">
        <joint name="yaw_j" type="hinge" axis="0 0 1" range="-3.2 3.2" damping="1" armature="0.05"/>
        <geom type="cylinder" size="0.04 0.03" rgba="0.12 0.13 0.15 1" mass="0.8" {VIS}/>
        <body name="pad" pos="0 0 -0.065">
          <geom name="pad" type="box" size="0.07 0.07 0.012" rgba="0.95 0.45 0.10 1" mass="0.4"
                friction="1.2 0.01 0.001" margin="0.012" gap="0.012" {PAD}/>
        </body>
      </body>
    </body>
  </body>
</body>
<site name="pad_ref" pos="0 0 0"/>'''


def parcels(rng, n, max_mass=7.0, lopsided=False):
    """Random parcels (within the tray limits) placed on the shelves in slots; delivery order alternates sides randomly."""
    out, cursor = [], {1: 0.15, -1: 0.15}
    for i in range(n):
        L = rng.uniform(0.15, TRAY_MAX["L"]); Wd = rng.uniform(0.10, min(TRAY_MAX["W"], L)); H = rng.uniform(0.05, TRAY_MAX["H"])
        m = float(rng.uniform(0.3, max_mass))
        s = 1 if (i % 2 == 0) ^ (rng.uniform() < 0.3) else -1
        if cursor[s] + L > VAN_L - 0.12:
            s = -s
        x = cursor[s] + L / 2 + 0.02
        cursor[s] = x + L / 2 + 0.05
        y = s * SHELF_Y + rng.uniform(-0.04, 0.04)
        yaw = rng.uniform(-0.14, 0.14)
        off = float(rng.choice([-1, 1]) * rng.uniform(0.25, 0.4) * L) if lopsided else 0.0
        out.append(dict(i=i, L=L, W=Wd, H=H, m=m, x=x, y=y, yaw=yaw, side=s, off=off,
                        mu=float(rng.uniform(0.35, 0.6))))
    return out


def parcel_xml(p):
    c = ("0.72 0.55 0.36 1", "0.66 0.50 0.33 1", "0.80 0.66 0.46 1")[p["i"] % 3]
    return (f'<body name="p{p["i"]}" pos="{p["x"]:.4f} {p["y"]:.4f} {SHELF_TOP + p["H"]/2 + 0.002:.4f}" euler="0 0 {p["yaw"]:.4f}">'
            f'<freejoint name="p{p["i"]}_j"/>'
            f'<geom name="pk{p["i"]}" type="box" size="{p["L"]/2:.4f} {p["W"]/2:.4f} {p["H"]/2:.4f}" mass="{p["m"]:.3f}" rgba="{c}" '
            f'friction="{p["mu"]:.2f} 0.005 0.0001" {PARCEL}/>'
            + (f'<geom type="box" pos="{p["off"]:.4f} 0 {-p["H"]/4:.4f}" size="0.03 0.03 0.02" mass="{1.5*p["m"]:.3f}" '
               f'rgba="0 0 0 0" contype="0" conaffinity="0" group="3"/>' if p.get("off") else "") +
            f'<geom type="box" size="{p["L"]/2+0.001:.4f} 0.018 {p["H"]/2+0.001:.4f}" rgba="0.86 0.80 0.64 1" mass="0" {VIS}/>'
            f'<geom type="box" size="0.05 0.035 0.0015" pos="0 0 {p["H"]/2+0.001:.4f}" rgba="0.97 0.97 0.97 1" mass="0" {VIS}/></body>')


def build(design="quad_l", seed=0, n=6, grade=0.0, crown=0.0, max_mass=7.0, suction=400.0, lopsided=False):
    rng = np.random.default_rng(seed)
    ps = parcels(rng, n, max_mass, lopsided)
    if lopsided:          # hidden weight: 60% of the parcel's mass sits in one end
        for p in ps:
            p["m_total"] = p["m"]; p["m"] = p["m"] / 2.5
    rxml, meta = R.BUILDERS[design](friction=1.0)
    quad = "leg" in meta.extra
    z0 = PLAT_TOP + (meta.extra["h_nom"] + meta.extra["foot_r"] + 0.003 if quad else meta.spawn_z)
    act = []
    for j, r, *_ in meta.wheels:            # wheels/tracks hold still (velocity servo at 0 = brake)
        tq = meta.extra.get("wheel_torque", 25)
        act.append(f'<velocity joint="{j}" kv="{3000.0 * r * r:.3f}" forcerange="-{tq} {tq}" forcelimited="true"/>')
    if design == "tracker":
        act += [f'<position joint="flip{s}_j" kp="1500" kv="40" forcerange="-150 150" forcelimited="true"/>' for s in "LR"]
    act += meta.extra.get("actuators", [])
    act += ['<position name="tray" joint="tray_j" kp="600" kv="30" forcerange="-150 150" forcelimited="true"/>',
            '<position name="lid" joint="lid_j" kp="30" kv="2" forcerange="-20 20" forcelimited="true"/>',
            '<position name="ax" joint="gx_j" kp="6000" kv="900" forcerange="-600 600" forcelimited="true"/>',
            '<position name="ay" joint="gy_j" kp="4000" kv="550" forcerange="-400 400" forcelimited="true"/>',
            '<position name="az" joint="gz_j" kp="9000" kv="700" forcerange="-500 500" forcelimited="true"/>',
            '<position name="ayaw" joint="yaw_j" kp="60" kv="6" forcerange="-20 20" forcelimited="true"/>',
            f'<adhesion name="suction" body="pad" ctrlrange="0 1" gain="{suction}"/>',
            '<position name="lx" joint="lift_x" kp="20000" kv="3000" forcerange="-2000 2000" forcelimited="true"/>',
            '<position name="lz" joint="lift_z" kp="40000" kv="6000" forcerange="-3000 3000" forcelimited="true"/>']
    # gravity tilted: van parked nose-up on a grade (pitch) and on a crowned road (roll)
    gx_, gy_ = math.atan(grade), math.atan(crown)
    gvec = 9.81 * np.array([-math.sin(gx_), math.sin(gy_), -math.cos(gx_) * math.cos(gy_)])
    xml = f"""<mujoco model="van_loader">
<compiler angle="radian" autolimits="true"/>
<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10" gravity="{gvec[0]:.4f} {gvec[1]:.4f} {gvec[2]:.4f}"/>
<visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/><headlight ambient="0.4 0.4 0.4" diffuse="0.5 0.5 0.5"/></visual>
<asset><texture name="sky" type="skybox" builtin="gradient" rgb1="0.62 0.78 0.95" rgb2="0.95 0.97 1.0" width="256" height="256"/></asset>
<worldbody>
<light directional="true" pos="0 0 6" dir="-0.3 0.4 -1" diffuse="0.6 0.6 0.58" castshadow="true"/>
<light pos="1.6 0 {FLOOR + 1.7}" dir="0 0 -1" diffuse="0.35 0.35 0.33" castshadow="false"/>
{van_xml()}
{gantry_xml()}
<body name="lift" pos="{DOCK_X} 0 {PLAT_TOP - 0.02}">
  <joint name="lift_x" type="slide" axis="1 0 0" range="0 {LIFT_OUT}" damping="200" armature="5"/>
  <geom type="box" pos="0 0.47 0.0" size="0.68 0.02 0.03" rgba="0.20 0.21 0.23 1" mass="8" {VIS}/>
  <geom type="box" pos="0 -0.47 0.0" size="0.68 0.02 0.03" rgba="0.20 0.21 0.23 1" mass="8" {VIS}/>
  <geom type="box" pos="0.64 0.47 -0.27" size="0.03 0.02 0.30" rgba="0.20 0.21 0.23 1" mass="2" {VIS}/>
  <geom type="box" pos="0.64 -0.47 -0.27" size="0.03 0.02 0.30" rgba="0.20 0.21 0.23 1" mass="2" {VIS}/>
  <body name="lift_v">
    <joint name="lift_z" type="slide" axis="0 0 1" range="-{FLOOR:.3f} 0" damping="400" armature="10"/>
    <geom name="platform" type="box" size="0.66 0.40 0.02" mass="30" rgba="0.30 0.32 0.35 1" friction="1.0 0.005 0.0001" {WORLD}/>
    <geom type="box" pos="0 0.40 0.035" size="0.66 0.012 0.035" rgba="0.95 0.75 0.10 1" mass="1" {WORLD}/>
    <geom type="box" pos="0 -0.40 0.035" size="0.66 0.012 0.035" rgba="0.95 0.75 0.10 1" mass="1" {WORLD}/>
  </body>
</body>
<body name="robot" pos="{DOCK_X - 0.02} 0 {z0:.4f}"><freejoint name="root"/>
{rxml}
</body>
{''.join(parcel_xml(p) for p in ps)}
</worldbody>
<equality>{meta.extra.get('equality', '')}</equality>
<actuator>{''.join(act)}</actuator>
</mujoco>"""
    return xml, meta, ps


class Loader:
    """Runs the load cycles and the deploy, records metrics and (optionally) video frames."""
    VMAX = dict(x=1.0, y=0.8, z=0.6, yaw=2.0)
    AMAX = 3.0                     # m/s^2 peak axis acceleration (the parcel feels about 0.3 g sideways)
    REL_H = 0.015                  # release height above the tray floor
    MARGIN = 1.25                  # weigh check: pad force must exceed parcel load by this factor

    def __init__(self, design="quad_l", seed=0, n=6, grade=0.0, crown=0.0, max_mass=7.0, suction=400.0,
                 speed=1.0, video=None, size=(960, 540), noise_xy=0.0, noise_yaw=0.0, lopsided=False,
                 recheck=True, weigh=True):
        self.design = design
        xml, self.meta, self.ps = build(design, seed, n, grade, crown, max_mass, suction, lopsided)
        self.rng = np.random.default_rng(seed + 1000)
        self.noise_xy, self.noise_yaw = noise_xy, noise_yaw
        self.suction, self.recheck, self.weigh = suction, recheck, weigh
        self.m = m = mujoco.MjModel.from_xml_string(xml)
        self.d = d = mujoco.MjData(m)
        self.speed = speed
        jq = lambda n_: m.jnt_qposadr[m.joint(n_).id]
        self.aid = {m.actuator(i).name or m.joint(m.actuator_trnid[i, 0]).name: i for i in range(m.nu)}
        self.ax = {k: m.actuator(k).id for k in ("ax", "ay", "az", "ayaw", "suction", "lx", "lz", "tray", "lid")}
        self.q = {k: jq(j) for k, j in (("x", "gx_j"), ("y", "gy_j"), ("z", "gz_j"), ("yaw", "yaw_j"))}
        self.sp = dict(x=0.0, y=0.0, z=0.0, yaw=0.0)            # gantry setpoints (joint space)
        self.pad_gid = m.geom("pad").id
        self.rid = m.body("robot").id
        self.tray_gid = m.geom("tray_floor").id
        if "leg" in self.meta.extra:                             # quadruped: hold the standing pose
            c = Q.QuadController.__new__(Q.QuadController); c.L = self.meta.extra["leg"]
            a, q1, q2 = c.ik(np.array([0.0, 0.0, -self.meta.extra["h_nom"]]))
            for nm, _, _ in Q.LEGS:
                for j, v in zip(("abd", "hip", "knee"), (a, q1, q2)):
                    jid = m.joint(f"{nm}_{j}").id
                    d.qpos[m.jnt_qposadr[jid]] = v
                    d.ctrl[[i for i in range(m.nu) if m.actuator_trnid[i, 0] == jid][0]] = v
        if self.design == "tracker":
            for s in "LR":
                d.ctrl[[i for i in range(m.nu) if m.actuator_trnid[i, 0] == m.joint(f"flip{s}_j").id][0]] = 1.25
        mujoco.mj_forward(m, d)
        self.frames, self.video, self.next_frame = [], video, 0.0
        if video:
            self.renderer = mujoco.Renderer(m, size[1], size[0])
            self.cam = mujoco.MjvCamera()
            self.cam.lookat[:] = (2.2, 0.0, FLOOR + 0.75); self.cam.distance, self.cam.azimuth, self.cam.elevation = 4.8, 58, -28
        self.log, self.cycles = [], []
        self.status = "init"
        self.vel_hist = {}

    # ---------------- low level
    def pad_z(self, zq):           # pad bottom height for a Z-axis setpoint
        return Z_RAIL + 0.04 - 0.06 - 0.04 - 0.08 - 0.065 - 0.012 - zq

    def zq_for(self, pad_bottom):
        return self.pad_z(0.0) - pad_bottom

    def gx_for(self, x):
        return x - 1.6

    def tray_top(self):
        g = self.d.geom_xpos[self.tray_gid]
        return np.array([g[0], g[1], g[2] + 0.008])

    def step(self, k=1):
        d, m = self.d, self.m
        for _ in range(k):
            d.ctrl[self.ax["ax"]] = self.sp["x"]; d.ctrl[self.ax["ay"]] = self.sp["y"]
            d.ctrl[self.ax["az"]] = self.sp["z"]; d.ctrl[self.ax["ayaw"]] = self.sp["yaw"]
            mujoco.mj_step(m, d)
            if self.video and d.time >= self.next_frame:
                self.renderer.update_scene(d, self.cam)
                self.frames.append((self.renderer.render().copy(), d.time, self.status))
                self.next_frame += 1 / 30
            if self.carry is not None and int(round(d.time / m.opt.timestep)) % 5 == 0:
                b = m.body(f"p{self.carry}").id
                v = d.qvel[m.jnt_dofadr[m.joint(f"p{self.carry}_j").id]: m.jnt_dofadr[m.joint(f"p{self.carry}_j").id] + 3].copy()
                self.vel_hist.setdefault(self.carry, []).append((d.time, v))

    carry = None
    acc_cap = None

    def wait(self, t):
        self.step(int(t / self.m.opt.timestep))

    def move(self, dt_min=0.0, **tgt):
        """Synchronized minimum-jerk move of the given gantry axes to joint targets."""
        start = {k: self.sp[k] for k in tgt}
        T = dt_min
        for k, v in tgt.items():
            D = abs(v - start[k])
            vmax = self.VMAX[k] * self.speed
            amax = (self.AMAX if k != "yaw" else 8.0) * self.speed
            if self.acc_cap is not None and k != "yaw":
                amax = min(amax, self.acc_cap)
            T = max(T, 1.875 * D / vmax, math.sqrt(5.77 * D / amax) if D > 0 else 0)
        n = max(1, int(T / self.m.opt.timestep))
        for i in range(1, n + 1):
            s = i / n
            s5 = s ** 3 * (10 - 15 * s + 6 * s * s)
            for k, v in tgt.items():
                self.sp[k] = start[k] + (v - start[k]) * s5
            self.step()
            if self.dropped():
                return False
        self.step(int(0.15 / self.m.opt.timestep))           # settle
        return not self.dropped()

    def dropped(self):
        if self.carry is None:
            return False
        p = self.d.xpos[self.m.body(f"p{self.carry}").id]
        pad = self.d.geom_xpos[self.pad_gid]
        return (pad[2] - p[2]) > self.ps[self.carry]["H"] / 2 + 0.05

    def pad_touching(self, i):
        gid = self.m.geom(f"pk{i}").id
        for k in range(self.d.ncon):
            c = self.d.contact[k]
            if {c.geom1, c.geom2} == {gid, self.pad_gid} and c.dist < 0.006:
                return True
        return False

    # ---------------- one parcel
    def load(self, i):
        m, d, P = self.m, self.d, self.ps[i]
        t0 = d.time
        self.status = f"parcel {i+1}: pick"
        bid = m.body(f"p{i}").id
        pos = d.xpos[bid].copy()
        R_ = d.xmat[bid].reshape(3, 3)
        yaw = math.atan2(R_[1, 0], R_[0, 0])
        top = pos[2] + P["H"] / 2
        # perception error on the parcel pose (the 3D camera's estimate, not the truth)
        pos[:2] += self.rng.normal(0, self.noise_xy, 2) if self.noise_xy else 0.0
        yaw += self.rng.normal(0, self.noise_yaw) if self.noise_yaw else 0.0
        z_safe = self.zq_for(FLOOR + 1.55)
        # travel at safe height: X first (along the shelf side), then Y over the parcel, wrist to parcel yaw
        self.move(z=z_safe)
        self.move(x=self.gx_for(pos[0]), y=float(np.clip(pos[1], -0.7, 0.7)), yaw=yaw)
        self.move(z=self.zq_for(top + 0.05))
        # slow final approach until the pad touches the parcel top
        target = self.zq_for(top - 0.004)
        while self.sp["z"] < target and not self.pad_touching(i):
            self.sp["z"] = min(target, self.sp["z"] + 0.12 * self.m.opt.timestep)
            self.step()
        d.ctrl[self.ax["suction"]] = 1.0
        self.wait(0.35)
        self.carry = i
        self.acc_cap = None
        rejected = False
        if self.weigh:
            # test lift 2 cm and weigh the parcel on the Z axis (motor current; +-5% error)
            self.move(z=self.sp["z"] - 0.02, dt_min=0.4)
            m_est = P.get("m_total", P["m"]) * (1 + self.rng.normal(0, 0.05))
            a_ok = self.suction / self.MARGIN / max(m_est, 0.1) - 9.81      # keep a safety margin on the pad force
            if a_ok < 0.6:                                           # too heavy for this pad: put it back
                rejected = True
                self.move(z=self.sp["z"] + 0.02, dt_min=0.4)
            else:
                self.acc_cap = min(self.AMAX * self.speed, a_ok)
        ok = not rejected and self.move(z=z_safe)
        if ok:
            self.status = f"parcel {i+1}: to robot"
            tray = self.tray_top()
            yaw_w, dx, dy = 0.0, 0.0, 0.0
            if self.recheck:
                # second look: where does the parcel actually sit on the pad? (+-3 mm, +-0.5 deg)
                b = m.body(f"p{i}").id
                Rb = d.xmat[b].reshape(3, 3); pad = d.geom_xpos[self.pad_gid]; Rp = d.geom_xmat[self.pad_gid].reshape(3, 3)
                pad_yaw = math.atan2(Rp[1, 0], Rp[0, 0])
                delta = math.atan2(Rb[1, 0], Rb[0, 0]) - pad_yaw + self.rng.normal(0, 0.009)
                o = Rp[:2, :2].T @ (d.xpos[b][:2] - pad[:2]) + self.rng.normal(0, 0.003, 2)
                yaw_w = -delta
                c_, s_ = math.cos(yaw_w), math.sin(yaw_w)
                dx, dy = -(c_ * o[0] - s_ * o[1]), -(s_ * o[0] + c_ * o[1])
            ok = self.move(x=self.gx_for(tray[0] + dx))             # along the shelf side, clear of the lid
            ok = ok and self.move(y=float(tray[1] + dy), yaw=self.sp["yaw"] * 0 + yaw_w)
        if ok:
            tray = self.tray_top()
            self.status = f"parcel {i+1}: place"
            ok = self.move(z=self.zq_for(tray[2] + P["H"] + self.REL_H + 0.10))
            ok = ok and self.move(z=self.zq_for(tray[2] + P["H"] + self.REL_H), dt_min=0.8)
        d.ctrl[self.ax["suction"]] = 0.0
        self.acc_cap = None
        self.wait(0.3)
        self.carry = None
        self.move(z=z_safe)
        self.wait(0.8)                                       # let the parcel settle in the tray
        res = self.check(i) if not rejected else dict(ok=False, off_x=0, off_y=0, tilt_deg=0, yaw_deg=0)
        res.update(i=i, L=round(P["L"], 3), W=round(P["W"], 3), H=round(P["H"], 3), mass=round(P.get("m_total", P["m"]), 2),
                   cycle_s=round(d.time - t0, 2), dropped=not ok and not rejected, rejected=rejected, peak_g=self.peak_g(i))
        if not ok and res["ok"]:
            res["ok"] = False
        self.cycles.append(res)
        return res

    def check(self, i):
        """Parcel inside the tray walls, flat on the tray floor."""
        m, d, P = self.m, self.d, self.ps[i]
        b = m.body(f"p{i}").id
        tray_b = m.body("tray").id
        Rt = d.xmat[tray_b].reshape(3, 3)
        rel = Rt.T @ (d.xpos[b] - self.tray_top())
        Rp = Rt.T @ d.xmat[b].reshape(3, 3)
        tilt = math.degrees(math.acos(min(1.0, abs(Rp[2, 2]))))
        yaw = math.degrees(math.atan2(Rp[1, 0], Rp[0, 0]))
        inside = abs(rel[0]) < 0.26 and abs(rel[1]) < 0.18 and abs(rel[2] - P["H"] / 2) < 0.03
        return dict(ok=bool(inside and tilt < 8), off_x=round(float(rel[0]), 3), off_y=round(float(rel[1]), 3),
                    tilt_deg=round(tilt, 1), yaw_deg=round(yaw, 1))

    def peak_g(self, i):
        h = self.vel_hist.get(i, [])
        if len(h) < 6:
            return 0.0
        t = np.array([a for a, _ in h]); v = np.array([b for _, b in h])
        acc = np.diff(v, axis=0) / np.diff(t)[:, None]
        k = 4
        acc = np.array([np.convolve(acc[:, j], np.ones(k) / k, mode="valid") for j in range(3)]).T
        return round(float(np.max(np.linalg.norm(acc, axis=1)) / 9.81), 2)

    def deliver(self, i):
        """The robot leaves with parcel i and comes back empty: remove the parcel from the tray (bookkeeping)."""
        m, d = self.m, self.d
        ja = m.jnt_qposadr[m.joint(f"p{i}_j").id]
        d.qpos[ja:ja + 3] = (-3.0 - i * 0.6, 3.0, 0.2)
        d.qvel[m.jnt_dofadr[m.joint(f"p{i}_j").id]: m.jnt_dofadr[m.joint(f"p{i}_j").id] + 6] = 0
        mujoco.mj_forward(m, d)

    # ---------------- deploy to the street
    def deploy(self):
        m, d = self.m, self.d
        t0 = d.time
        r0 = d.xpos[self.rid].copy()
        self.status = "close lid"
        d.ctrl[self.ax["lid"]] = 0.0
        self.move(x=self.gx_for(1.0), y=0.0, z=0.0)
        self.wait(0.8)
        max_tilt = 0.0
        self.status = "slide out"
        for name, tgt, v, key in (("lx", LIFT_OUT, 0.30, "slide out"), ("lz", -(FLOOR - 0.02), 0.12, "lower")):
            self.status = key
            a = self.ax[name]; q0 = float(d.ctrl[a]); n = int(abs(tgt - q0) / v / m.opt.timestep * 1.3)
            for k in range(1, n + 1):
                s = k / n; d.ctrl[a] = q0 + (tgt - q0) * s ** 3 * (10 - 15 * s + 6 * s * s)
                self.step()
                R_ = d.xmat[self.rid].reshape(3, 3)
                max_tilt = max(max_tilt, math.degrees(math.acos(min(1.0, R_[2, 2]))))
            self.wait(0.5)
        self.status = "on the street"
        self.wait(1.0)
        r1 = d.xpos[self.rid]
        return dict(deploy_s=round(d.time - t0, 1), robot_drop_m=round(float(r0[2] - r1[2]), 3),
                    robot_slide_m=round(float(r1[0] - r0[0]), 3), max_robot_tilt_deg=round(max_tilt, 1),
                    parcel_in_tray=self.check(self.last)["ok"] if self.last is not None else None)

    last = None

    def run(self, deploy=True):
        d = self.d
        self.status = "dock: open lid"
        d.ctrl[self.ax["lid"]] = 1.9
        self.wait(1.0)
        for i in range(len(self.ps)):
            res = self.load(i)
            self.last = i
            if i < len(self.ps) - 1:
                self.deliver(i)
        out = dict(design=self.design, n=len(self.ps), loaded=sum(c["ok"] for c in self.cycles), cycles=self.cycles)
        if deploy:
            d.ctrl[self.ax["lid"]] = 0.0
            out["deploy"] = self.deploy()
        if self.video and self.frames:
            save_video(self.frames, self.video, out)
        return out


def save_video(frames, path, out):
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22)
    except Exception:
        font = ImageFont.load_default()
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    w = imageio.get_writer(path, fps=30, quality=7, macro_block_size=1)
    for img, t, status in frames:
        im = Image.fromarray(img); dr = ImageDraw.Draw(im)
        dr.rectangle([0, 0, im.width, 34], fill=(15, 18, 20))
        dr.text((12, 6), f"Van loader  |  {out['design']}  |  {status}", font=font, fill=(235, 235, 235))
        dr.text((im.width - 120, 6), f"t={t:5.1f}s", font=font, fill=(235, 200, 90))
        w.append_data(np.asarray(im))
    w.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default="quad_l", choices=list(R.BUILDERS))
    ap.add_argument("--n", type=int, default=6, help="parcels on the shelves")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--grade", type=float, default=0.0, help="road grade the van is parked on (0.05 = 5%%)")
    ap.add_argument("--crown", type=float, default=0.0, help="road cross-slope (0.02 = 2%%)")
    ap.add_argument("--max-mass", type=float, default=7.0)
    ap.add_argument("--suction", type=float, default=400.0, help="suction pad holding force, N")
    ap.add_argument("--speed", type=float, default=1.0, help="gantry speed/accel scale")
    ap.add_argument("--video")
    ap.add_argument("--no-recheck", action="store_true", help="skip the second look at the parcel on the pad")
    ap.add_argument("--no-weigh", action="store_true", help="skip the weigh check / payload-aware acceleration")
    a = ap.parse_args()
    L = Loader(a.robot, a.seed, a.n, a.grade, a.crown, a.max_mass, a.suction, a.speed, a.video,
               recheck=not a.no_recheck, weigh=not a.no_weigh)
    print(json.dumps(L.run()))
