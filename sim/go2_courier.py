"""Go2 Courier: a Unitree Go2 Air carrying a belt-floor cargo module, as MJCF + stance kinematics + drop-off sim.

Cargo module (all numbers in the Go2 base frame: x forward, z up, origin at the trunk center):
  * mounts on four standoffs on the Go2 back, bottom plate at z = 0.085 (clears the hip motors at full abduction)
  * outer 0.44 x 0.30 x 0.235 m, inner bay 0.38 x 0.27 x 0.19 m; parcels up to 0.36 x 0.24 x 0.18 m, 4.5 kg
  * belt floor: motorized drum at the rear + idler at the front, belt top at z = 0.12; runs inward to load,
    outward to deliver (modeled here as 8 driven rollers)
  * rear gate hinged at the bottom rear edge: closed (vertical) while walking, flat (bridge) at the van dock,
    tilted 40 deg down as a slide at the door
  * front bump stop with a ToF sensor; parcel up to 4.5 kg; module about 2.0 kg -> 6.5 kg payload (Go2 Air ~7 kg)

  python go2_courier.py dropoff --video ../out/videos/go2_dropoff.mp4   # crouch, gate down, belt out
  python go2_courier.py dropoff-sweep --seeds 40                         # randomized drop-offs
"""
import argparse, json, math, os, re, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
GO2_DIR = os.path.join(HERE, "..", "third_party", "unitree_mujoco", "unitree_robots", "go2")   # official Unitree model
KP, KD = 60.0, 5.0          # leg PD gains, as in Unitree's Go2 stand example (low-level LowCmd)
TAU_MAX = dict(hip=23.7, thigh=23.7, calf=45.43)
LEG_ORDER = ("FR", "FL", "RR", "RL")    # SDK motor order

# ---------------------------------------------------------------- cargo module geometry (base frame)
MOD = dict(
    x0=-0.24, x1=0.20,            # module rear / front (outer)
    hw=0.15,                      # outer half width
    z0=0.085, z1=0.32,            # bottom plate / top cover (outer)
    floor=0.12,                   # belt top
    in_x0=-0.225, in_x1=0.155,    # inner bay (gate inner face to bump stop)
    in_hw=0.135, in_top=0.31,
    gate_len=0.19,                # hinge to tip
    roller_r=0.016, n_rollers=8,
    hatch=0.15,                   # rear roof hatch length
    ext_len=0.17,                 # telescoping ramp extension travel
    mass=2.0,
)
PARCEL_MAX = dict(L=0.36, W=0.24, H=0.18, m=4.5)   # W: the ramp passes between the hind legs (24.6 cm channel)
GATE = dict(closed=0.0, bridge=-math.pi / 2, slide=-math.pi / 2 - math.radians(40))   # hinge angle, axis +y

# Go2 leg geometry (from Unitree's model)
HIP = dict(x=0.1934, y=0.0465, off=0.0955, a=0.213, foot_r=0.022)
LEGS = (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1))

PARCEL_C = 'contype="7" conaffinity="7"'
MODC = 'contype="2" conaffinity="2" group="1"'
MODV = 'contype="0" conaffinity="0" group="1"'


def go2_parts():
    """Defaults, assets and the base body text of Unitree's official Go2 MJCF (unitree_mujoco, fetched into third_party)."""
    path = os.path.join(GO2_DIR, "go2.xml")
    if not os.path.exists(path):
        sys.path.insert(0, HERE)
        import fetch_go2
        fetch_go2.fetch()
    s = open(path).read()
    default = s[s.index("<default>") + len("<default>"): s.rindex("</default>")]
    asset = s[s.index("<asset>") + len("<asset>"): s.index("</asset>")]
    i0 = re.search(r'<body name="base(_link)?"', s).start()
    i1 = s.index("</worldbody>")
    body = s[i0: s.rindex("</body>", 0, i1) + len("</body>")]
    body = re.sub(r"<freejoint\s*/>", "", body, count=1)          # we add our own named freejoint
    body = re.sub(r'<body name="base(_link)?" pos="[^"]*"', '<body name="base" pos="0 0 0.445"', body, count=1)
    motors = s[s.index("<actuator>") + len("<actuator>"): s.index("</actuator>")]
    return default, asset, body, motors


def module_xml(gate_q=0.0):
    """Cargo module: collision shell (walls, roof, bump stop), gate on a hinge, 8 belt rollers. Visual details in Blender."""
    M = MOD
    xc, lx = (M["x0"] + M["x1"]) / 2, (M["x1"] - M["x0"]) / 2
    t = 0.006
    g = [
        # bottom plate (electronics bay underneath the belt) and standoffs
        f'<geom name="mod_base" type="box" pos="{xc:.3f} 0 {M["z0"] + 0.01:.3f}" size="{lx:.3f} {M["hw"]:.3f} 0.01" rgba="0.16 0.17 0.19 1" mass="0.45" {MODV}/>',
        *[f'<geom type="cylinder" pos="{sx*0.11:.3f} {sy*0.035:.3f} {(0.057 + M["z0"]) / 2:.3f}" size="0.008 {(M["z0"] - 0.057) / 2:.3f}" rgba="0.6 0.6 0.62 1" mass="0.02" {MODV}/>'
          for sx in (1, -1) for sy in (1, -1)],
        # side walls, front wall, roof
        f'<geom name="mod_wall_L" type="box" pos="{xc:.3f} {M["in_hw"] + t:.3f} {(M["z0"] + M["z1"]) / 2:.3f}" size="{lx:.3f} {t:.3f} {(M["z1"] - M["z0"]) / 2:.3f}" rgba="0.85 0.87 0.9 0.35" mass="0.18" {MODC}/>',
        f'<geom name="mod_wall_R" type="box" pos="{xc:.3f} {-M["in_hw"] - t:.3f} {(M["z0"] + M["z1"]) / 2:.3f}" size="{lx:.3f} {t:.3f} {(M["z1"] - M["z0"]) / 2:.3f}" rgba="0.85 0.87 0.9 0.35" mass="0.18" {MODC}/>',
        f'<geom name="mod_front" type="box" pos="{M["in_x1"] + 0.02:.3f} 0 {(M["z0"] + M["z1"]) / 2:.3f}" size="0.02 {M["in_hw"]:.3f} {(M["z1"] - M["z0"]) / 2:.3f}" rgba="0.12 0.13 0.15 1" mass="0.2" friction="0.5 0.005 0.0001" {MODC}/>',
        f'<geom name="mod_roof" type="box" pos="{(M["x0"] + M["hatch"] + M["x1"]) / 2:.3f} 0 {M["z1"] - 0.005:.3f}" size="{(M["x1"] - M["x0"] - M["hatch"]) / 2:.3f} {M["hw"]:.3f} 0.005" rgba="0.93 0.55 0.12 1" mass="0.2" {MODC}/>',
        # rear roof hatch (clamshell upper door): hinged on its front edge, lifts with the gate for tall parcels
        f'<body name="hatch" pos="{M["x0"] + M["hatch"]:.3f} 0 {M["z1"]:.3f}">'
        f'<joint name="hatch_j" type="hinge" axis="0 1 0" range="-0.05 1.6" damping="0.3" armature="0.005"/>'
        f'<geom name="hatch_plate" type="box" pos="{-M["hatch"] / 2:.3f} 0 -0.005" size="{M["hatch"] / 2:.3f} {M["hw"]:.3f} 0.005" rgba="0.93 0.55 0.12 1" mass="0.06" {MODC}/>'
        f'</body>',
        f'<geom name="mod_floor_edge" type="box" pos="{xc:.3f} 0 {M["floor"] - M["roller_r"] - 0.004:.3f}" size="{lx - 0.02:.3f} {M["in_hw"]:.3f} 0.004" rgba="0.2 0.2 0.22 1" mass="0.1" {MODV}/>',
        f'<site name="tof" pos="{M["in_x1"]:.3f} 0 {M["floor"] + 0.05:.3f}" size="0.008"/>',
    ]
    # belt rollers (the belt is modeled as a row of driven rollers)
    xs = np.linspace(M["in_x0"] + M["roller_r"] + 0.002, M["in_x1"] - 0.03, M["n_rollers"])
    for k, x in enumerate(xs):
        g.append(f'<body name="belt{k}" pos="{x:.4f} 0 {M["floor"] - M["roller_r"]:.4f}">'
                 f'<joint name="belt{k}_j" type="hinge" axis="0 1 0" damping="0.01" armature="0.002"/>'
                 f'<geom type="cylinder" size="{M["roller_r"]} {M["in_hw"] - 0.005:.3f}" zaxis="0 1 0" mass="0.06" '
                 f'rgba="0.12 0.12 0.13 1" friction="0.9 0.005 0.0001" {MODC}/></body>')
    # rear gate: hinge on the bottom rear edge, axis +y; 0 = closed (vertical), -pi/2 = flat (bridge), more = slide
    gl = M["gate_len"]
    g.append(f'<body name="gate" pos="{M["in_x0"]:.3f} 0 {M["floor"]:.3f}">'
             f'<joint name="gate_j" type="hinge" axis="0 1 0" range="-2.4 0.05" damping="0.6" armature="0.01" ref="0"/>'
             f'<geom name="gate_plate" type="box" pos="-0.006 0 {gl / 2:.3f}" size="0.006 {M["in_hw"]:.3f} {gl / 2:.3f}" rgba="0.93 0.55 0.12 1" mass="0.14" friction="0.2 0.005 0.0001" priority="1" {MODC}/>'
             f'<geom type="box" pos="0.012 {M["in_hw"] - 0.006:.3f} {gl / 2:.3f}" size="0.012 0.004 {gl / 2:.3f}" rgba="0.2 0.2 0.22 1" mass="0.02" {MODC}/>'
             f'<geom type="box" pos="0.012 {-M["in_hw"] + 0.006:.3f} {gl / 2:.3f}" size="0.012 0.004 {gl / 2:.3f}" rgba="0.2 0.2 0.22 1" mass="0.02" {MODC}/>'
             # three powered rollers in the gate, flush with its inner face: driven with the belt (in to load, out to deliver)
             + "".join(f'<body name="gr{k}" pos="-0.010 0 {gz:.3f}"><joint name="gr{k}_j" type="hinge" axis="0 1 0" damping="0.01" armature="0.002"/>'
                       f'<geom type="cylinder" size="0.012 {M["in_hw"] - 0.015:.3f}" zaxis="0 1 0" mass="0.04" rgba="0.12 0.12 0.13 1" friction="0.9 0.005 0.0001" priority="1" {MODC}/></body>'
                       for k, gz in enumerate((0.045, 0.100, 0.155))) +
             # telescoping ramp extension, stored behind the gate plate, slides out along the gate
             f'<body name="ramp_ext" pos="-0.018 0 0.012">'
             f'<joint name="ext_j" type="slide" axis="0 0 1" range="0 {M["ext_len"]:.3f}" damping="2" armature="0.01"/>'
             f'<geom name="ext_plate" type="box" pos="0 0 {(gl - 0.024) / 2:.3f}" size="0.005 {M["in_hw"] - 0.012:.3f} {(gl - 0.024) / 2:.3f}" rgba="0.25 0.26 0.28 1" mass="0.08" friction="0.2 0.005 0.0001" priority="1" {MODC}/>'
             f'<geom name="ext_tip" type="capsule" fromto="0 {-M["in_hw"] + 0.015:.3f} {gl - 0.024:.3f} 0 {M["in_hw"] - 0.015:.3f} {gl - 0.024:.3f}" size="0.007" rgba="0.08 0.08 0.09 1" mass="0.01" friction="0.9 0.005 0.0001" {MODC}/>'
             f'</body>'
             f'</body>')
    return "\n".join(g)


def robot_xml(pos=(0, 0, 0.27), yaw=0.0):
    """Go2 base body with a freejoint and the cargo module attached."""
    _, _, body, _ = go2_parts()
    body = re.sub(r'<body name="base" pos="[^"]*" childclass="go2">',
                  f'<body name="base" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}" euler="0 0 {yaw:.4f}" childclass="go2">'
                  f'<freejoint name="root"/>{module_xml()}', body, count=1)
    return body


def robot_actuators():
    """Unitree's 12 torque motors (SDK order, driven by the software PD in Sim) + the cargo module's actuators."""
    acts = [go2_parts()[3]]
    acts.append('<position name="gate" joint="gate_j" kp="25" kv="1.2" forcerange="-6 6" forcelimited="true"/>')
    acts.append('<position name="hatch" joint="hatch_j" kp="6" kv="0.3" forcerange="-2 2" forcelimited="true"/>')
    acts.append('<position name="ext" joint="ext_j" kp="300" kv="15" forcerange="-15 15" forcelimited="true"/>')
    for k in range(MOD["n_rollers"]):
        acts.append(f'<velocity name="belt{k}" joint="belt{k}_j" kv="0.4" forcerange="-1.5 1.5" forcelimited="true"/>')
    for k in range(3):
        acts.append(f'<velocity name="gr{k}" joint="gr{k}_j" kv="0.2" forcerange="-1.0 1.0" forcelimited="true"/>')
    return "\n".join(acts)


def model_header(go2_default, go2_asset, extra_asset="", gravity="0 0 -9.81", size=(1280, 720)):
    meshdir = os.path.abspath(os.path.join(GO2_DIR, "assets"))
    return f"""<compiler angle="radian" meshdir="{meshdir}" autolimits="true"/>
<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="20" gravity="{gravity}"/>
<visual><global offwidth="{size[0]}" offheight="{size[1]}"/><quality shadowsize="4096"/><headlight ambient="0.4 0.4 0.4" diffuse="0.5 0.5 0.5"/></visual>
<default>{go2_default}</default>
<asset>{go2_asset}
<texture name="sky" type="skybox" builtin="gradient" rgb1="0.62 0.78 0.95" rgb2="0.95 0.97 1.0" width="256" height="256"/>
{extra_asset}</asset>"""


# ---------------------------------------------------------------- stance kinematics
def leg_ik(p, side):
    """Joint angles (abduction, thigh, calf) putting the foot center at p (in the leg's hip frame)."""
    a, l1 = HIP["a"], side * HIP["off"]
    x, y, z = p
    r2 = y * y + z * z
    L = math.sqrt(max(r2 - l1 * l1, 1e-6))
    q0 = math.atan2(y, -z) - math.atan2(l1, L)
    D = min(math.hypot(x, L), 2 * a * 0.999)
    c2 = (D * D - 2 * a * a) / (2 * a * a)
    q2 = -math.acos(max(-1.0, min(1.0, c2)))
    q1 = math.atan2(-x, L) - math.atan2(a * math.sin(q2), a + a * math.cos(q2))
    return q0, q1, q2


def stance(height, pitch=0.0, feet=None):
    """Joint targets for the trunk at `height` (m) and `pitch` (rad, nose up +) with the feet fixed on flat ground.
    feet: dict leg -> (x, y) foot positions in the level base frame (default: under the thigh joints)."""
    q = {}
    c, s = math.cos(pitch), math.sin(pitch)
    Ry = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])          # nose-up rotation of the trunk
    for leg, sx, sy in LEGS:
        fx, fy = (feet or {}).get(leg, (sx * HIP["x"], sy * (HIP["y"] + HIP["off"])))
        pw = np.array([fx, fy, -height + HIP["foot_r"]])            # foot center relative to the trunk center (world axes)
        pb = Ry.T @ pw                                             # into the pitched trunk frame
        hip = np.array([sx * HIP["x"], sy * HIP["y"], 0.0])
        q[leg] = leg_ik(pb - hip, sy)
    return q


def set_stance(m, d, q, ctrl_only=False, sim=None):
    """Set leg PD targets (and, unless ctrl_only, the joint positions too)."""
    for leg, qq in q.items():
        for j, v in zip(("hip", "thigh", "calf"), qq):
            if not ctrl_only:
                d.qpos[m.jnt_qposadr[m.joint(f"{leg}_{j}_joint").id]] = v
            if sim is not None:
                sim.q_des[f"{leg}_{j}"] = v


# ---------------------------------------------------------------- drop-off simulation
def porch_xml(seed, parcel=None, mat_mu=0.9, slope=0.0, gate_slide=None):
    rng = np.random.default_rng(seed)
    if parcel is None:
        L = rng.uniform(0.15, PARCEL_MAX["L"]); W = rng.uniform(0.10, min(PARCEL_MAX["W"], L)); H = rng.uniform(0.05, PARCEL_MAX["H"])
        parcel = dict(L=L, W=W, H=H, m=float(rng.uniform(0.3, PARCEL_MAX["m"])), mu=float(rng.uniform(0.35, 0.6)))
    d_, a_, _, _ = go2_parts()
    base_x = 0.95
    pz = 0.27 + MOD["floor"] + parcel["H"] / 2 + 0.003
    px = base_x + MOD["in_x1"] - parcel["L"] / 2 - 0.01
    xml = f"""<mujoco model="go2_dropoff">{model_header(d_, a_, gravity=f"{-9.81*math.sin(slope):.4f} 0 {-9.81*math.cos(slope):.4f}")}
<worldbody>
<light directional="true" pos="0 0 5" dir="0.3 0.3 -1" diffuse="0.65 0.65 0.6" castshadow="true"/>
<geom name="porch" type="box" pos="1.2 0 -0.05" size="1.8 1.2 0.05" rgba="0.72 0.71 0.68 1" friction="0.9 0.005 0.0001"/>
<geom name="mat" type="box" pos="0.32 0 0.006" size="0.3 0.45 0.006" rgba="0.33 0.22 0.15 1" friction="{mat_mu} 0.005 0.0001"/>
<geom name="wall" type="box" pos="-0.03 0 1.2" size="0.03 1.2 1.2" rgba="0.62 0.36 0.28 1"/>
<geom name="door" type="box" pos="0.005 0 1.02" size="0.008 0.46 1.02" rgba="0.30 0.12 0.10 1"/>
{robot_xml((base_x, 0, 0.27))}
<body name="parcel" pos="{px:.4f} 0 {pz:.4f}"><freejoint name="parcel_j"/>
  <geom name="parcel" type="box" size="{parcel['L']/2:.4f} {parcel['W']/2:.4f} {parcel['H']/2:.4f}" mass="{parcel['m']:.3f}" rgba="0.72 0.55 0.36 1" friction="{parcel['mu']:.2f} 0.005 0.0001" {PARCEL_C}/>
  <geom type="box" size="{parcel['L']/2+0.001:.4f} 0.018 {parcel['H']/2+0.001:.4f}" rgba="0.86 0.80 0.64 1" mass="0" contype="0" conaffinity="0"/>
</body>
<body name="carrier" mocap="true" pos="{base_x} 0 0.27"/>
</worldbody>
<equality><weld name="walk" body1="carrier" body2="base" relpose="0 0 0 1 0 0 0" active="false" solref="0.05 1"/></equality>
<actuator>{robot_actuators()}</actuator>
</mujoco>"""
    return xml, parcel


class Sim:
    def __init__(self, xml, video=None, size=(960, 540), cam=None):
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.video, self.frames, self.next_frame, self.status = video, [], 0.0, ""
        if video:
            self.r = mujoco.Renderer(self.m, size[1], size[0])
            self.cam = mujoco.MjvCamera()
            self.cam.lookat[:], self.cam.distance, self.cam.azimuth, self.cam.elevation = cam or ((0.6, 0, 0.3), 2.0, 140, -18)
        self.hooks = [self.leg_pd]
        self.max_tau = 0.0
        self.q_des = {}
        m = self.m
        self.pd = []          # (actuator id, qpos adr, dof adr, name, torque limit)
        for leg in LEG_ORDER:
            for j in ("hip", "thigh", "calf"):
                jid = m.joint(f"{leg}_{j}_joint").id
                self.pd.append((m.actuator(f"{leg}_{j}").id, m.jnt_qposadr[jid], m.jnt_dofadr[jid], f"{leg}_{j}", TAU_MAX[j]))

    def leg_pd(self):
        """tau = Kp (q_des - q) - Kd dq, clipped to the motor limit: what LowCmd does on the real Go2."""
        d = self.d
        worst = 0.0
        for a, qa, da, name, lim in self.pd:
            if name in self.q_des:
                tau = KP * (self.q_des[name] - d.qpos[qa]) - KD * d.qvel[da]
                d.ctrl[a] = max(-lim, min(lim, tau))
                worst = max(worst, abs(tau) / lim)
        self.max_tau = max(self.max_tau, worst)

    def step(self, n=1):
        m, d = self.m, self.d
        for _ in range(n):
            for h in self.hooks:
                h()
            mujoco.mj_step(m, d)
            if self.video and d.time >= self.next_frame:
                self.r.update_scene(d, self.cam)
                self.frames.append((self.r.render().copy(), d.time, self.status))
                self.next_frame += 1 / 30

    def wait(self, t):
        self.step(int(t / self.m.opt.timestep))


def ramp_stance(sim, q0, q1, T):
    """Blend joint targets from stance q0 to q1 over T seconds (minimum jerk)."""
    n = max(1, int(T / sim.m.opt.timestep))
    for i in range(1, n + 1):
        s = i / n; s = s ** 3 * (10 - 15 * s + 6 * s * s)
        q = {leg: tuple(a + (b - a) * s for a, b in zip(q0[leg], q1[leg])) for leg in q0}
        set_stance(sim.m, sim.d, q, ctrl_only=True, sim=sim)
        sim.step()


def ramp_act(sim, name, a0, a1, T):
    n = max(1, int(T / sim.m.opt.timestep))
    for i in range(1, n + 1):
        s = i / n; s = s ** 3 * (10 - 15 * s + 6 * s * s)
        sim.d.ctrl[sim.m.actuator(name).id] = a0 + (a1 - a0) * s
        sim.step()


def ramp_gate(sim, a0, a1, T):
    n = max(1, int(T / sim.m.opt.timestep))
    for i in range(1, n + 1):
        s = i / n; s = s ** 3 * (10 - 15 * s + 6 * s * s)
        sim.d.ctrl[sim.m.actuator("gate").id] = a0 + (a1 - a0) * s
        sim.step()


def set_belt(sim, v):
    """Belt surface speed in m/s (+ = inward toward the front, - = out through the gate)."""
    for k in range(MOD["n_rollers"]):
        sim.d.ctrl[sim.m.actuator(f"belt{k}").id] = v / MOD["roller_r"]
    for k in range(3):                       # gate rollers: + spins the inner surface toward the hinge (inward)
        sim.d.ctrl[sim.m.actuator(f"gr{k}").id] = v / 0.012


def dropoff(seed=0, video=None, crouch_h=0.17, crouch_pitch=math.radians(6), slide_deg=20, belt_v=0.12,
            mat_mu=0.9, slope=0.0, parcel=None, extend=True, walk=0.45, walk_v=0.12):
    """Lay-down drop-off at the door:
    crouch -> hatch up, gate down to `slide_deg`, ramp out -> belt out -> as the parcel reaches the ramp tip, walk
    forward `walk` m so the parcel is laid on the ground behind the robot -> ramp in, gate shut, stand.
    The walk is applied kinematically (trunk pulled forward through a weld, legs held in the crouch pose):
    in the real robot it is Unitree's own locomotion controller (sport mode Move), which this sim does not include."""
    xml, P = porch_xml(seed, parcel, mat_mu, slope)
    sim = Sim(xml, video, cam=((0.55, 0, 0.25), 1.9, 125, -16))
    m, d = sim.m, sim.d
    stand = stance(0.27)
    set_stance(m, d, stand, sim=sim)
    d.qpos[2] = 0.27
    mujoco.mj_forward(m, d)
    pid, bid = m.body("parcel").id, m.body("base").id
    pj = m.jnt_dofadr[m.joint("parcel_j").id]
    hist = []

    def track():
        if int(round(d.time / m.opt.timestep)) % 5 == 0:
            hist.append((d.time, d.qvel[pj:pj + 3].copy()))
    sim.hooks.append(track)
    sim.status = "standing at the door"
    sim.wait(1.0)
    sim.status = "crouch"
    low = stance(crouch_h, crouch_pitch)
    ramp_stance(sim, stand, low, 1.2)
    sim.wait(0.3)
    sim.status = "hatch up, gate down"
    d.ctrl[m.actuator("hatch").id] = 1.4
    ramp_gate(sim, GATE["closed"], -math.pi / 2 - math.radians(slide_deg), 1.0)
    if extend:
        sim.status = "ramp out"
        ramp_act(sim, "ext", 0.0, MOD["ext_len"], 0.8)
    sim.wait(0.3)
    sim.status = "belt out"
    t0 = d.time
    set_belt(sim, -belt_v)
    tip_x = MOD["in_x0"] - (MOD["gate_len"] + (MOD["ext_len"] if extend else 0)) * math.cos(math.radians(slide_deg))
    walked = 0.0
    eq = m.equality("walk").id
    while d.time - t0 < 14.0:
        sim.step(10)
        rel = d.xpos[pid][0] - d.xpos[bid][0]
        lead = rel - P["L"] / 2                       # rear-most point of the parcel, relative to the trunk
        if walk > 0 and walked == 0.0 and lead < tip_x + 0.04:
            sim.status = "lay down: walk forward"
            d.mocap_pos[0] = d.xpos[bid]; d.mocap_quat[0] = d.xquat[bid]
            d.eq_active[eq] = 1
            n = int(walk / walk_v / m.opt.timestep)
            x0 = d.mocap_pos[0][0]
            for i in range(1, n + 1):
                s_ = i / n; s_ = s_ ** 3 * (10 - 15 * s_ + 6 * s_ * s_)
                d.mocap_pos[0][0] = x0 + walk * s_
                sim.step()
            walked = walk
            sim.status = "belt out"
        if d.xpos[pid][2] < P["H"] / 2 + 0.05 and abs(d.qvel[pj]) < 0.03 and rel < tip_x - 0.05:
            break
    set_belt(sim, 0.0)
    sim.wait(0.4)
    sim.status = "ramp in, gate shut, stand up"
    ramp_act(sim, "ext", d.ctrl[m.actuator("ext").id], 0.0, 0.6)
    ramp_gate(sim, d.ctrl[m.actuator("gate").id], GATE["closed"], 1.0)
    d.ctrl[m.actuator("hatch").id] = 0.0
    ramp_stance(sim, low, stand, 1.2)
    d.eq_active[eq] = 0
    sim.status = "delivered"
    sim.wait(1.0)
    R = d.xmat[pid].reshape(3, 3)
    tilt = math.degrees(math.acos(min(1.0, abs(R[2, 2]))))
    on_mat = 0.02 < d.xpos[pid][0] < 0.62 and abs(d.xpos[pid][1]) < 0.45
    flat = tilt < 10 and d.xpos[pid][2] < P["H"] / 2 + 0.03            # right way up
    half = sorted((P["L"] / 2, P["W"] / 2, P["H"] / 2))
    on_face = (min(tilt, abs(90 - tilt)) < 10 and d.xpos[pid][2] < half[-1] + 0.03
               and d.xpos[pid][2] < 0.25)                               # resting on some face, on the ground
    t = np.array([a for a, _ in hist]); v = np.array([b for _, b in hist])
    acc = np.diff(v, axis=0) / np.diff(t)[:, None]
    k = 4
    acc = np.array([np.convolve(acc[:, j], np.ones(k) / k, mode="valid") for j in range(3)]).T
    peak_g = float(np.max(np.linalg.norm(acc, axis=1)) / 9.81)
    res = dict(seed=seed, ok=bool(on_mat and on_face), right_way_up=bool(on_mat and flat), on_mat=bool(on_mat), upright=bool(flat),
               tilt_deg=round(tilt, 1), parcel_x=round(float(d.xpos[pid][0]), 3), parcel_z=round(float(d.xpos[pid][2]), 3),
               peak_g=round(peak_g, 2), max_joint_torque_frac=round(sim.max_tau, 2), time_s=round(d.time, 1),
               parcel={k_: round(v_, 3) for k_, v_ in P.items()}, slide_deg=slide_deg, belt_v=belt_v, extend=extend, walk=walk)
    if video and sim.frames:
        save_video(sim.frames, video, "Go2 Courier drop-off")
    return res


def save_video(frames, path, title):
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
        dr.text((12, 6), f"{title}  |  {status}", font=font, fill=(235, 235, 235))
        dr.text((im.width - 120, 6), f"t={t:5.1f}s", font=font, fill=(235, 200, 90))
        w.append_data(np.asarray(im))
    w.close()


def _drop_job(a):
    seed, kw = a
    try:
        return dropoff(seed, **kw)
    except Exception as e:
        return dict(seed=seed, ok=False, error=str(e))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["dropoff", "dropoff-sweep"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--seeds", type=int, default=40)
    ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--video")
    ap.add_argument("--slide", type=float, default=20)
    ap.add_argument("--walk", type=float, default=0.45)
    ap.add_argument("--belt", type=float, default=0.12)
    a = ap.parse_args()
    if a.mode == "dropoff":
        print(json.dumps(dropoff(a.seed, a.video, slide_deg=a.slide, belt_v=a.belt, walk=a.walk)))
    else:
        from multiprocessing import Pool
        with Pool(a.procs) as p:
            rs = p.map(_drop_job, [(s, dict(slide_deg=a.slide, belt_v=a.belt, walk=a.walk)) for s in range(a.seeds)])
        ok = [r for r in rs if r.get("ok")]
        print(json.dumps(dict(n=len(rs), ok=len(ok), results=rs)))
