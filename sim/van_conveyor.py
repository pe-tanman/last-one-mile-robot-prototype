"""In-van loader v2: sequenced roller conveyors + cross-transfer + pusher + robot lift, for the Go2 Courier.

The drop-off order is planned at the depot, so the van needs no picking robot:
  * two motor-driven roller (MDR) lanes along the walls, loaded in delivery order, top at the height of the
    robot's cargo floor; zone control holds the parcels behind the head of each lane
  * a shuttle car at the rear (a short roller conveyor on a cross slide) drives to the lane holding the next
    parcel, receives it in line, shuttles to the center and feeds it over a dock leveler resting on the robot's
    open gate onto the robot's belt floor, which draws it in until the bump stop (ToF sensor) sees it
  * a vertical lift (VRC) at the rear doorway carries the robot between the van floor and the street

  python van_conveyor.py --n 6 --video ../out/videos/van_conveyor.mp4
  python van_conveyor.py --sweep --seeds 20
Coordinates as in loader.py: x from the front bulkhead to the rear doors, y to the left, z up from the street.
"""
import argparse, json, math, os, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import go2_courier as G

FLOOR = 0.55
VAN_L, VAN_HW, VAN_H = 3.30, 0.875, 1.90
STAND_H = 0.27
DOCK_H = 0.22                                           # trunk height when sitting on the docking cradle
TRUNK_HZ = 0.057                                        # Go2 trunk collision box half height
BRIDGE_DROP = 0.11                                      # conveyor sits this much above the robot's cargo floor
GATE_LOAD = G.GATE["bridge"] + math.radians(22)        # gate tilted 22 deg up while loading: leveler (skate wheels) + gate = gravity slide
CZ = FLOOR + DOCK_H + G.MOD["floor"] + BRIDGE_DROP      # roller tops
LANE_Y, LANE_HW = 0.62, 0.20                            # lane center |y| and half width between guides
LANE_X0, LANE_X1 = 0.15, 2.70
R_ROLL, PITCH = 0.024, 0.075
TAB_X0, TAB_X1 = 2.72, 3.16                             # cross-transfer table
BASE_X = 3.75                                          # robot trunk x when docked: fully on the lift (hind knees clear the floor edge)
LEVELER = 0.26                                          # dock leveler: hinged at the table end, rests on the robot's open gate
PUSH_X0 = 2.64                                          # pusher paddle face, stowed
LIFT_TOP = FLOOR

WORLD = 'contype="1" conaffinity="1"'
ROLLER = 'contype="1" conaffinity="1" group="0" friction="0.9 0.005 0.0001"'
PADDLE = 'contype="4" conaffinity="4"'
PARCEL = 'contype="7" conaffinity="7"'


def _box(name, c, h, rgba, extra=WORLD):
    nm = f'name="{name}" ' if name else ""
    return (f'<geom {nm}type="box" pos="{c[0]:.4f} {c[1]:.4f} {c[2]:.4f}" size="{h[0]:.4f} {h[1]:.4f} {h[2]:.4f}" '
            f'rgba="{rgba}" {extra}/>')


def van_xml():
    g = [_box("van_chassis", (VAN_L / 2, 0, FLOOR - 0.17), (VAN_L / 2 + 0.05, VAN_HW + 0.05, 0.15), "0.25 0.27 0.30 1", 'contype="0" conaffinity="0"'),
         _box("floor", (VAN_L / 2, 0, FLOOR - 0.01), (VAN_L / 2, VAN_HW, 0.01), "0.36 0.37 0.38 1"),
         _box("wall_L", (VAN_L / 2, VAN_HW + 0.02, FLOOR + VAN_H / 2), (VAN_L / 2, 0.02, VAN_H / 2), "0.93 0.94 0.95 1"),
         _box("wall_R", (VAN_L / 2, -VAN_HW - 0.02, FLOOR + VAN_H / 2), (VAN_L / 2, 0.02, VAN_H / 2), "0.93 0.94 0.95 0.12"),
         _box("roof", (VAN_L / 2, 0, FLOOR + VAN_H + 0.02), (VAN_L / 2, VAN_HW + 0.04, 0.02), "0.93 0.94 0.95 0.08"),
         _box("bulkhead", (-0.02, 0, FLOOR + VAN_H / 2), (0.02, VAN_HW, VAN_H / 2), "0.80 0.81 0.83 1"),
         f'<geom name="street" type="plane" pos="2 0 0" size="12 8 0.1" rgba="0.27 0.28 0.30 1" {WORLD}/>']
    for x in (0.55, VAN_L - 0.55):
        for s in (1, -1):
            g.append(f'<geom type="cylinder" pos="{x} {s*(VAN_HW-0.05):.3f} 0.36" size="0.36 0.11" zaxis="0 1 0" rgba="0.08 0.08 0.09 1" contype="0" conaffinity="0"/>')
    # lane frames (side guides + legs) and table frame
    for s in (1, -1):
        for gy in (LANE_Y - LANE_HW - 0.01, LANE_Y + LANE_HW + 0.01):
            g.append(_box("", ((LANE_X0 + LANE_X1) / 2, s * gy, CZ + 0.03), ((LANE_X1 - LANE_X0) / 2, 0.008, 0.035), "0.95 0.75 0.10 1"))
        g.append(_box("", ((LANE_X0 + LANE_X1) / 2, s * LANE_Y, (FLOOR + CZ - R_ROLL) / 2 - 0.02), ((LANE_X1 - LANE_X0) / 2, LANE_HW, (CZ - R_ROLL - FLOOR) / 2 - 0.02),
                      "0.42 0.46 0.52 1", 'contype="0" conaffinity="0"'))
    g.append(_box("shuttle_rail_a", ((TAB_X0 + TAB_X1) / 2 - 0.15, 0, FLOOR + 0.03), (0.02, VAN_HW - 0.06, 0.03), "0.20 0.22 0.25 1", 'contype="0" conaffinity="0"'))
    g.append(_box("shuttle_rail_b", ((TAB_X0 + TAB_X1) / 2 + 0.15, 0, FLOOR + 0.03), (0.02, VAN_HW - 0.06, 0.03), "0.20 0.22 0.25 1", 'contype="0" conaffinity="0"'))
    return "\n".join(g)


def rollers_xml():
    """Lane rollers (axis y) and cross-transfer rollers (axis x). Returns xml, actuator xml, roller registry."""
    xml, act, reg = [], [], {"L": [], "R": [], "S": []}
    xs = np.arange(LANE_X0 + PITCH / 2, LANE_X1, PITCH)
    for lane, s in (("L", 1), ("R", -1)):
        for k, x in enumerate(xs):
            n = f"r{lane}{k}"
            xml.append(f'<body name="{n}" pos="{x:.4f} {s*LANE_Y:.4f} {CZ - R_ROLL:.4f}"><joint name="{n}_j" type="hinge" axis="0 1 0" damping="0.02" armature="0.005"/>'
                       f'<geom type="cylinder" size="{R_ROLL} {LANE_HW - 0.004:.3f}" zaxis="0 1 0" mass="0.4" rgba="0.70 0.72 0.75 1" {ROLLER}/></body>')
            act.append(f'<velocity name="{n}" joint="{n}_j" kv="0.8" forcerange="-6 6" forcelimited="true"/>')
            reg[lane].append((n, float(x)))
    # shuttle car: rollers (axis y) on a carriage that slides across the van (y)
    sx = np.arange(TAB_X0 + PITCH / 2, TAB_X1 - 0.01, PITCH)
    xml.append(f'<body name="shuttle" pos="{(TAB_X0 + TAB_X1) / 2:.4f} 0 {CZ - R_ROLL:.4f}"><joint name="shut_j" type="slide" axis="0 1 0" range="{-LANE_Y - 0.01:.3f} {LANE_Y + 0.01:.3f}" damping="40" armature="2"/>'
               f'<geom type="box" pos="0 0 -0.05" size="{(TAB_X1 - TAB_X0) / 2:.4f} {LANE_HW + 0.02:.3f} 0.02" mass="6" rgba="0.15 0.42 0.62 1" contype="0" conaffinity="0"/>'
               + "".join(f'<geom type="box" pos="0 {s_ * (LANE_HW + 0.012):.4f} 0.05" size="{(TAB_X1 - TAB_X0) / 2:.4f} 0.008 0.035" mass="0.3" rgba="0.95 0.75 0.10 1" contype="2" conaffinity="4" friction="0.2 0.005 0.0001" priority="1"/>' for s_ in (1, -1)))
    for k, x in enumerate(sx):
        n = f"rS{k}"
        xml.append(f'<body name="{n}" pos="{x - (TAB_X0 + TAB_X1) / 2:.4f} 0 0"><joint name="{n}_j" type="hinge" axis="0 1 0" damping="0.02" armature="0.005"/>'
                   f'<geom type="cylinder" size="{R_ROLL} {LANE_HW - 0.004:.3f}" zaxis="0 1 0" mass="0.4" rgba="0.62 0.66 0.72 1" {ROLLER}/></body>')
        act.append(f'<velocity name="{n}" joint="{n}_j" kv="0.8" forcerange="-6 6" forcelimited="true"/>')
        reg["S"].append((n, float(x)))
    xml.append('</body>')
    return "\n".join(xml), "\n".join(act), reg


def pusher_xml():
    return (f'<body name="pusher" pos="{PUSH_X0:.4f} 0 {CZ + 0.075:.4f}"><joint name="push_j" type="slide" axis="1 0 0" range="0 {BASE_X + G.MOD["in_x0"] + 0.10 - PUSH_X0:.3f}" damping="20" armature="1"/>'
            f'<geom name="paddle" type="box" pos="-0.01 0 0" size="0.01 0.12 0.06" mass="1.0" rgba="0.15 0.42 0.62 1" {PADDLE}/>'
            f'<geom type="box" pos="-0.25 0 0.05" size="0.25 0.02 0.015" mass="0.6" rgba="0.2 0.22 0.25 1" contype="0" conaffinity="0"/></body>')


def leveler_xml():
    """Powered dock leveler: hinged at the shuttle end, 3 driven rollers, rests on the robot's open gate."""
    rs = []
    for k, lx in enumerate((0.012, 0.085, 0.160)):
        rs.append(f'<body name="lvr{k}" pos="{lx:.3f} 0 -0.012"><joint name="lvr{k}_j" type="hinge" axis="0 1 0" damping="0.01" armature="0.003"/>'
                  f'<geom type="cylinder" size="0.012 0.112" zaxis="0 1 0" mass="0.15" rgba="0.70 0.72 0.75 1" friction="0.9 0.005 0.0001" priority="1" contype="2" conaffinity="6"/></body>')
    return (f'<body name="leveler" pos="{TAB_X1 + 0.035:.4f} 0 {CZ:.4f}"><joint name="lev_j" type="hinge" axis="0 -1 0" range="-0.45 1.75" damping="1" armature="0.02"/>'
            f'<geom name="lev_plate" type="box" pos="{LEVELER / 2:.4f} 0 -0.028" size="{LEVELER / 2:.4f} 0.118 0.004" mass="0.8" rgba="0.80 0.82 0.85 1" '
            f'friction="0.2 0.005 0.0001" priority="1" contype="2" conaffinity="6"/>'
            + "".join(rs)
            # lead-in guides (ride over the gate rails): funnel inner faces from +-0.214 m at the hinge (= shuttle rails) to +-0.130 m at the tip
            + "".join(f'<geom type="box" pos="{LEVELER / 2:.4f} {s * 0.176:.4f} 0.03" size="{math.hypot(LEVELER, 0.084) / 2 + 0.002:.4f} 0.004 0.03" euler="0 0 {-s * math.atan2(0.084, LEVELER):.4f}" '
                      f'mass="0.1" rgba="0.95 0.75 0.10 1" friction="0.2 0.005 0.0001" priority="1" contype="1" conaffinity="0"/>' for s in (1, -1))
            + '</body>')


def lift_xml():
    px = VAN_L + 0.01 + 0.55          # platform starts just behind the van floor edge
    return (f'<body name="lift" pos="{px:.3f} 0 {LIFT_TOP - 0.02:.3f}"><joint name="lift_j" type="slide" axis="0 0 1" range="{-LIFT_TOP + 0.02:.3f} 0" damping="300" armature="10"/>'
            f'<geom name="lift_plat" type="box" size="0.55 0.42 0.02" mass="40" rgba="0.30 0.32 0.35 1" friction="1.0 0.005 0.0001" {WORLD}/>'
            f'<geom type="box" pos="0 0.42 0.03" size="0.55 0.012 0.03" rgba="0.95 0.75 0.10 1" mass="1" {WORLD}/>'
            f'<geom type="box" pos="0 -0.42 0.03" size="0.55 0.012 0.03" rgba="0.95 0.75 0.10 1" mass="1" {WORLD}/>'
            # docking cradle: two pads the trunk sits on (with charging contacts), fixes the cargo floor height
            + "".join(f'<geom name="cradle{k}" type="box" pos="{BASE_X - px + dx:.4f} 0 {0.02 + (DOCK_H - TRUNK_HZ) / 2:.4f}" size="0.03 0.035 {(DOCK_H - TRUNK_HZ) / 2:.4f}" '
                      f'rgba="0.12 0.13 0.15 1" mass="0.5" friction="1.0 0.005 0.0001" {WORLD}/>' for k, dx in enumerate((-0.09, 0.09)))
            + '</body>'
            + "".join(f'<geom type="box" pos="{px - 0.53:.3f} {s*0.47:.3f} {LIFT_TOP / 2 + 0.35:.3f}" size="0.03 0.025 {LIFT_TOP / 2 + 0.35:.3f}" rgba="0.20 0.21 0.23 1" contype="0" conaffinity="0"/>' for s in (1, -1)))


def make_parcels(rng, n, mu_range=(0.35, 0.6), m_max=G.PARCEL_MAX["m"], m_min=0.3):
    """Random parcels in delivery order, split between the two lanes; each lane holds its parcels in order from the rear."""
    ps, cursor = [], {"L": LANE_X1 - 0.02, "R": LANE_X1 - 0.02}
    for i in range(n):
        L = rng.uniform(0.15, G.PARCEL_MAX["L"]); W = rng.uniform(0.10, min(G.PARCEL_MAX["W"], L)); H = rng.uniform(0.05, G.PARCEL_MAX["H"])
        lane = "L" if (i % 2 == 0) ^ (rng.uniform() < 0.3) else "R"
        if cursor[lane] - L < LANE_X0 + 0.05:
            lane = "R" if lane == "L" else "L"
        x = cursor[lane] - L / 2
        cursor[lane] = x - L / 2 - rng.uniform(0.08, 0.15)
        y = (1 if lane == "L" else -1) * LANE_Y + rng.uniform(-0.03, 0.03)
        ps.append(dict(i=i, L=L, W=W, H=H, m=float(rng.uniform(m_min, m_max)), mu=float(rng.uniform(*mu_range)), lane=lane, x=x, y=y,
                       yaw=float(rng.uniform(-0.06, 0.06))))
    return ps


def parcel_xml(p):
    c = ("0.72 0.55 0.36 1", "0.66 0.50 0.33 1", "0.80 0.66 0.46 1")[p["i"] % 3]
    return (f'<body name="p{p["i"]}" pos="{p["x"]:.4f} {p["y"]:.4f} {CZ + p["H"] / 2 + 0.002:.4f}" euler="0 0 {p["yaw"]:.4f}"><freejoint name="p{p["i"]}_j"/>'
            f'<geom name="pk{p["i"]}" type="box" size="{p["L"]/2:.4f} {p["W"]/2:.4f} {p["H"]/2:.4f}" mass="{p["m"]:.3f}" rgba="{c}" friction="{p["mu"]:.2f} 0.005 0.0001" {PARCEL}/>'
            f'<geom type="box" size="{p["L"]/2+0.001:.4f} 0.018 {p["H"]/2+0.001:.4f}" rgba="0.86 0.80 0.64 1" mass="0" contype="0" conaffinity="0"/>'
            f'<geom type="box" size="0.05 0.035 0.0015" pos="0 0 {p["H"]/2+0.001:.4f}" rgba="0.97 0.97 0.97 1" mass="0" contype="0" conaffinity="0"/></body>')


def build(seed=0, n=6, grade=0.0, crown=0.0, mu_range=(0.35, 0.6), m_max=G.PARCEL_MAX["m"], m_min=0.3):
    rng = np.random.default_rng(seed)
    ps = make_parcels(rng, n, mu_range, m_max, m_min)
    d_, a_, _, _ = G.go2_parts()
    rx, ract, reg = rollers_xml()
    gx_, gy_ = math.atan(grade), math.atan(crown)
    gvec = 9.81 * np.array([-math.sin(gx_), math.sin(gy_), -math.cos(gx_) * math.cos(gy_)])
    xml = f"""<mujoco model="van_conveyor">{G.model_header(d_, a_, gravity=f"{gvec[0]:.4f} {gvec[1]:.4f} {gvec[2]:.4f}")}
<worldbody>
<light directional="true" pos="0 0 6" dir="-0.3 0.4 -1" diffuse="0.6 0.6 0.58" castshadow="true"/>
<light pos="1.6 0 {FLOOR + 1.7}" dir="0 0 -1" diffuse="0.35 0.35 0.33" castshadow="false"/>
{van_xml()}
{rx}
{leveler_xml()}
{lift_xml()}
{G.robot_xml((BASE_X, 0, LIFT_TOP + DOCK_H + 0.003))}
{''.join(parcel_xml(p) for p in ps)}
</worldbody>
<actuator>{G.robot_actuators()}
{ract}
<position name="leveler" joint="lev_j" kp="20" kv="2" forcerange="-8 8" forcelimited="true"/>
<velocity name="lvr0" joint="lvr0_j" kv="0.3" forcerange="-3 3" forcelimited="true"/><velocity name="lvr1" joint="lvr1_j" kv="0.3" forcerange="-3 3" forcelimited="true"/><velocity name="lvr2" joint="lvr2_j" kv="0.3" forcerange="-3 3" forcelimited="true"/>
<position name="shuttle" joint="shut_j" kp="3000" kv="400" forcerange="-200 200" forcelimited="true"/>
<position name="lift" joint="lift_j" kp="40000" kv="6000" forcerange="-3000 3000" forcelimited="true"/>
</actuator>
</mujoco>"""
    return xml, ps, reg


class VanConveyor:
    V_LANE, V_CROSS, V_PUSH, V_BELT = 0.30, 0.30, 0.25, 0.15
    V_FEED = 0.15          # shuttle + powered leveler feed speed

    def __init__(self, seed=0, n=6, grade=0.0, crown=0.0, video=None, mu_range=(0.35, 0.6), m_max=G.PARCEL_MAX["m"], m_min=0.3, cam=None):
        xml, self.ps, self.reg = build(seed, n, grade, crown, mu_range, m_max, m_min)
        self.sim = G.Sim(xml, video, cam=cam or ((2.4, 0.0, FLOOR + 0.55), 4.4, 58, -30))
        m, d = self.sim.m, self.sim.d
        self.m, self.d = m, d
        self.seat = G.stance(DOCK_H - 0.012)          # legs command slightly lower: the trunk sits on the cradle
        G.set_stance(m, d, G.stance(DOCK_H), sim=self.sim)
        G.set_stance(m, d, self.seat, ctrl_only=True, sim=self.sim)
        d.qpos[m.jnt_qposadr[m.joint("lev_j").id]] = 1.6        # leveler stowed upright
        d.ctrl[m.actuator("leveler").id] = 1.6
        mujoco.mj_forward(m, d)
        self.a = lambda n_: m.actuator(n_).id
        self.base = m.body("base").id
        self.cycles, self.delivered = [], set()
        self.hist = {}
        self.carry = None
        self.sim.hooks.append(self.track)

    def track(self):
        d, m = self.d, self.m
        if self.carry is not None and int(round(d.time / m.opt.timestep)) % 5 == 0:
            j = m.jnt_dofadr[m.joint(f"p{self.carry}_j").id]
            self.hist.setdefault(self.carry, []).append((d.time, d.qvel[j:j + 3].copy()))

    def pos(self, i):
        return self.d.xpos[self.m.body(f"p{i}").id]

    def lane_run(self, lane, v):
        for n_, _ in self.reg[lane]:
            self.d.ctrl[self.a(n_)] = v / R_ROLL

    def shuttle_run(self, v):
        for n_, _ in self.reg["S"]:
            self.d.ctrl[self.a(n_)] = v / R_ROLL
        for k in range(3):                                  # powered leveler runs with the shuttle
            self.d.ctrl[self.a(f"lvr{k}")] = v / 0.012

    def shuttle_to(self, y, T=None):
        q0 = float(self.d.ctrl[self.a("shuttle")])
        T = T or max(0.6, abs(y - q0) / 0.35 * 1.6)
        G.ramp_act(self.sim, "shuttle", q0, y, T)
        self.sim.wait(0.2)

    def load(self, i):
        sim, d, m, P = self.sim, self.d, self.m, self.ps[i]
        t0 = d.time
        self.carry = i
        lane = P["lane"]
        ly = LANE_Y if lane == "L" else -LANE_Y
        # 1. shuttle to the lane, lane + shuttle rollers index the parcel onto the shuttle (photo-eye at its far end)
        sim.status = f"parcel {i+1}: shuttle to lane {lane}"
        d.ctrl[self.a("leveler")] = 1.6
        self.shuttle_to(ly)
        sim.status = f"parcel {i+1}: lane {lane} indexing"
        self.lane_run(lane, self.V_LANE); self.shuttle_run(self.V_LANE)
        while self.pos(i)[0] + P["L"] / 2 < TAB_X1 - 0.03 and d.time - t0 < 25:
            sim.step(10)
            if self.pos(i)[0] - P["L"] / 2 > LANE_X1 + 0.01:
                self.lane_run(lane, 0.0)                    # zone control: hold the parcels behind
        self.lane_run(lane, 0.0); self.shuttle_run(0.0)
        # 2. shuttle to the center; gate down as a bridge, leveler down onto it
        sim.status = f"parcel {i+1}: shuttle to center"
        self.shuttle_to(0.0)
        staged = d.time
        sim.status = f"parcel {i+1}: feed onto robot"
        d.ctrl[self.a("gate")] = GATE_LOAD
        d.ctrl[self.a("hatch")] = 1.4                     # clamshell open: room for tall parcels coming down the bridge
        sim.wait(0.6)
        d.ctrl[self.a("leveler")] = -0.25
        sim.wait(0.6)
        # 3. shuttle rollers feed it over the leveler; the robot belt draws it in to the bump stop
        front_stop = d.xpos[self.base][0] + G.MOD["in_x1"]
        at_stop = lambda: self.pos(i)[0] + P["L"] / 2 > front_stop - 0.012
        G.set_belt(sim, self.V_BELT)
        self.shuttle_run(self.V_FEED)
        retries = 0
        for attempt in range(2):
            t2 = d.time
            while d.time - t2 < 8 and not at_stop():
                sim.step(10)
            if at_stop():
                break
            retries += 1                                    # jam: reverse briefly and try again
            sim.status = f"parcel {i+1}: jam, retry"
            G.set_belt(sim, -0.08); self.shuttle_run(-0.08); sim.wait(0.6)
            G.set_belt(sim, self.V_BELT); self.shuttle_run(self.V_FEED)
        G.set_belt(sim, 0.0); self.shuttle_run(0.0)
        loaded = bool(at_stop())
        sim.status = f"parcel {i+1}: leveler up, gate shut"
        d.ctrl[self.a("leveler")] = 1.6
        sim.wait(0.6)
        if loaded:                                          # the gate only shuts on a parcel the ToF sees at the stop
            G.ramp_gate(sim, GATE_LOAD, G.GATE["closed"], 1.0)
            d.ctrl[self.a("hatch")] = 0.0
        sim.wait(0.5)
        self.carry = None
        res = self.check(i)
        res.update(i=i, lane=lane, L=round(P["L"], 3), W=round(P["W"], 3), H=round(P["H"], 3), mass=round(P["m"], 2),
                   mu=round(P["mu"], 2), cycle_s=round(d.time - t0, 1), dock_s=round(d.time - staged + 1.0, 1), peak_g=self.peak_g(i),
                   gate_closed=bool(abs(d.qpos[m.jnt_qposadr[m.joint("gate_j").id]] - G.GATE["closed"]) < 0.15))
        res["ok"] = bool(res["ok"] and res["gate_closed"] and loaded)
        loaded = bool(loaded)
        res.update(retries=retries, jam=not loaded)
        self.cycles.append(res)
        return res

    def check(self, i):
        """Parcel inside the bay, flat on the belt."""
        d, m, P = self.d, self.m, self.ps[i]
        Rb = d.xmat[self.base].reshape(3, 3)
        rel = Rb.T @ (self.pos(i) - d.xpos[self.base])
        Rp = Rb.T @ d.xmat[m.body(f"p{i}").id].reshape(3, 3)
        tilt = math.degrees(math.acos(min(1.0, abs(Rp[2, 2]))))
        M = G.MOD
        inside = (M["in_x0"] + P["L"] / 2 - 0.02 < rel[0] < M["in_x1"] - P["L"] / 2 + 0.02
                  and abs(rel[1]) < M["in_hw"] and abs(rel[2] - (M["floor"] + P["H"] / 2)) < 0.03)
        return dict(ok=bool(inside and tilt < 8), x_in_bay=round(float(rel[0]), 3), y_in_bay=round(float(rel[1]), 3), tilt_deg=round(tilt, 1))

    def peak_g(self, i):
        h = self.hist.get(i, [])
        if len(h) < 6:
            return 0.0
        t = np.array([a for a, _ in h]); v = np.array([b for _, b in h])
        acc = np.diff(v, axis=0) / np.diff(t)[:, None]
        k = 4
        acc = np.array([np.convolve(acc[:, j], np.ones(k) / k, mode="valid") for j in range(3)]).T
        return round(float(np.max(np.linalg.norm(acc, axis=1)) / 9.81), 2)

    def remove(self, i):
        m, d = self.m, self.d
        ja = m.jnt_qposadr[m.joint(f"p{i}_j").id]
        d.qpos[ja:ja + 3] = (-3.0 - i * 0.6, 3.0, 0.2)
        d.qvel[m.jnt_dofadr[m.joint(f"p{i}_j").id]: m.jnt_dofadr[m.joint(f"p{i}_j").id] + 6] = 0
        mujoco.mj_forward(m, d)

    def deploy(self):
        sim, d, m = self.sim, self.d, self.m
        t0 = d.time
        z0 = d.xpos[self.base][2]
        sim.status = "stand up off the cradle"
        G.ramp_stance(sim, self.seat, G.stance(STAND_H), 1.2)
        sim.wait(0.5)
        z0 = d.xpos[self.base][2]
        sim.status = "lift down to the street"
        tilt = 0.0
        n = int(LIFT_TOP / 0.12 / m.opt.timestep * 1.3)
        for k in range(1, n + 1):
            s = k / n; s = s ** 3 * (10 - 15 * s + 6 * s * s)
            d.ctrl[self.a("lift")] = -(LIFT_TOP - 0.02) * s
            sim.step()
            R_ = d.xmat[self.base].reshape(3, 3)
            tilt = max(tilt, math.degrees(math.acos(min(1.0, R_[2, 2]))))
        sim.status = "on the street"
        sim.wait(1.0)
        return dict(deploy_s=round(d.time - t0, 1), robot_drop_m=round(float(z0 - d.xpos[self.base][2]), 3),
                    max_robot_tilt_deg=round(tilt, 1), parcel_in_bay=self.check(self.cycles[-1]["i"])["ok"] if self.cycles else None)

    def run(self, deploy=True):
        self.sim.status = "docked"
        self.sim.wait(1.0)
        for i in range(len(self.ps)):
            self.load(i)
            if i < len(self.ps) - 1:
                self.remove(i)
                self.sim.wait(0.3)
        out = dict(n=len(self.ps), loaded=sum(c["ok"] for c in self.cycles), cycles=self.cycles,
                   max_joint_torque_frac=round(self.sim.max_tau, 2))
        if deploy:
            out["deploy"] = self.deploy()
        if self.sim.video and self.sim.frames:
            G.save_video(self.sim.frames, self.sim.video, "Van conveyor + lift")
        return out


SCENARIOS = {
    "baseline": dict(desc="flat street, parcels 0.3 to 4.5 kg", kw={}),
    "hill": dict(desc="van on an 8% grade with a 3% road crown", kw=dict(grade=0.08, crown=0.03)),
    "slippery": dict(desc="slick parcels (friction 0.25 to 0.35)", kw=dict(mu_range=(0.25, 0.35))),
    "heavy": dict(desc="all parcels 3.5 to 4.5 kg (full payload)", kw=dict(m_min=3.5)),
}


def _job(a):
    scen, seed = a
    kw = dict(SCENARIOS[scen]["kw"])
    try:
        r = VanConveyor(seed, 6, **kw).run()
    except Exception as e:
        r = dict(error=str(e), cycles=[])
    r.update(scenario=scen, seed=seed)
    return r


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--video")
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--procs", type=int, default=4)
    a = ap.parse_args()
    if not a.sweep:
        print(json.dumps(VanConveyor(a.seed, a.n, video=a.video).run()))
    else:
        from multiprocessing import Pool
        with Pool(a.procs) as p:
            rs = p.map(_job, [(s, k) for s in SCENARIOS for k in range(a.seeds)])
        print(json.dumps(rs))
