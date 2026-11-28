"""Four-legged (quadruped) curb-to-door robots: parametric MJCF + a foothold-planning gait controller.

Each leg has 3 position-controlled joints (abduction, hip pitch, knee; knees bend backward) and a rubber
ball foot.  The body carries the same self-leveling cargo tray as the wheeled designs (robots.cargo_module).

Size presets (any value can be overridden with --robot '{"leg":0.34}'):
  quad_s : 0.22 m thigh/shin, short body      (compact, fits through a 24 in gate)
  quad_m : 0.30 m thigh/shin                  (mid-size quadruped)
  quad_l : 0.38 m thigh/shin, long body       (tall-step capable)

Controller: crawl gait (one leg at a time, body swayed over the 3-foot support triangle) on stairs and
curbs, trot (diagonal pairs) on flat ground.  Footholds come from terrain ray casts (same perfect depth
sensing as the other designs) and are shifted away from step edges.  Body height and pitch follow the
footholds, so the body leans with the staircase.
"""
import math
import numpy as np
import mujoco
import robots as R
from robots import Meta, RC, VIS, WHITE, TEAL, DARK, TIRE, cargo_module

LEGS = (("FL", 1, 1), ("FR", 1, -1), ("HL", -1, 1), ("HR", -1, -1))
LEG_ORANGE = "0.95 0.55 0.12 1"


def quad(name="quad", friction=1.0, leg=0.30, hip_x=0.33, hip_y=0.15, body_h=0.07, mass_body=12.0,
         battery=6.0, h_frac=0.72, tray_len=0.52, bay_x=0.08, foot_r=0.025, gait="auto"):
    L = leg
    bl = hip_x + 0.08                       # body half length
    bw = hip_y - 0.04                       # body half width (hips sit just outside)
    bay_z = body_h + 0.13
    meta = Meta(name, params=dict(leg=leg, hip_x=hip_x, hip_y=hip_y, mass_body=mass_body, battery=battery,
                                  h_frac=h_frac, gait=gait))
    tau = round(520 * L)                    # joint torque limit, N m (scales with leg length)
    kp, kv = round(5500 * L), round(110 * L, 1)
    m_th, m_sh = round(3.5 * L, 2), round(1.2 * L, 2)
    parts = [
        f'<geom name="chassis" type="box" size="{bl:.3f} {bw:.3f} {body_h:.3f}" mass="{mass_body}" rgba="{WHITE}" friction="0.6 0.005 0.0001" {RC}/>',
        f'<geom type="box" size="{bl*0.6:.3f} {bw*0.8:.3f} 0.02" pos="0 0 {-body_h*0.4:.3f}" mass="{battery}" rgba="{DARK}" {VIS}/>',
        f'<geom type="box" size="0.02 {bw*0.8:.3f} {body_h*0.7:.3f}" pos="{bl+0.01:.3f} 0 0" rgba="0.1 0.1 0.12 1" mass="0" {VIS}/>',
        f'<geom type="box" size="0.02 {bw*0.8:.3f} {body_h*0.7:.3f}" pos="{-bl-0.01:.3f} 0 0" rgba="0.1 0.1 0.12 1" mass="0" {VIS}/>',
        f'<site name="cam" pos="{bl:.3f} 0 0.02"/>']
    act = []
    for nm, sx, sy in LEGS:
        parts.append(f'''<body name="hip{nm}" pos="{sx*hip_x:.3f} {sy*hip_y:.3f} 0">
<joint name="{nm}_abd" type="hinge" axis="1 0 0" range="-0.7 0.7" damping="0.5" armature="0.02"/>
<geom type="cylinder" size="0.045 0.04" zaxis="1 0 0" rgba="{DARK}" mass="0.8" {VIS}/>
<body name="thigh{nm}">
<joint name="{nm}_hip" type="hinge" axis="0 1 0" range="-1.6 2.4" damping="0.5" armature="0.02"/>
<geom type="capsule" fromto="0 0 0 0 0 {-L:.3f}" size="{0.025+0.05*L:.3f}" rgba="{LEG_ORANGE}" mass="{m_th}" {RC}/>
<body name="shin{nm}" pos="0 0 {-L:.3f}">
<joint name="{nm}_knee" type="hinge" axis="0 1 0" range="-2.8 0.0" damping="0.3" armature="0.02"/>
<geom type="capsule" fromto="0 0 0 0 0 {-L+foot_r:.3f}" size="0.018" rgba="{DARK}" mass="{m_sh}" {RC}/>
<geom name="foot{nm}" type="sphere" pos="0 0 {-L:.3f}" size="{foot_r}" rgba="{TIRE}" mass="0.1" friction="{friction} 0.005 0.0001" condim="3" {RC}/>
<site name="foot{nm}" pos="0 0 {-L:.3f}"/>
</body></body></body>''')
        for j in ("abd", "hip", "knee"):
            act.append(f'<position joint="{nm}_{j}" kp="{kp}" kv="{kv}" forcerange="-{tau} {tau}" forcelimited="true"/>')
    parts.append(cargo_module(bay_x, bay_z, length=tray_len, post_from=body_h))
    meta.front_extent = bl + 0.25          # leave room in front for the parcel to drop
    meta.rear_extent = bl + 0.03
    meta.half_width = hip_y + 0.05
    meta.spawn_z = 2 * L + foot_r + 0.005          # legs straight; the controller crouches first
    meta.extra = dict(bay=(bay_x, bay_z), actuators=act, controller=QuadController, leg=L, hip_x=hip_x,
                      hip_y=hip_y, foot_r=foot_r, h_nom=h_frac * 2 * L, gait=gait, body_h=body_h)
    return "\n".join(parts), meta


PRESETS = dict(
    quad_s=dict(leg=0.22, hip_x=0.25, hip_y=0.13, mass_body=8.0, battery=4.0, tray_len=0.44),
    quad_m=dict(leg=0.30, hip_x=0.33, hip_y=0.15, mass_body=12.0, battery=6.0, tray_len=0.52),
    quad_l=dict(leg=0.38, hip_x=0.40, hip_y=0.17, mass_body=16.0, battery=8.0, tray_len=0.52),
)
for _n, _kw in PRESETS.items():
    R.BUILDERS[_n] = (lambda n, kw: (lambda **o: quad(name=n, **{**kw, **o})))(_n, _kw)


def _rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _sm(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


GAITS = dict(
    # left pair swings in [0, 0.38], right pair in [0.5, 0.88]; body shifts sideways in the 4-foot gaps
    crawl=dict(T=2.2, swing=0.16, offs=dict(HL=0.08, FL=0.26, HR=0.58, FR=0.76), sway=0.4, stride=1.1),
    walk=dict(T=1.5, swing=0.16, offs=dict(HL=0.08, FL=0.26, HR=0.58, FR=0.76), sway=0.4, stride=1.4),
    trot=dict(T=0.5, swing=0.45, offs=dict(FL=0.0, HR=0.0, FR=0.5, HL=0.5), sway=0.0, stride=0.9),
)


class QuadController:
    """Foothold-planning crawl/trot controller with the same interface course.run() expects."""
    KATT = 1.0            # attitude feedback gain (sign tested empirically)
    BELLY = 0.08          # min clearance between chassis bottom and terrain, m
    TURN_IN_PLACE = 0.3   # rad heading error above which the robot stops and turns in place
    AHEAD = 0.06          # max body lead over the feet centroid, m
    LEAN = 0.25           # forward body shift per unit sin(pitch), in body heights
    SPLAY = 0.05          # feet placed this far outboard of the hips, m
    CLEAR = 0.07          # swing clearance over the highest terrain under the swing path, m

    def __init__(self, m, d, meta, g, p, design):
        self.m, self.d, self.meta, self.g, self.p, self.design = m, d, meta, g, p, design
        e = meta.extra
        self.L, self.hx, self.hy, self.fr, self.h_nom = e["leg"], e["hip_x"], e["hip_y"], e["foot_r"], e["h_nom"]
        self.body_h = e["body_h"]
        self.gait_mode = e.get("gait", "auto")
        self.path = np.array(g["path"], float)
        self.seglen = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        self.cum = np.concatenate([[0], np.cumsum(self.seglen)])
        aid = {m.actuator(i).trnid[0]: i for i in range(m.nu)}
        jq = lambda n: m.jnt_qposadr[m.joint(n).id]
        self.legs = []
        for nm, sx, sy in LEGS:
            self.legs.append(dict(nm=nm, hip=np.array([sx * self.hx, sy * self.hy, 0.0]), front=sx > 0,
                                  act=[aid[m.joint(f"{nm}_{j}").id] for j in ("abd", "hip", "knee")],
                                  site=m.site(f"foot{nm}").id, P=None, swing=False, cyc=-1))
        self.tray = aid[m.joint("tray_j").id]
        self.lid = aid[m.joint("lid_j").id]
        self.rid = m.body("robot").id
        self.ray_group = np.array([1, 0, 0, 0, 0, 0], np.uint8)
        self.phase, self.t_phase = "settle", 0.0
        self.s_best, self.t_best, self.fail = 0.0, 0.0, None
        self.stop_x = g["wall_x"] - meta.front_extent - 0.30
        self.init = False
        self.gait = "crawl"
        self.gait_t = 0.0
        self.want_stop = False
        self.zi = 0.0

    # ---------------- helpers
    def terrain(self, x, y):
        """Ground height under (x, y), seen from just above the robot (ignores porch roofs, door frames)."""
        gid = np.array([-1], np.int32)
        z0 = self.ray_z
        dist = mujoco.mj_ray(self.m, self.d, np.array([x, y, z0]), np.array([0, 0, -1.0]), self.ray_group, 1, -1, gid)
        return z0 - dist if dist >= 0 else 0.0

    def pose(self):
        pos = self.d.xpos[self.rid].copy()
        roll, pitch, yaw = _rpy(self.d.xquat[self.rid])
        return pos, roll, pitch, yaw

    def progress(self, xy):
        best, bs = 1e9, 0.0
        for i in range(len(self.seglen)):
            a, b = self.path[i], self.path[i + 1]
            t = np.clip(np.dot(xy - a, b - a) / self.seglen[i] ** 2, 0, 1)
            dd = np.linalg.norm(xy - (a + t * (b - a)))
            if dd < best:
                best, bs = dd, self.cum[i] + t * self.seglen[i]
        return bs, best

    def point_at(self, s):
        s = min(max(s, 0.0), self.cum[-1])
        i = min(np.searchsorted(self.cum, s, side="right") - 1, len(self.seglen) - 1)
        t = (s - self.cum[i]) / self.seglen[i]
        return self.path[i] + t * (self.path[i + 1] - self.path[i])

    def rough_ahead(self, xy, yaw, dist):
        c, s = math.cos(yaw), math.sin(yaw)
        hs = [self.terrain(xy[0] + k * c, xy[1] + k * s) for k in np.linspace(-self.hx - 0.2, dist, 12)]
        return max(hs) - min(hs)

    def flat(self, xy, f):
        n = np.array([-f[1], f[0]])
        zs = [self.terrain(*(xy + k * f)) for k in (-0.06, -0.03, 0.0, 0.04, 0.08, 0.11)]
        zs += [self.terrain(*(xy + k * n)) for k in (-0.05, 0.05)]
        return max(zs) - min(zs) < 0.012

    def foothold(self, leg, lead, v_des):
        f = np.array([math.cos(self.yaw_des), math.sin(self.yaw_des)])
        vel = self.d.qvel[:2]
        fb = np.clip(0.12 * (vel - v_des * f), -0.08, 0.08) if self.gait == "trot" else 0.0
        splay = np.array([0.0, math.copysign(self.SPLAY, leg["hip"][1]), 0.0])     # feet a bit outboard
        xy = self.base_xy + f * lead + (_rz(self.yaw_des) @ (leg["hip"] + splay))[:2] + fb
        for dl in (0.0, -0.03, 0.03, -0.06, 0.06, -0.09, 0.09, -0.12, 0.12, -0.15):
            if self.flat(xy + dl * f, f):
                xy = xy + dl * f
                break
        z = self.terrain(*xy)
        zl = min(lg["P"][2] for lg in self.legs if not lg["swing"]) - self.fr
        if z > zl + 0.30:                       # taller than any step: treat as a wall, keep the foot back
            xy = xy - 0.25 * f
            z = self.terrain(*xy)
        return np.array([xy[0], xy[1], z + self.fr])

    def ik(self, pb):
        L1 = L2 = self.L
        x, y, z = pb
        a = math.atan2(y, -z)
        zp = -math.hypot(y, z)
        D = math.hypot(x, zp)
        Dc = min(max(D, 0.22 * (L1 + L2)), 0.985 * (L1 + L2))
        x, zp = x * Dc / max(D, 1e-6), zp * Dc / max(D, 1e-6)
        c2 = (Dc * Dc - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        q2 = -math.acos(min(1.0, max(-1.0, c2)))
        q1 = math.atan2(-x, -zp) - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
        return a, q1, q2

    def ground_of(self, leg):
        return (leg["p1"][2] if leg["swing"] else leg["P"][2]) - self.fr

    # ---------------- main step
    def step(self, t):
        d = self.d
        pos, roll, pitch, yaw = self.pose()
        pitch_up = -pitch
        self.ray_z = pos[2] + 0.45
        if not self.init:
            self.init, self.t_last = True, t
            for lg in self.legs:
                sp = d.site_xpos[lg["site"]].copy()
                sp[2] = self.terrain(sp[0], sp[1]) + self.fr
                lg["P"] = sp
            self.base_xy = pos[:2].copy()
            self.yaw_des, self.pitch_des, self.z_des = yaw, 0.0, pos[2]
            self.s_des, _ = self.progress(pos[:2])
            self.base_off = pos[:2] - self.point_at(self.s_des)      # start off the path: blend onto it
        dt = max(t - self.t_last, 0.0)
        self.t_last = t
        s, lat = self.progress(pos[:2])
        if s > self.s_best + 0.05:
            self.s_best, self.t_best = s, t
        rough = self.rough_ahead(pos[:2], yaw, 1.3)
        on_steps = abs(pitch_up) > math.radians(7) or rough > 0.06
        v = 0.0
        lid_target, tray_off = 0.0, 0.0
        h_goal, pitch_bias = self.h_nom, 0.0
        if self.phase == "settle":
            if t > 1.2:
                self.phase, self.t_phase = "drive", t
        elif self.phase == "drive":
            tgt = self.point_at(self.s_des + 0.6)
            herr = math.atan2(tgt[1] - self.base_xy[1], tgt[0] - self.base_xy[0]) - self.yaw_des
            herr = (herr + math.pi) % (2 * math.pi) - math.pi
            turning = abs(herr) > self.TURN_IN_PLACE
            # corner ahead: path heading 1.5 m ahead differs from the current one
            a0, a1, a2 = (self.point_at(self.s_des + k) for k in (0.0, 0.3, 1.5))
            h0 = math.atan2(a1[1] - a0[1], a1[0] - a0[0]); h1 = math.atan2(a2[1] - a1[1], a2[0] - a1[0])
            turning = turning or abs((h1 - h0 + math.pi) % (2 * math.pi) - math.pi) > 0.15 or abs(herr) > 0.1
            if self.gait_mode in ("crawl", "trot", "walk"):
                want = "crawl" if ((on_steps or turning) and self.gait_mode == "walk") else self.gait_mode
            else:                                   # auto: slow crawl on steps/curbs/turns, fast walk on flat
                want = "crawl" if (on_steps or turning) else "walk"
            G = GAITS[self.gait]
            phi0 = (self.gait_t / GAITS[self.gait]["T"]) % 1.0
            at_null = min(abs(phi0 - 0.5), abs(phi0 - 1.0), phi0) < 0.04   # sway ~0 here
            if (want != self.gait and not any(lg["swing"] for lg in self.legs)
                    and (at_null or "trot" in (want, self.gait))):
                self.gait = want
                self.gait_t = (round(phi0 * 2) / 2 % 1.0) * GAITS[want]["T"]     # keep the gait phase
                for lg in self.legs:
                    lg["cyc"] = -1
                G = GAITS[self.gait]
            v = G["stride"] * self.L / G["T"]
            wmax = dict(crawl=0.2, walk=0.3).get(self.gait, 0.5)
            self.yaw_des += float(np.clip(1.5 * herr, -wmax, wmax)) * dt
            v *= max(0.2, math.cos(herr)) ** 2
            # body follows the feet: hold the body while it is ahead of the feet centroid
            f = np.array([math.cos(self.yaw_des), math.sin(self.yaw_des)])
            feet = np.mean([(lg["p1"] if lg["swing"] else lg["P"])[:2] for lg in self.legs], axis=0)
            ahead = float(np.dot(self.base_xy - feet, f))
            v_body = v * float(np.clip((self.AHEAD - ahead) / 0.04, 0.0, 1.0))
            self.s_des = min(self.s_des + v_body * dt, s + 0.15)
            self.base_off = self.base_off * math.exp(-dt / 3.0)
            self.base_xy = self.point_at(self.s_des) + self.base_off
            self.gait_t += dt
            if pos[0] > self.stop_x and pos[2] > self.g["porch_z"] and abs(pos[1] - self.g["porch_y"]) < 0.6:
                self.want_stop = True
            if self.want_stop and not any(lg["swing"] for lg in self.legs):
                self.phase, self.t_phase = "drop", t
            if t - self.t_best > 10.0:
                self.fail = "stuck"
        elif self.phase == "drop":
            dtp = t - self.t_phase
            h_goal, pitch_bias = 0.62 * self.h_nom, -0.12
            lid_target = 1.9 if dtp > 0.6 else 0.0
            if 1.8 < dtp < 5.0:
                tray_off = 1.05
            if dtp > 6.5:
                self.phase, self.t_phase = "done", t
        if abs(roll) > math.radians(55) or abs(pitch) > math.radians(65):
            self.fail = "tipped over"

        # ---- gait scheduling
        G = GAITS[self.gait]
        T, sw = G["T"], G["swing"]
        phi = (self.gait_t / T) % 1.0
        cyc = int(self.gait_t / T)
        for lg in self.legs:
            local = (phi - G["offs"][lg["nm"]]) % 1.0
            if (self.phase == "drive" and not self.want_stop and not lg["swing"] and local < sw
                    and lg["cyc"] != (cyc if local <= phi else cyc - 1)):
                lg["cyc"] = cyc if local <= phi else cyc - 1
                lg["swing"], lg["t0"] = True, self.gait_t - local * T
                lg["p0"] = d.site_xpos[lg["site"]].copy()
                lead = v * (sw * T + 0.5 * (1 - sw) * T)
                lg["p1"] = self.foothold(lg, lead, v)
                n = np.linspace(0, 1, 14)
                seg = [lg["p0"][:2] + k * (lg["p1"][:2] - lg["p0"][:2]) for k in n]
                zmax = max(self.terrain(*q) for q in seg) + self.fr
                lg["apex"] = max(lg["p0"][2], lg["p1"][2], zmax) + self.CLEAR
            if lg["swing"]:
                u = (self.gait_t - lg["t0"]) / (sw * T)
                if u >= 1.0 or self.phase != "drive":
                    sp = d.site_xpos[lg["site"]].copy()
                    sp[2] = self.terrain(sp[0], sp[1]) + self.fr - 0.004
                    lg["P"], lg["swing"] = sp, False
                else:
                    p0, p1, ap = lg["p0"], lg["p1"], lg["apex"]
                    xy = p0[:2] + (p1[:2] - p0[:2]) * _sm((u - 0.22) / 0.58)
                    if u < 0.7:
                        z = p0[2] + (ap - p0[2]) * _sm(u / 0.3)
                    else:
                        z = ap + (p1[2] - 0.012 - ap) * _sm((u - 0.7) / 0.3)
                    lg["tgt"] = np.array([xy[0], xy[1], z])

        # ---- body pose target from footholds
        k = min(1.0, dt / 0.3)
        gf = np.mean([self.ground_of(lg) for lg in self.legs if lg["front"]])
        gh = np.mean([self.ground_of(lg) for lg in self.legs if not lg["front"]])
        pitch_goal = math.atan2(gf - gh, 2 * self.hx)
        if self.phase == "drive":
            # terrain slope under and just ahead of the body (least-squares line through the profile):
            # on stairs this follows the flight angle before the feet are spread over it
            f = np.array([math.cos(self.yaw_des), math.sin(self.yaw_des)])
            ks = np.linspace(-self.hx - 0.1, self.hx + 0.3, 13)
            zs = np.array([self.terrain(*(self.base_xy + kk * f)) for kk in ks])
            slope = float(np.polyfit(ks, zs, 1)[0])
            pitch_goal = max(pitch_goal, math.atan(slope)) if slope > 0 else min(pitch_goal, math.atan(slope))
        pitch_goal = float(np.clip(pitch_goal, -0.65, 0.65)) + pitch_bias
        self.pitch_des += (pitch_goal - self.pitch_des) * k
        z_goal = (gf + gh) / 2 + h_goal
        if self.phase == "drive":
            # belly clearance: the chassis must clear every step nose under it at the commanded pitch
            f = np.array([math.cos(self.yaw_des), math.sin(self.yaw_des)])
            tp = math.tan(self.pitch_des)
            for kk in np.linspace(-self.hx - 0.08, self.hx + 0.08, 11):
                zt = self.terrain(*(self.base_xy + kk * f))
                z_goal = max(z_goal, zt - kk * tp + self.body_h + self.BELLY)
        self.z_des += (z_goal - self.z_des) * (min(1.0, dt / 0.6) if self.phase == "settle" else k)
        if self.phase != "settle":
            self.zi = float(np.clip(self.zi + 1.0 * (self.z_des - pos[2]) * dt, -0.05, 0.05))
        sway = 0.0
        if self.phase == "drive" and G["sway"] > 0:
            # smooth sinusoidal sway (peak lateral accel ~0.9 m/s^2): over the right feet while the
            # left legs swing (phi ~0.25), over the left feet while the right legs swing (phi ~0.75)
            sway = -G["sway"] * self.hy * math.sin(2 * math.pi * phi)
        e_y = (self.yaw_des - yaw + math.pi) % (2 * math.pi) - math.pi
        self.yi = float(np.clip(getattr(self, "yi", 0.0) + 1.5 * e_y * dt, -0.2, 0.2))
        Rz = _rz(self.yaw_des + 0.8 * e_y + self.yi)
        # lean forward on slopes: the cargo bay puts the COM high, so pitching up moves it back
        lean = self.LEAN * self.h_nom * math.sin(max(self.pitch_des, 0.0))
        c = np.array([*(self.base_xy + (Rz @ np.array([lean, sway, 0]))[:2]), self.z_des + self.zi])
        # attitude feedback: lean the commanded body against the measured roll/pitch error (PI)
        e_r, e_p = -roll, self.pitch_des - pitch_up
        self.ri = float(np.clip(getattr(self, "ri", 0.0) + 2.0 * e_r * dt, -0.15, 0.15))
        self.pi_ = float(np.clip(getattr(self, "pi_", 0.0) + 2.0 * e_p * dt, -0.15, 0.15))
        Rd = Rz @ _ry(-(self.pitch_des + self.KATT * (e_p + self.pi_))) @ _rx(self.KATT * (e_r + self.ri))
        for lg in self.legs:
            pw = lg["tgt"] if lg["swing"] else lg["P"]
            q = self.ik(Rd.T @ (pw - c) - lg["hip"])
            for a, qq in zip(lg["act"], q):
                d.ctrl[a] = qq
        d.ctrl[self.tray] = float(np.clip(pitch_up + tray_off, -0.75, 1.2))
        d.ctrl[self.lid] = lid_target
        return dict(s=s, lat=lat, pitch=pitch_up, roll=roll, rise=rough, yaw=yaw, v=v, w=0.0)
