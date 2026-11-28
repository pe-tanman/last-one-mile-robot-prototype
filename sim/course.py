"""Build a full model (course + robot + parcel) and run a curb-to-door mission.

Usage (from the sim folder):
  python course.py tracker --video ../out/tracker.mp4
  python course.py tristar --riser 0.197 --tread 0.254
Prints a JSON result line (success, time, failure reason, tilt, parcel g-load, energy).
"""
import argparse, json, math, os, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene as S
import robots as R
import quadruped  # noqa: F401  registers quad_s / quad_m / quad_l in R.BUILDERS


def build(design, course=None, robot_kw=None, seed=None):
    """seed=None: nominal run. seed=int: randomize parcel mass (2-7 kg), start pose, and grip (+-10%)."""
    rng = np.random.default_rng(seed) if seed is not None else None
    course = dict(course or {})
    if rng is not None:
        base = S.DEFAULTS["friction"] if "friction" not in course else course["friction"]
        course["friction"] = float(base * rng.uniform(0.9, 1.1))
    body, g, p = S.scene_xml(course)
    rk = dict(robot_kw or {})
    rk.setdefault("friction", p["friction"])
    rxml, meta = R.BUILDERS[design](**rk)
    sx, sy, _ = g["start"]
    z0 = meta.spawn_z
    yaw = math.atan2(g["path"][1][1] - sy, g["path"][1][0] - sx)
    pkg_mass = 4.0
    if rng is not None:
        sx += rng.uniform(-0.15, 0.15); sy += rng.uniform(-0.15, 0.15); yaw += rng.uniform(-0.15, 0.15)
        pkg_mass = float(rng.uniform(2.0, 7.0))
    pivot = meta.extra["bay"]
    lx = pivot[0] - 0.03
    pz = z0 + pivot[1] + 0.016 + 0.09 + 0.004
    pkg = R.package_xml((sx + lx * math.cos(yaw), sy + lx * math.sin(yaw), pz), mass=pkg_mass)
    act = []
    for j, r, *_ in meta.wheels:   # built-in (implicit) speed servos: stable at any gain
        tq = meta.extra.get("wheel_torque", 25)
        act.append(f'<velocity joint="{j}" kv="{3000.0 * r * r:.3f}" forcerange="-{tq} {tq}" forcelimited="true" ctrlrange="-80 80"/>')
    for j in [x[0] for x in meta.extra.get("spiders", [])]:
        act.append(f'<position joint="{j}" kp="1500" kv="60" forcerange="-150 150" forcelimited="true" ctrlrange="-1000 1000"/>')
    if design == "tracker":
        act += [f'<position joint="flip{s}_j" kp="1500" kv="40" forcerange="-150 150" forcelimited="true" ctrlrange="-0.6 1.4"/>' for s in "LR"]
    act += ['<position joint="tray_j" kp="600" kv="30" forcerange="-150 150" forcelimited="true" ctrlrange="-0.75 1.2"/>',
            '<position joint="lid_j" kp="30" kv="2" forcerange="-20 20" forcelimited="true" ctrlrange="0 2"/>']
    act += meta.extra.get("actuators", [])
    eq = meta.extra.get("equality", "")
    xml = f"""<mujoco model="{design}_house_course">
<compiler angle="radian" autolimits="true"/>
<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
<visual><global offwidth="1280" offheight="720"/><quality shadowsize="4096"/><headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>
<asset>{S.ASSETS}</asset>
<worldbody>
<light directional="true" pos="0 0 10" dir="-0.4 0.3 -1" diffuse="0.7 0.7 0.65" castshadow="true"/>
<geom name="street" type="plane" size="60 60 0.1" material="asphalt" friction="{p['friction']} 0.005 0.0001" contype="1" conaffinity="2"/>
{body}
<body name="robot" pos="{sx} {sy} {z0}" euler="0 0 {yaw:.4f}"><freejoint name="root"/>
{rxml}
</body>
{pkg}
</worldbody>
<equality>{eq}</equality>
<actuator>{''.join(act)}</actuator>
<sensor><accelerometer site="pkg_imu" name="pkg_acc"/></sensor>
</mujoco>"""
    return xml, meta, g, p


def quat_to_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class Controller:
    """Path following + design-specific step handling + door drop."""
    V_FLAT, V_STEPS = 1.0, 0.30
    SPIDER_RATE = 1.8      # rad/s cluster tumble rate on steps
    FLIP_ANGLE = 0.5       # rad, flipper tip-up while driving
    STAIR_FLIP = 0.0       # rad, tracker flipper target mid-staircase (negative = press down on the step noses)

    def __init__(self, m, d, meta, g, p, design):
        self.m, self.d, self.meta, self.g, self.p, self.design = m, d, meta, g, p, design
        self.path = np.array(g["path"], float)
        seg = np.diff(self.path, axis=0)
        self.seglen = np.linalg.norm(seg, axis=1)
        self.cum = np.concatenate([[0], np.cumsum(self.seglen)])
        jid = lambda n: m.joint(n).id
        aid = {m.actuator(i).trnid[0]: i for i in range(m.nu)}
        self.wheels = [(m.jnt_dofadr[jid(j)], aid[jid(j)], r, side, grp) for j, r, side, grp in meta.wheels]
        self.spiders = [(m.jnt_qposadr[jid(j)], m.jnt_dofadr[jid(j)], aid[jid(j)], ax, side)
                        for j, ax, side in meta.extra.get("spiders", [])]
        self.sp_mode = {"F": "roll", "B": "roll"}
        self.sp_hold = {}
        for qa, da, a, ax, side in self.spiders:
            self.sp_hold[(ax, side)] = 0.0
        self.tray = (m.jnt_qposadr[jid("tray_j")], m.jnt_dofadr[jid("tray_j")], aid[jid("tray_j")])
        self.lid = (m.jnt_qposadr[jid("lid_j")], m.jnt_dofadr[jid("lid_j")], aid[jid("lid_j")])
        if design == "tracker":
            self.flips = [(m.jnt_qposadr[jid(n)], m.jnt_dofadr[jid(n)], aid[jid(n)]) for n in ("flipL_j", "flipR_j")]
        self.rid = m.body("robot").id
        self.phase, self.t_phase = "drive", 0.0
        self.s_best, self.t_best = 0.0, 0.0
        self.fail = None
        self.ray_group = np.array([1, 0, 0, 0, 0, 0], np.uint8)
        self.stop_x = g["wall_x"] - meta.front_extent - 0.30
        self.on_steps = False
        self.turning = False

    # --- helpers
    def terrain(self, x, y):
        geomid = np.array([-1], np.int32)
        dist = mujoco.mj_ray(self.m, self.d, np.array([x, y, 4.0]), np.array([0, 0, -1.0]),
                             self.ray_group, 1, -1, geomid)
        return 4.0 - dist if dist >= 0 else 0.0

    def pose(self):
        pos = self.d.xpos[self.rid].copy()
        roll, pitch, yaw = quat_to_rpy(self.d.xquat[self.rid])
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
        s = min(s, self.cum[-1])
        i = min(np.searchsorted(self.cum, s, side="right") - 1, len(self.seglen) - 1)
        t = (s - self.cum[i]) / self.seglen[i]
        return self.path[i] + t * (self.path[i + 1] - self.path[i])

    def steps_ahead(self, pos, yaw, dist=0.9):
        """Max rise of the terrain within `dist` ahead of the robot's front, seen by a depth camera."""
        c, s = math.cos(yaw), math.sin(yaw)
        base = self.terrain(pos[0] - 0.0 * c, pos[1] - 0.0 * s)
        f0 = self.meta.front_extent
        hs = [self.terrain(pos[0] + (f0 + k) * c, pos[1] + (f0 + k) * s) for k in np.linspace(-0.2, dist, 7)]
        return max(hs) - base

    # --- main step
    def step(self, t):
        m, d = self.m, self.d
        pos, roll, pitch, yaw = self.pose()
        pitch_up = -pitch                       # nose-up positive
        xy = pos[:2]
        s, lat = self.progress(xy)
        if s > self.s_best + 0.05:
            self.s_best, self.t_best = s, t
        rise = self.steps_ahead(pos, yaw)
        self.on_steps = abs(pitch_up) > math.radians(7) or rise > 0.08
        v, w = 0.0, 0.0
        tray_target = pitch_up
        lid_target = 0.0
        if self.phase == "drive":
            look = 0.8
            tgt = self.point_at(s + look)
            dx, dy = tgt - xy
            herr = math.atan2(dy, dx) - yaw
            herr = (herr + math.pi) % (2 * math.pi) - math.pi
            vmax = self.V_STEPS if self.on_steps else self.V_FLAT
            if self.turning:
                v = 0.0
                if abs(herr) < math.radians(8):
                    self.turning = False
            else:
                v = vmax * max(0.0, math.cos(herr)) ** 4
                if abs(herr) > math.radians(35) and not self.on_steps:
                    self.turning = True
            w = float(np.clip(1.6 * herr, -0.7, 0.7))
            # yaw-rate feedback: skid steering slips, so push harder when it lags
            wz = self.d.qvel[5]
            w = float(np.clip(w + 1.2 * (w - wz), -1.6, 1.6))
            if pos[0] > self.stop_x and pos[2] > self.g["porch_z"] - 0.05 and abs(xy[1] - self.g["porch_y"]) < 0.6:
                self.phase, self.t_phase = "drop", t
            if t - self.t_best > 10.0:
                self.fail = "stuck"
        elif self.phase == "drop":
            dt = t - self.t_phase
            lid_target = 1.9 if dt > 0.3 else 0.0
            if 1.2 < dt < 4.5:
                tray_target = pitch_up + 1.05
            if dt > 6.0:
                self.phase, self.t_phase = "done", t
        # roll/pitch safety
        if abs(roll) > math.radians(55) or abs(pitch) > math.radians(65):
            self.fail = "tipped over"
        self.apply(v, w, tray_target, lid_target, t, pos, yaw, pitch_up)
        return dict(s=s, lat=lat, pitch=pitch_up, roll=roll, rise=rise, yaw=yaw, v=v, w=w)

    def apply(self, v, w, tray_target, lid_target, t, pos, yaw, pitch_up):
        d = self.d
        B = 2 * self.meta.half_width
        kv = 25.0
        climb = {}
        if self.design == "tristar":
            c, s_ = math.cos(yaw), math.sin(yaw)
            hx = self.meta.extra["hub_x"]
            for ax, sgn in (("F", 1), ("B", -1)):
                hpx, hpy = pos[0] + sgn * hx * c, pos[1] + sgn * hx * s_
                probe = [self.terrain(hpx + k * c, hpy + k * s_) for k in np.linspace(-0.22, 0.42, 9)]
                mode = "climb" if (max(probe) - min(probe) > 0.06 and v > 0) else "roll"
                # pitch governor: never let the front tumble while the body is already steeper
                # than a code staircase (prevents flipping over backwards); let the rear catch up
                if ax == "F" and pitch_up > math.radians(30):
                    mode = "hold"
                if ax == "B" and pitch_up < math.radians(-12):
                    mode = "hold"
                climb[ax] = mode
        for da, a, r, side, grp in self.wheels:
            vs = v - side * w * B / 2
            if self.design == "tristar" and climb.get(grp) in ("climb", "hold"):
                d.ctrl[a] = 0.0            # wheels act as feet while the cluster tumbles
            else:
                d.ctrl[a] = vs / r
        if self.design == "tristar":
            dtc = 0.01
            for qa, da, a, ax, side in self.spiders:
                q = d.qpos[qa]
                if climb[ax] == "climb":
                    sp = d.ctrl[a] if self.sp_hold.get((ax, side)) is None else q
                    d.ctrl[a] = min(sp + self.SPIDER_RATE * dtc, q + 0.35)
                    self.sp_hold[(ax, side)] = None
                else:
                    if self.sp_hold.get((ax, side)) is None:
                        self.sp_hold[(ax, side)] = (2 * math.pi / 3) * round((q - 0.15) / (2 * math.pi / 3))
                    d.ctrl[a] = self.sp_hold[(ax, side)]
        if self.design == "tracker":
            # tip up to meet a riser; fold down to extend the track once the body is pitched on the stairs
            if self.phase in ("drop", "done"):
                tgt = 1.25
            elif pitch_up < math.radians(20):
                tgt = self.FLIP_ANGLE                      # tip up to meet the next riser
            else:
                c_, s_ = math.cos(yaw), math.sin(yaw)
                fx = pos[0] + 0.36 * math.cos(pitch_up) * c_
                fy = pos[1] + 0.36 * math.cos(pitch_up) * s_
                crest = self.terrain(fx + 0.25 * c_, fy + 0.25 * s_) - self.terrain(fx, fy) < 0.05
                tgt = -0.65 if crest else self.STAIR_FLIP             # at the crest, push down on the porch to pull over
            for qa, da, a in self.flips:
                d.ctrl[a] = tgt
        qa, da, a = self.tray
        d.ctrl[a] = float(np.clip(tray_target, -0.75, 1.2))
        qa, da, a = self.lid
        d.ctrl[a] = lid_target

def scorer_package(m, d, g, p):
    pk = d.body("package").xpos
    ok_x = g["porch_x0"] - 0.05 < pk[0] < g["wall_x"]
    ok_y = abs(pk[1] - g["porch_y"]) < p["porch_w"] / 2
    ok_z = abs(pk[2] - (g["porch_z"] + 0.09)) < 0.12
    return bool(ok_x and ok_y and ok_z), pk.tolist()


def run(design, course=None, robot_kw=None, video=None, t_max=90.0, fps=30, size=(854, 480), quiet=False, seed=None):
    xml, meta, g, p = build(design, course, robot_kw, seed)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    ctl = meta.extra.get("controller", Controller)(m, d, meta, g, p, design)
    frames, renderer, cam = [], None, None
    if video:
        renderer = mujoco.Renderer(m, size[1], size[0])
        cam = mujoco.MjvCamera()
        cam.distance, cam.elevation, cam.azimuth = 3.0, -20, -20
        look = d.xpos[ctl.rid].copy()
    acc_id = m.sensor("pkg_acc").adr[0]
    pkg_g, energy, max_pitch, max_roll, log = [], 0.0, 0.0, 0.0, []
    n_ctrl = 5
    next_frame, step_i = 0.0, 0
    pkg_body = m.body("package").id
    lost_pkg = False
    info = {}
    while d.time < t_max:
        if step_i % n_ctrl == 0:
            info = ctl.step(d.time)
        mujoco.mj_step(m, d)
        step_i += 1
        energy += float(np.sum(np.abs(d.actuator_force * d.qvel[m.actuator_trnid[:, 0].clip(0)] * 0))) # placeholder
        # mechanical power of wheel/spider/flipper motors
        if step_i % n_ctrl == 0:
            pw = 0.0
            for i in range(m.nu):
                dof = m.jnt_dofadr[m.actuator_trnid[i, 0]]
                pw += abs(d.actuator_force[i] * d.qvel[dof])
            energy += pw * m.opt.timestep * n_ctrl
            a = d.sensordata[acc_id:acc_id + 3]
            if ctl.phase == "drive":
                pkg_g.append(np.linalg.norm(a - d.xmat[pkg_body].reshape(3, 3).T @ np.array([0, 0, 9.81])) / 9.81)
                rel = d.xpos[pkg_body] - d.xpos[ctl.rid]
                if np.linalg.norm(rel) > 1.0:
                    lost_pkg = True
                    ctl.fail = ctl.fail or "parcel fell out"
            max_pitch = max(max_pitch, abs(info["pitch"]))
            max_roll = max(max_roll, abs(info["roll"]))
            if step_i % (n_ctrl * 25) == 0:
                log.append([round(d.time, 2)] + [round(float(x), 3) for x in d.xpos[ctl.rid]] +
                           [round(math.degrees(info["pitch"]), 1), round(math.degrees(info["yaw"]),1), round(info["v"],2), round(info["w"],2), ctl.phase])
        if video and d.time >= next_frame:
            tgt = d.xpos[ctl.rid]
            look = 0.9 * look + 0.1 * tgt
            cam.lookat[:] = look + np.array([0, 0, 0.15])
            _, _, _, yaw = ctl.pose()
            az_goal = math.degrees(yaw) - 55
            cam.azimuth = cam.azimuth + 0.05 * (((az_goal - cam.azimuth + 180) % 360) - 180)
            renderer.update_scene(d, cam)
            frames.append((renderer.render().copy(), d.time, ctl.phase, info.get("pitch", 0)))
            next_frame += 1.0 / fps
        if ctl.fail or ctl.phase == "done":
            if ctl.phase == "done":
                for _ in range(int(1.5 / m.opt.timestep)):
                    mujoco.mj_step(m, d)
                    if video and d.time >= next_frame:
                        renderer.update_scene(d, cam)
                        frames.append((renderer.render().copy(), d.time, "done", 0))
                        next_frame += 1.0 / fps
            break
    delivered, pkpos = scorer_package(m, d, g, p)
    pkg_g = np.array(pkg_g) if pkg_g else np.zeros(1)
    # smooth 40 ms window to ignore single-step contact spikes
    k = 4
    pg = np.convolve(pkg_g, np.ones(k) / k, mode="valid") if len(pkg_g) > k else pkg_g
    res = dict(design=design, success=bool(delivered and not ctl.fail), delivered_on_porch=delivered,
               failure=ctl.fail or ("timeout" if ctl.phase != "done" and not delivered else None),
               time_s=round(d.time, 1), progress_m=round(ctl.s_best, 2), path_len_m=round(ctl.cum[-1], 2),
               max_pitch_deg=round(math.degrees(max_pitch), 1), max_roll_deg=round(math.degrees(max_roll), 1),
               parcel_peak_g=round(float(np.max(pg)), 2), parcel_p95_g=round(float(np.percentile(pg, 95)), 2),
               energy_Wh=round(energy / 3600, 3), parcel_final=[round(x, 2) for x in pkpos],
               robot_mass_kg=round(float(sum(m.body_mass[i] for i in range(m.nbody) if m.body_rootid[i] == ctl.rid)), 1),
               course={k: p[k] for k in ("riser", "tread", "n_steps", "curb_cut", "friction", "heave_lip")}, seed=seed,
               parcel_kg=round(float(m.body_mass[m.body('package').id]), 2),
               robot_params=meta.params)
    if video and frames:
        save_video(frames, video, design, res)
    return res, log


def save_video(frames, path, design, res):
    from PIL import Image, ImageDraw, ImageFont
    import imageio.v2 as iio
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22)
        small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 18)
    except Exception:
        font = small = ImageFont.load_default()
    names = dict(tracker="A. Tracker (tracks + flippers)", tristar="B. Tri-Star (tumbling wheel clusters)",
                 rocker="C. Rocker (6-wheel rocker-bogie)")
    w = iio.get_writer(path, fps=30, codec="libx264", quality=7, macro_block_size=8)
    for img, t, phase, pitch in frames:
        im = Image.fromarray(img)
        dr = ImageDraw.Draw(im)
        dr.rectangle([0, 0, im.width, 40], fill=(20, 24, 28))
        dr.text((12, 8), names.get(design, design), font=font, fill=(255, 255, 255))
        dr.text((im.width - 330, 10), f"t={t:5.1f}s  {phase}  pitch {math.degrees(pitch):4.0f}°", font=small, fill=(200, 230, 230))
        w.append_data(np.asarray(im))
    im = Image.fromarray(frames[-1][0]); dr = ImageDraw.Draw(im)
    msg = "DELIVERED to porch" if res["success"] else f"FAILED: {res['failure'] or 'parcel not on porch'}"
    dr.rectangle([0, im.height - 50, im.width, im.height], fill=(20, 24, 28))
    dr.text((12, im.height - 40), f"{msg}   time {res['time_s']} s   max pitch {res['max_pitch_deg']}°   parcel peak {res['parcel_peak_g']} g",
            font=small, fill=(255, 220, 120) if not res["success"] else (150, 255, 170))
    for _ in range(45):
        w.append_data(np.asarray(im))
    w.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("design", choices=list(R.BUILDERS))
    ap.add_argument("--video")
    ap.add_argument("--riser", type=float); ap.add_argument("--tread", type=float)
    ap.add_argument("--steps", type=int); ap.add_argument("--no-curb-cut", action="store_true")
    ap.add_argument("--friction", type=float); ap.add_argument("--heave", type=float)
    ap.add_argument("--tmax", type=float, default=90)
    ap.add_argument("--robot", default="{}", help='JSON robot params, e.g. \'{"wheel_r":0.14}\'')
    ap.add_argument("--log", action="store_true")
    ap.add_argument("--stair-flip", type=float, help="tracker flipper angle on the stairs (rad), e.g. -0.3")
    a = ap.parse_args()
    course = {}
    if a.riser: course["riser"] = a.riser
    if a.tread: course["tread"] = a.tread
    if a.steps: course["n_steps"] = a.steps
    if a.no_curb_cut: course["curb_cut"] = False
    if a.friction: course["friction"] = a.friction
    if a.heave is not None: course["heave_lip"] = a.heave
    if a.stair_flip is not None: Controller.STAIR_FLIP = a.stair_flip
    res, log = run(a.design, course, json.loads(a.robot), video=a.video, t_max=a.tmax)
    if a.log:
        for row in log: print(row)
    print(json.dumps(res))
