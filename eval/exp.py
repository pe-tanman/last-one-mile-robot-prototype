"""Evaluator's targeted experiments. Imports the sim modules without editing them.

  python3 exp.py mission rocker --course '{"riser":0.18}' --robot '{"spacing":0.34}' --wheel-torque 80
  python3 exp.py mission tracker --course '{"friction":0.6,"riser":0.197,"tread":0.254}' --pkg-mass 10
  python3 exp.py descent tracker --course '{}'
Prints one JSON line.
"""
import argparse, json, math, os, re, sys
os.environ.setdefault("MUJOCO_GL", "egl")
SIM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim")
sys.path.insert(0, SIM)
import numpy as np
import mujoco
import course as C
import robots as R
import scene as S


def patch_still(path):
    """Wrap the end-of-run scorer so it also renders the final state (side + oblique views)."""
    orig = C.scorer_package

    def wrapped(m, d, g, p):
        save_still(m, d, path)
        return orig(m, d, g, p)
    C.scorer_package = wrapped


def save_still(m, d, path):
    from PIL import Image
    r = mujoco.Renderer(m, 540, 960)
    cam = mujoco.MjvCamera()
    rid = m.body("robot").id
    ims = []
    for az, el, dist in ((90, -8, 2.6), (140, -25, 3.0)):
        cam.lookat[:] = d.xpos[rid] + np.array([0, 0, 0.1])
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam)
        ims.append(r.render().copy())
    Image.fromarray(np.concatenate(ims, axis=1)).save(path)
    # contact dump: robot-vs-world contacts with normal force
    f6 = np.zeros(6)
    rows = []
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
        mujoco.mj_contactForce(m, d, i, f6)
        rows.append(f"{b1:>10s} | {b2:>10s} | {m.geom(c.geom1).name or c.geom1} / {m.geom(c.geom2).name or c.geom2} "
                    f"pos={np.round(c.pos, 3).tolist()} n={np.round(c.frame[:3], 2).tolist()} Fn={f6[0]:.0f} N")
    open(path.rsplit(".", 1)[0] + "_contacts.txt", "w").write("\n".join(rows))


class StairFlipController(C.Controller):
    """Tracker variant: while pitched up on the stairs (and not at the crest), hold the flippers
    tipped up by STAIR_FLIP rad instead of folding them flat, so the flipper wheels meet each
    riser nose from above rather than at axle height."""
    STAIR_FLIP = 0.0

    def apply(self, v, w, tray_target, lid_target, t, pos, yaw, pitch_up):
        super().apply(v, w, tray_target, lid_target, t, pos, yaw, pitch_up)
        if self.design != "tracker" or self.phase != "drive" or pitch_up < math.radians(20):
            return
        c_, s_ = math.cos(yaw), math.sin(yaw)
        fx = pos[0] + 0.36 * math.cos(pitch_up) * c_
        fy = pos[1] + 0.36 * math.cos(pitch_up) * s_
        crest = self.terrain(fx + 0.25 * c_, fy + 0.25 * s_) - self.terrain(fx, fy) < 0.05
        if not crest:
            for qa, da, a in self.flips:
                self.d.ctrl[a] = self.STAIR_FLIP


def patch(design, wheel_torque=None, pkg_mass=None):
    if wheel_torque is not None:
        orig = R.BUILDERS[design]

        def wrapped(**kw):
            xml, meta = orig(**kw)
            meta.extra["wheel_torque"] = wheel_torque
            return xml, meta
        R.BUILDERS[design] = wrapped
    if pkg_mass is not None:
        orig_pkg = R.package_xml
        R.package_xml = lambda pos, mass=4.0, half=(0.17, 0.13, 0.09): orig_pkg(pos, mass=pkg_mass, half=half)


def descent(design, course, robot_kw, t_max=60.0, still=None, logfile=None):
    """Start on the porch facing the steps (parcel already dropped) and drive down to the walkway."""
    xml, meta, g, p = C.build(design, course, robot_kw)
    sx, sy, _ = g["start"]
    x0 = g["wall_x"] - 0.75 - meta.rear_extent * 0.3
    y0 = g["porch_y"]
    z0 = g["porch_z"] + meta.spawn_z + 0.01
    # move the robot onto the porch, facing -x (toward the steps); park the parcel far away
    xml = re.sub(r'<body name="robot" pos="[^"]+" euler="[^"]+">',
                 f'<body name="robot" pos="{x0:.4f} {y0:.4f} {z0:.4f}" euler="0 0 {math.pi:.4f}">', xml)
    xml = re.sub(r'<body name="package" pos="[^"]+">', '<body name="package" pos="-6 -8 0.2">', xml)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    g2 = dict(g)
    g2["path"] = [(x0, y0), (p["step_x"] - 1.6, y0)]
    ctl = C.Controller(m, d, meta, g2, p, design)
    ctl.stop_x = 1e9                       # never trigger the drop
    ctl.V_FLAT = 0.3                       # approach the drop edge slowly
    max_pitch = max_roll = 0.0
    peak_acc = []
    step_i = 0
    info = {}
    z_ground = g["z_top"]
    done = False
    log = []
    while d.time < t_max:
        if step_i % 5 == 0:
            info = ctl.step(d.time)
            max_pitch = max(max_pitch, abs(info["pitch"]))
            max_roll = max(max_roll, abs(info["roll"]))
            # body acceleration magnitude (proxy for the jolt the robot takes going down)
            peak_acc.append(np.linalg.norm(d.cacc[ctl.rid][3:]) / 9.81)
            if step_i % 125 == 0:
                log.append([round(d.time, 2)] + [round(float(x), 3) for x in d.xpos[ctl.rid]] +
                           [round(math.degrees(info["pitch"]), 1), round(math.degrees(info["roll"]), 1), round(info["v"], 2)])
        mujoco.mj_step(m, d)
        step_i += 1
        pos = d.xpos[ctl.rid]
        if pos[0] < p["step_x"] - 0.9 and pos[2] < z_ground + meta.spawn_z + 0.08:
            done = True
            break
        if ctl.fail:
            break
    if still:
        save_still(m, d, still)
    if logfile:
        open(logfile, "w").write("\n".join(str(r) for r in log))
    pa = np.array(peak_acc) if peak_acc else np.zeros(1)
    k = 4
    pa = np.convolve(pa, np.ones(k) / k, mode="valid") if len(pa) > k else pa
    return dict(mode="descent", design=design, success=bool(done and not ctl.fail),
                failure=ctl.fail or (None if done else "timeout"), time_s=round(d.time, 1),
                max_pitch_deg=round(math.degrees(max_pitch), 1), max_roll_deg=round(math.degrees(max_roll), 1),
                body_peak_accel_g=round(float(np.max(pa)), 2),
                final_pos=[round(float(x), 2) for x in d.xpos[ctl.rid]], course=course, robot=robot_kw)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["mission", "descent"])
    ap.add_argument("design")
    ap.add_argument("--course", default="{}")
    ap.add_argument("--robot", default="{}")
    ap.add_argument("--wheel-torque", type=float)
    ap.add_argument("--pkg-mass", type=float)
    ap.add_argument("--tmax", type=float, default=110)
    ap.add_argument("--label", default="")
    ap.add_argument("--still")
    ap.add_argument("--logfile")
    ap.add_argument("--flip-angle", type=float)
    ap.add_argument("--stair-flip", type=float)
    a = ap.parse_args()
    patch(a.design, a.wheel_torque, a.pkg_mass)
    if a.flip_angle is not None:
        C.Controller.FLIP_ANGLE = a.flip_angle
    if a.stair_flip is not None:
        StairFlipController.STAIR_FLIP = a.stair_flip
        C.Controller = StairFlipController     # course.run() looks the class up by name
    if a.still and a.mode == "mission":
        patch_still(a.still)
    course, rk = json.loads(a.course), json.loads(a.robot)
    if a.mode == "mission":
        res, log = C.run(a.design, course, rk, video=None, t_max=a.tmax)
        if a.logfile:
            open(a.logfile, "w").write("\n".join(str(r) for r in log))
    else:
        res = descent(a.design, course, rk, t_max=min(a.tmax, 60), still=a.still, logfile=a.logfile)
    res["label"] = a.label
    res["overrides"] = dict(wheel_torque=a.wheel_torque, pkg_mass=a.pkg_mass)
    print(json.dumps(res))
