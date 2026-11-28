"""Three first-concept curb-to-door robots, generated as MJCF from parameters.

Every robot shares the same cargo module: a self-leveling tray on a pitch hinge
(also used to tip the package out at the door) with a lockable lid, carrying a
13x10x7 in, 4 kg parcel.  Wheels are torque motors; speed loops run in Python.

  tracker : skid-steer rubber tracks + front flippers (PackBot-style)
  tristar : four tri-star wheel clusters that roll on flat ground and tumble up steps
  rocker  : six big hub-motor wheels on a passive rocker-bogie suspension
"""
import math
from dataclasses import dataclass, field

RC = 'contype="2" conaffinity="1" group="2"'        # robot collision geoms
VIS = 'contype="0" conaffinity="0" group="1"'       # visual only
WHITE, TEAL, DARK, TIRE = "0.93 0.93 0.91 1", "0.05 0.55 0.58 1", "0.18 0.19 0.21 1", "0.08 0.08 0.09 1"


@dataclass
class Meta:
    name: str
    wheels: list = field(default_factory=list)     # (joint, radius, side +1 left/-1 right, group)
    extra: dict = field(default_factory=dict)
    front_extent: float = 0.5
    rear_extent: float = 0.5
    half_width: float = 0.3
    spawn_z: float = 0.2
    params: dict = field(default_factory=dict)


def _wheel(name, pos, r, hw, friction, mass, side, meta, group, rgba=TIRE):
    meta.wheels.append((f"{name}_j", r, side, group))
    return (f'<body name="{name}" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}">'
            f'<joint name="{name}_j" type="hinge" axis="0 1 0" damping="0.02" armature="0.03"/>'
            f'<geom type="cylinder" size="{r:.4f} {hw:.4f}" zaxis="0 1 0" mass="{mass}" rgba="{rgba}" '
            f'friction="{friction} 0.005 0.0001" condim="3" {RC}/>'
            f'<geom type="cylinder" size="{r*0.55:.4f} {hw+0.002:.4f}" zaxis="0 1 0" rgba="{TEAL}" mass="0" {VIS}/>'
            f'</body>')


def cargo_module(pivot_x, pivot_z, length=0.52, half_w=0.18, wall_h=0.20, post_from=0.08):
    """Self-leveling cargo tray pivoting about its own middle (so leveling does not shift
    the center of mass), raised on two posts so it can also tip forward to drop the parcel.
    A lid with a front flap closes the bay while driving."""
    L = length
    fr = 'friction="0.45 0.005 0.0001"'
    return f'''
<geom type="box" size="0.03 0.012 {(pivot_z-post_from)/2:.3f}" pos="{pivot_x:.3f} {half_w-0.03:.3f} {(pivot_z+post_from)/2:.3f}" rgba="{DARK}" mass="0.4" {VIS}/>
<geom type="box" size="0.03 0.012 {(pivot_z-post_from)/2:.3f}" pos="{pivot_x:.3f} {-half_w+0.03:.3f} {(pivot_z+post_from)/2:.3f}" rgba="{DARK}" mass="0.4" {VIS}/>
<body name="tray" pos="{pivot_x:.3f} 0 {pivot_z:.3f}">
  <joint name="tray_j" type="hinge" axis="0 1 0" range="-0.75 1.2" damping="3" armature="0.05"/>
  <geom name="tray_floor" type="box" size="{L/2:.3f} {half_w:.3f} 0.008" pos="0 0 0.008" mass="1.5" rgba="{DARK}" {fr} {RC}/>
  <geom type="box" size="0.008 {half_w:.3f} {wall_h/2:.3f}" pos="{-L/2+0.008:.3f} 0 {wall_h/2+0.016:.3f}" mass="0.3" rgba="{WHITE}" {fr} {RC}/>
  <geom type="box" size="{L/2:.3f} 0.008 {wall_h/2:.3f}" pos="0 {half_w:.3f} {wall_h/2+0.016:.3f}" mass="0.3" rgba="{WHITE}" {fr} {RC}/>
  <geom type="box" size="{L/2:.3f} 0.008 {wall_h/2:.3f}" pos="0 {-half_w:.3f} {wall_h/2+0.016:.3f}" mass="0.3" rgba="{WHITE}" {fr} {RC}/>
  <body name="lid" pos="{-L/2+0.008:.3f} 0 {wall_h+0.03:.3f}">
    <joint name="lid_j" type="hinge" axis="0 -1 0" range="0 2.0" damping="0.5"/>
    <geom type="box" size="{L/2:.3f} {half_w+0.012:.3f} 0.008" pos="{L/2:.3f} 0 0" mass="0.3" rgba="{TEAL}" {VIS}/>
    <geom type="box" size="0.008 {half_w+0.012:.3f} {wall_h/2+0.01:.3f}" pos="{L:.3f} 0 {-wall_h/2-0.01:.3f}" mass="0.1" rgba="{TEAL}" {VIS}/>
    <geom type="box" size="0.02 0.05 0.005" pos="{L-0.03:.3f} 0 0.01" rgba="0.9 0.75 0.1 1" mass="0" {VIS}/>
  </body>
</body>'''


def package_xml(pos, mass=4.0, half=(0.17, 0.13, 0.09)):
    return (f'<body name="package" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}"><freejoint name="pkg"/>'
            f'<geom name="pkg" type="box" size="{half[0]} {half[1]} {half[2]}" mass="{mass}" rgba="0.72 0.55 0.36 1" '
            f'friction="0.5 0.005 0.0001" contype="3" conaffinity="3" group="2"/>'
            f'<geom type="box" size="{half[0]+0.001} 0.02 {half[2]+0.001}" rgba="0.85 0.8 0.65 1" mass="0" {VIS}/>'
            f'<site name="pkg_imu" pos="0 0 0"/></body>')


# ---------------------------------------------------------------- tracker
def tracker(friction=1.0, flipper_len=0.31, track_r=0.06, n_track=18, mass_body=14.0, battery_x=0.10, bay_z=0.22, bay_x=0.10):
    meta = Meta("tracker", params=dict(flipper_len=flipper_len, track_r=track_r, n_track=n_track, battery_x=battery_x, bay_x=bay_x, bay_z=bay_z))
    hc = 0.16                       # chassis center height above ground
    half_L, half_W = 0.36, 0.13
    zr = track_r - hc               # wheel-axle z relative to chassis center
    ys, yf = 0.18, 0.255
    xs = [-half_L + 2 * half_L * i / (n_track - 1) for i in range(n_track)]
    parts = [f'<geom name="chassis" type="box" size="{half_L} {half_W} 0.08" mass="{mass_body}" rgba="{WHITE}" friction="0.6 0.005 0.0001" {RC}/>',
             f'<geom name="battery" type="box" size="0.18 0.10 0.025" pos="{battery_x} 0 -0.05" mass="8" rgba="{DARK}" {VIS}/>',
             f'<geom type="box" size="0.01 0.10 0.03" pos="{half_L+0.005} 0 0.03" rgba="0.1 0.1 0.12 1" mass="0" {VIS}/>',
             f'<site name="cam" pos="{half_L} 0 0.04"/>']
    for side in (1, -1):
        y = side * ys
        parts.append(f'<geom type="capsule" fromto="{-half_L} {y} {zr} {half_L} {y} {zr}" size="{track_r+0.006}" rgba="0.12 0.12 0.13 1" mass="0" {VIS}/>')
        for i, x in enumerate(xs):
            parts.append(_wheel(f"tw{'L' if side>0 else 'R'}{i}", (x, y, zr), track_r, 0.04, friction, 0.25, side, meta, "track"))
        # flipper pivots on the front sprocket axle, tip-up positive
        radii = [0.06, 0.055, 0.05, 0.045]
        ds = [flipper_len * k / 3.9 for k in (1, 2, 3, 3.9)]
        fl = [f'<body name="flip{"L" if side>0 else "R"}" pos="{half_L} {side*yf} {zr}">',
              f'<joint name="flip{"L" if side>0 else "R"}_j" type="hinge" axis="0 -1 0" range="-0.6 1.4" damping="5" armature="0.05"/>',
              f'<geom type="capsule" fromto="0 0 0 {ds[-1]:.3f} 0 {radii[-1]-0.06:.3f}" size="0.05" rgba="0.12 0.12 0.13 1" mass="0.8" {VIS}/>']
        for k, (d, r) in enumerate(zip(ds, radii)):
            fl.append(_wheel(f"fw{'L' if side>0 else 'R'}{k}", (d, 0, r - 0.06), r, 0.03, friction, 0.2, side, meta, "flipper"))
        fl.append('</body>')
        parts.append("".join(fl))
    parts.append(cargo_module(bay_x, bay_z, length=0.54))
    meta.extra['bay'] = (bay_x, bay_z)
    meta.front_extent = half_L + flipper_len + 0.045
    meta.rear_extent = half_L + track_r
    meta.half_width = yf + 0.03
    meta.spawn_z = hc + 0.005
    meta.extra.update(hc=hc)
    return "\n".join(parts), meta


# ---------------------------------------------------------------- tri-star
def tristar(friction=1.0, arm=0.19, wheel_r=0.075, hub_x=0.40, mass_body=16.0, bay_x=0.10, bay_z=0.24, battery_x=0.12):
    meta = Meta("tristar", params=dict(arm=arm, wheel_r=wheel_r, hub_x=hub_x, bay_x=bay_x, bay_z=bay_z, battery_x=battery_x))
    hc = arm * 0.5 + wheel_r        # hub height with two wheels down
    yh = 0.25
    hl = hub_x + 0.01
    parts = [f'<geom name="chassis" type="box" size="{hl:.3f} 0.17 0.085" mass="{mass_body}" rgba="{WHITE}" friction="0.6 0.005 0.0001" {RC}/>',
             f'<geom name="battery" type="box" size="0.16 0.12 0.025" pos="{battery_x} 0 -0.05" mass="8" rgba="{DARK}" {VIS}/>',
             f'<geom type="box" size="0.01 0.10 0.03" pos="{hl+0.005:.3f} 0 0.03" rgba="0.1 0.1 0.12 1" mass="0" {VIS}/>',
             f'<site name="cam" pos="{hl:.3f} 0 0.04"/>']
    for ax, x in (("F", hub_x), ("B", -hub_x)):
        for side in (1, -1):
            s = "L" if side > 0 else "R"
            sp = [f'<body name="spider{ax}{s}" pos="{x} {side*yh} 0">',
                  f'<joint name="spider{ax}{s}_j" type="hinge" axis="0 1 0" damping="0.5" armature="0.05"/>',
                  f'<geom type="cylinder" size="0.035 0.03" zaxis="0 1 0" pos="0 {-side*0.035} 0" mass="0.8" rgba="{TEAL}" {VIS}/>']
            for k, a in enumerate((90, 210, 330)):
                ar = math.radians(a)
                wx, wz = arm * math.cos(ar), arm * math.sin(ar)
                sp.append(f'<geom type="capsule" fromto="0 {-side*0.035} 0 {wx:.4f} {-side*0.035} {wz:.4f}" size="0.018" rgba="{DARK}" mass="0.15" {VIS}/>')
                sp.append(_wheel(f"w{ax}{s}{k}", (wx, 0, wz), wheel_r, 0.028, friction, 0.35, side, meta, ax))
            sp.append('</body>')
            parts.append("".join(sp))
            meta.extra.setdefault("spiders", []).append((f"spider{ax}{s}_j", ax, side))
    parts.append(cargo_module(bay_x, bay_z, length=0.50, post_from=0.085))
    meta.extra['bay'] = (bay_x, bay_z)
    meta.front_extent = hub_x + arm * math.cos(math.radians(30)) + wheel_r
    meta.rear_extent = meta.front_extent
    meta.half_width = yh + 0.03
    meta.spawn_z = hc + 0.005
    meta.extra.update(hc=hc, arm=arm, hub_x=hub_x)
    return "\n".join(parts), meta


# ---------------------------------------------------------------- rocker-bogie
def rocker(friction=1.0, wheel_r=0.12, spacing=0.42, mass_body=14.0, bay_x=0.10, bay_z=0.20, battery_x=0.12, bogie_lim=0.45):
    meta = Meta("rocker", params=dict(wheel_r=wheel_r, spacing=spacing, bay_x=bay_x, bay_z=bay_z, battery_x=battery_x))
    lift = 0.15
    hc = wheel_r + lift             # chassis center (and rocker pivot) height
    yp, yw = 0.20, 0.25
    parts = [f'<geom name="chassis" type="box" size="0.28 0.16 0.08" mass="{mass_body}" rgba="{WHITE}" friction="0.6 0.005 0.0001" {RC}/>',
             f'<geom name="battery" type="box" size="0.16 0.12 0.025" pos="{battery_x} 0 -0.05" mass="8" rgba="{DARK}" {VIS}/>',
             f'<geom type="box" size="0.01 0.10 0.03" pos="0.285 0 0.03" rgba="0.1 0.1 0.12 1" mass="0" {VIS}/>',
             f'<site name="cam" pos="0.28 0 0.04"/>']
    bz = 0.07                        # bogie pivot height above wheel axles
    for side in (1, -1):
        s = "L" if side > 0 else "R"
        dy = side * (yw - yp)
        r = [f'<body name="rock{s}" pos="0 {side*yp} 0">',
             f'<joint name="rock{s}_j" type="hinge" axis="0 1 0" range="-0.7 0.7" damping="1"/>',
             f'<geom type="capsule" fromto="0 {dy*0.5} 0 {spacing} {dy*0.5} {-lift}" size="0.022" rgba="{TEAL}" mass="1.0" {RC}/>',
             f'<geom type="capsule" fromto="0 {dy*0.5} 0 {-spacing/2} {dy*0.5} {-lift+bz}" size="0.022" rgba="{TEAL}" mass="0.6" {RC}/>',
             _wheel(f"w0{s}", (spacing, dy, -lift), wheel_r, 0.035, friction, 1.2, side, meta, "front"),
             f'<body name="bogie{s}" pos="{-spacing/2} {dy*0.5} {-lift+bz}">',
             f'<joint name="bogie{s}_j" type="hinge" axis="0 1 0" range="-{bogie_lim} {bogie_lim}" damping="1"/>',
             f'<geom type="capsule" fromto="{-spacing/2} 0 {-bz} {spacing/2} 0 {-bz}" size="0.02" rgba="{TEAL}" mass="0.5" {VIS}/>',
             f'<geom type="capsule" fromto="0 0 0 {spacing/2} 0 {-bz}" size="0.02" rgba="{TEAL}" mass="0.2" {RC}/>',
             f'<geom type="capsule" fromto="0 0 0 {-spacing/2} 0 {-bz}" size="0.02" rgba="{TEAL}" mass="0.2" {RC}/>',
             _wheel(f"w1{s}", (spacing/2, dy*0.5, -bz), wheel_r, 0.035, friction, 1.2, side, meta, "mid"),
             _wheel(f"w2{s}", (-spacing/2, dy*0.5, -bz), wheel_r, 0.035, friction, 1.2, side, meta, "rear"),
             '</body></body>']
        parts.append("".join(r))
    parts.append(cargo_module(bay_x, bay_z, length=0.50))
    meta.front_extent = spacing + wheel_r
    meta.rear_extent = spacing + wheel_r
    meta.half_width = yw + 0.035
    meta.spawn_z = hc + 0.005
    meta.extra = dict(hc=hc, bay=(bay_x, bay_z), wheel_torque=40, equality='<joint joint1="rockL_j" joint2="rockR_j" polycoef="0 -1 0 0 0"/>')
    return "\n".join(parts), meta


BUILDERS = dict(tracker=tracker, tristar=tristar, rocker=rocker)
