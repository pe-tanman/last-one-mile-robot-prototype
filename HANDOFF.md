# Handoff: quadruped curb-to-door delivery AI

Status on 29 Nov 2026: **exploration only, no code written yet.** This file records the goal, what was
checked in the cloud container, and the build plan, so the work can continue on a local Apple Silicon (M4) machine.

## Goal (from the request)

Build an AI model that takes a parcel from the curb to the front door, drops it, and walks back to the
**same curb spot**, for any house.

- Robot: four-legged Unitree robot from <https://github.com/unitreerobotics/unitree_mujoco>, with a carrier
  mechanism on top.
- Learning: reinforcement learning, plus rule-based reasoning and/or a visual-to-action model.
- Training worlds: randomized neighborhoods and many kinds of houses, built from open-source real-world 3D models,
  realistic enough that camera images matter. Start every episode at the curb.
- Sensors: camera preferred; LiDAR only if needed.
- Packages: many sizes and weights.
- Motion: stable, efficient, fast, safe.
- Training: many parallel agents, accelerated.

## Findings so far

**Robot model (unitree_mujoco, BSD-3-Clause).** Robots in `unitree_robots/`: a2, as2, b2, b2w, g1, go2, go2w, h1,
h1_2, h2, r1. Go2 notes:
- `go2.xml` uses torque `motor` actuators: ±23.7 N·m on hip/thigh, ±45.43 N·m on the knee. Foot spheres have r 0.022,
  friction 0.4, condim 6. Options: `cone="elliptic" impratio="100"`.
- **Ordering gotcha:** the actuators are listed FR, FL, RR, RL, but the joints/qpos are FL, FR, RL, RR. Map by name,
  or define your own actuators.
- Keyframe `home`: base z 0.27, legs (0, 0.9, -1.8) ×4.
- Physics speed in the cloud container (x86, one core, dt 0.004, PD in Python each step): about 21.8k steps/s.
  That is about 4k policy steps/s per core at 50 Hz control with 5 substeps. An M4 should be faster per core.

**Rendering.** In the container's software GL, MuJoCo's default 4096² shadow map capped every resolution at about
18–28 fps. With shadows off, a 64×80 frame rendered at about 1,100 fps and 240×320 at about 230 fps.
Render training cameras small and without shadows (or with a 512 shadow map); keep shadows for demo videos.
On macOS, `mujoco.Renderer` uses CGL (do not set `MUJOCO_GL=egl`). The interactive viewer needs `mjpython`.

**Open-source real-world assets** (all fetched with plain `git clone`, sparse where large):

| Source | License | Useful content |
|---|---|---|
| `osrf/gazebo_models` | CC-BY 3.0 (repo LICENSE; author in each `model.config`) | Textured houses `house_1/2/3`, `suv`, `hatchback` (+blue/red), `pickup`, `oak_tree`, `pine_tree`, `person_standing`, `person_walking`, `mailbox`, `first_2015_trash_can`, `fire_hydrant`, `lamp_post`, `postbox`, `cardboard_box`, `construction_cone`, `playground`, `telephone_pole`, `stop_sign`, `asphalt_plane`, `ground_plane`. Meshes are mostly COLLADA `.dae` (convert to OBJ with trimesh + pycollada); `suv` is OBJ. About 120 MB for these. |
| `kevinzakka/mujoco_scanned_objects` | Google Scanned Objects, CC-BY 4.0 (check the repo LICENSE) | 1,030 MuJoCo-ready real scans: shoes, toys, planters (Ecoforms), backpacks, bins. Good for porch and walkway clutter. |
| `itz019/tls-textures` | CC0 (ambientCG) | `sidewalk_concrete`, `street_asphalt` (+wet), `wall_brick`, `wall_plaster_dirty`, `metal_rusty_paint`; color, normal and roughness maps |
| `nfranchetti-svg/abitaprima-assets` | CC0 (Poly Haven, 1K) | `leafy_grass`, `asphalt_02`, `concrete_floor_02`, `pavement_02`, `cobblestone_floor_08`, `stone_tiles_02`, `wood_planks`, `painted_plaster_wall`, `white_plaster_02` |

The cloud container's network blocked polyhaven.com, ambientcg.com, overpass-api.de (OpenStreetMap) and
huggingface.co. From a local machine these may work. If so, use Poly Haven HDRI skies and models, ambientCG roofing,
siding and door textures, and OSM building footprints for real lot layouts. Still missing: roof shingles, wood or
vinyl siding, front doors, mulch.

**Compute on an M4 Mac (to confirm locally).** MuJoCo C runs natively on Apple Silicon. Use one simulation process
per performance core. PyTorch MPS should help the vision CNN; small MLP policies are often faster on CPU.
MJX and MuJoCo Warp are built for CUDA/TPU (jax-metal is experimental), so check before relying on them. The
practical speedups on a Mac are multiprocess vectorized MuJoCo, teacher-student distillation and a fast kinematic
navigation sim.

## Planned architecture (not built)

1. **Carrier (rule-based).** A deck on the Go2 trunk with rubber side clamps on slide joints that close until
   contact force reaches a threshold, so they fit any box width. The deck hinges at the rear and has a low-friction
   surface. To drop, the robot stops, a scripted PD posture lowers the rear, the clamps open, and the deck tilts so
   the box slides off behind the robot onto the doormat. The robot then stands back up, already facing the curb.
2. **Locomotion policy (RL, PPO).** Proprioception plus a short history goes in; joint-position targets for a
   PD controller (Kp about 20–25, Kd about 0.5) come out, tracking (vx, vy, yaw rate) commands.
   - Terrain curriculum: flat, 0–15% driveway slopes, curbs up/down 10–18 cm, stairs up/down with risers
     10–19.7 cm and treads 25–35 cm.
   - Randomized: payload 0 to about 5 kg with COM offset and box size, friction, motor strength, pushes.
3. **Navigation policy (visual-to-action).** Camera RGB (about 64×96) plus mission phase, odometry and the home
   vector go in; velocity commands and an "arrived" flag come out.
   - Teacher: A* on the ground-truth cost map (walkways preferred; obstacles, beds and cars forbidden) with pure
     pursuit.
   - Student: a CNN trained by DAgger in a fast kinematic sim that renders the same scenes, optionally fine-tuned
     with PPO.
4. **Mission manager (rule-based state machine).** CURB_START (store home pose), then SEEK_DOOR, APPROACH,
   TURN, DROP, VERIFY, RETURN (retrace the recorded outbound path with obstacle avoidance), DOCK at the curb pose.
   A safety layer covers tilt limits, fall recovery, yielding to people, speed caps on stairs, clamp-slip stop and
   timeouts.
5. **Procedural neighborhoods.** Lot width 15–25 m and setback 6–12 m. Variable driveway, walkway shape, porch
   with 0–5 steps, plus fences, hedges, cars, bins, mailboxes, clutter, people. Each scene ships with the door pose,
   curb start pose and a cost map for the teacher. Randomize lighting, textures and camera.
6. **Evaluation.** Over held-out neighborhoods, measure:
   - delivery success (box in the door zone, upright, peak g under a limit)
   - return error to the curb pose
   - time, path length, energy, falls, collisions

**Open decision: Go2 or B2.** Go2 is cheap and common. But code-maximum porch risers (7.75 in, 19.7 cm, see
`docs/02-regulations.md`) are a large fraction of its leg length, and large parcels would sit high on a 0.7 m
body. B2 handles taller steps and heavier boxes. The plan is to make the robot a config option: train Go2 first,
keep B2 for large or heavy parcels.

## Proposed layout

```
lastmile/robot/      Go2/B2 + carrier + package MJCF builder
lastmile/world/      textures, neighborhood generator, locomotion terrains
lastmile/loco/       env, multiprocess vec env, PPO, train
lastmile/nav/        expert planner, fast kinematic sim, CNN policy, DAgger
lastmile/mission/    carrier control, state machine, safety, full-physics mission runner
lastmile/eval/       benchmark over held-out neighborhoods
tools/fetch_assets.py  clones unitree_mujoco and the asset repos into third_party/ (gitignored); writes a license manifest
```

## Local setup (macOS)

```bash
python3 -m pip install mujoco torch numpy scipy trimesh pycollada pillow imageio imageio-ffmpeg
```

```bash
git clone --depth 1 https://github.com/unitreerobotics/unitree_mujoco.git third_party/unitree_mujoco
```

Next steps, in order:
1. Write `tools/fetch_assets.py`.
2. Build the Go2 + carrier MJCF and check standing, clamping and the drop.
3. Build the locomotion env and PPO; benchmark steps/s on the M4; start training.
4. Build the neighborhood generator and the teacher planner.
5. Collect DAgger data and train the vision student.
6. Integrate the mission and run the evaluation.
