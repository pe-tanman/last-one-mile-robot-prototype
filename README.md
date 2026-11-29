# Curb-to-door delivery robot: first prototype (simulation)

A small robot that rides with a delivery vehicle and carries a parcel the last stretch: from the curb, up the
driveway and walkway of a suburban Texas single-family house, up the porch steps, to the front door.
This repo holds the MuJoCo simulation, three robot concepts, the experiments, and the reasoning behind them.

**Result so far:** build the tracked robot with front flippers first. In 126 randomized simulated deliveries it made
16 of 18 runs on ordinary 6 to 7 in steps and curbs, and when it failed it stalled instead of falling. No design is
reliable yet on code-limit (7.75 in) or wet steps.

## Docs

1. [Environment and obstacles](docs/01-environment-and-obstacles.md): the delivery path, obstacles, design requirements
2. [Regulations and codes](docs/02-regulations.md): Texas personal delivery device law, residential stair code
3. [Design process](docs/03-design-process.md): brainstorm of 8 concepts, why 3 were modeled, dev log of decisions and fixes
4. [Experiment results](docs/04-experiment-results.md): 126 randomized runs, failure modes, evaluator's experiments
5. [Limitations](docs/05-limitations.md): what the sim gets wrong and what it leaves out
6. [Roadmap and competition](docs/06-roadmap-and-competition.md): recommendation, v0 prototype, 12-month plan, RIVR/Amazon
7. [Independent evaluation](out/evaluation.md): the separate evaluator's full report
8. [Quadruped concepts](docs/07-quadrupeds.md): three leg sizes, gait controller, 63 randomized runs
9. [In-van loading system](docs/08-van-loader.md): shelves, ceiling gantry with suction pad, slide-out lift; 1,680 simulated loads
10. [Go2 Courier](docs/09-go2-courier.md): Unitree Go2 + belt-floor cargo module (detailed 3D model), lay-down drop-off, conveyor-fed van with shuttle and lift

## Folders
- `sim/scene.py`   parametric house course (curb, driveway apron, sidewalk, 5% driveway, walkway with a heaved slab, porch steps, porch, door mat)
- `sim/robots.py`  the three robots as parametric MJCF: `tracker` (tracks + flippers), `tristar` (tumbling tri-star clusters), `rocker` (6-wheel rocker-bogie)
- `sim/quadruped.py`  four-legged robots `quad_s` / `quad_m` / `quad_l` + crawl/walk foothold controller
- `sim/loader.py`  in-van loading system (gantry + suction + slide-out lift), `loader_sweep.py` Monte Carlo, `export_loader.py` 3D models, `blender_loader.py` renders
- `sim/go2_courier.py`  Go2 Courier on Unitree's official model (`fetch_go2.py`), drop-off sim; `van_conveyor.py` conveyor + shuttle + lift; `blender_go2_courier.py` detailed 3D model and renders
- `sim/blender_showcase.py`  Blender lineup of all robots (`pip install bpy`), writes `out/blender/`
- `sim/course.py`  builds a model, runs the mission (path following, step handling, door drop), scores it, optional MP4
- `sim/sweep.py`   all designs x 7 scenarios (code-max steps, no curb cut, wet, heave...)
- `sim/export_models.py`  GLB/STL exports + 4-view render sheets
- `out/`  storyboards from the mission videos (videos are not in git; recorded with a 6.5 kg parcel before a weight bug was fixed), render sheets, GLB/STL models, `montecarlo_table.md` (126 randomized runs, current), `evaluation.md` (independent evaluator + 12-month roadmap)
- `eval/` the evaluator's own experiment script and results

## Run
```
python3 -m pip install mujoco numpy imageio imageio-ffmpeg pillow trimesh scipy
cd sim
MUJOCO_GL=egl python3 course.py tristar --video ../out/tristar.mp4      # one mission with video
python3 course.py tracker --riser 0.197 --tread 0.254                   # code-max steps
python3 course.py rocker --robot '{"wheel_r":0.15}'                     # change a design parameter
python3 sweep.py --seeds 6 --procs 4                                     # 6 randomized runs per design x scenario
python3 export_models.py                                                 # STL/GLB + render sheets
```
On a laptop with a screen you can drop `MUJOCO_GL=egl`; `python3 -m mujoco.viewer` can open any model XML you save from `course.build()`.

## Honest limits
- Tracks are approximated by 18 rollers per side, not a belt; flipper and tri-star logic use perfect "depth sensor" ray casts.
- No sensor noise, people, pets, gates, storm doors or clutter; idealized concrete steps; no descent back to the vehicle yet.
- Motor torques are per wheel caps, not sized to real motors yet; masses are rough (about 40 kg robot).
