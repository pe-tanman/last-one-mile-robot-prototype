# Curb-to-door delivery robot: first prototype (simulation)

Three simple robot concepts carry a parcel from a self-driving delivery vehicle at the curb,
up the driveway and walkway of a suburban Texas single-family house, up the porch steps,
and drop it at the front door, in MuJoCo.

## Folders
- `sim/scene.py`   parametric house course (curb, driveway apron, sidewalk, 5% driveway, walkway with a heaved slab, porch steps, porch, door mat)
- `sim/robots.py`  the three robots as parametric MJCF: `tracker` (tracks + flippers), `tristar` (tumbling tri-star clusters), `rocker` (6-wheel rocker-bogie)
- `sim/course.py`  builds a model, runs the mission (path following, step handling, door drop), scores it, optional MP4
- `sim/sweep.py`   all designs x 7 scenarios (code-max steps, no curb cut, wet, heave...)
- `sim/export_models.py`  GLB/STL exports + 4-view render sheets
- `out/`  mission videos and storyboards (recorded with a 6.5 kg parcel before a weight bug was fixed), render sheets, GLB/STL models, `montecarlo_table.md` (126 randomized runs, current), `evaluation.md` (independent evaluator + 12-month roadmap)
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
