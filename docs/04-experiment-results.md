# 4. Experiment results

**Headline:** build the tracked robot first. On ordinary 6 to 7 in steps and curbs it delivered in 16 of 18 randomized
runs, and when it failed it stalled rather than fell. No design is reliable yet on code-limit (7.75 in) or wet steps.

## Setup

- Course: `sim/scene.py` defaults (about 16 m of path, 3 porch steps 7 in by 11 in, curb cut, 2 cm heaved lip).
- Robots: `sim/robots.py` (all about 37 to 38 kg plus the parcel; 13 x 10 x 7 in parcel, 4 kg nominal).
- Mission: follow the path, handle steps, stop on the porch, open the lid, tip the bay, check the parcel lands on the porch.
- Success = parcel ends on the porch. Failures: `stuck` (no progress for 10 s), `tipped over` (roll over 55 or pitch over 65 degrees), `parcel not on porch`.

## Main result: 126 randomized runs (current)

6 runs per cell. Each run randomizes parcel mass (2 to 7 kg), start position (plus or minus 15 cm), heading
(plus or minus 9 degrees) and grip (plus or minus 10%). Reproduce: `cd sim && python3 sweep.py --seeds 6 --procs 4`.
Raw data: `out/montecarlo_results.json`; table: `out/montecarlo_table.md`.

| Scenario | A. Tracker | B. Tri-Star | C. Rocker |
| --- | --- | --- | --- |
| Baseline: 3 steps 7 in x 11 in, curb cut, dry | 5/6, 47 s | 4/6, 52 s | 0/6 |
| Low steps 6 in x 12 in | 6/6, 45 s | 4/6, 51 s | 3/6, 55 s |
| Code limit 7.75 in x 10 in | 0/6 | 3/6, 52 s | 0/6 |
| Older steps 8.5 in x 10 in | 0/6 | 1/6 | 0/6 |
| No curb cut (climb a 6 in curb) | 5/6, 46 s | 2/6, 50 s | 1/6 |
| Wet (friction 0.6) | 0/6 | 3/6, 47 s | 0/6 |
| Heaved slab 1.5 in | 4/6, 47 s | 4/6, 51 s | 1/6 |
| **Total** | **20/42** | **21/42** | **5/42** |

Times are medians of the successful runs (simulated seconds).

### How they failed (all failures happened at the porch steps)

| Robot | Stuck | Tipped over | Parcel not on porch |
| --- | --- | --- | --- |
| Tracker | 17 | 2 | 3 |
| Tri-Star | 3 | 12 | 6 |
| Rocker | 36 | 1 | 0 |

The tracker fails safe (it stops); the tri-star climbs steeper steps but tips over, which is the dangerous failure
near people.

### Other measurements (successful runs, medians)

| | Tracker | Tri-Star | Rocker |
| --- | --- | --- | --- |
| Time curb to door | 46 s | 51 s | 57 s |
| Parcel peak shock | 3.2 g (max 4.6) | 3.0 g (max 4.5) | 2.2 g |
| Max body pitch | 42 deg | 33 deg | 29 deg |
| Motor mechanical energy | 2.8 Wh | 2.1 Wh | 2.0 Wh |

Electrical energy will be roughly 2 to 3 times the mechanical figure (estimate).

## Earlier single-run sweep (superseded)

The first sweep ran one nominal run per cell with a parcel that was accidentally 6.49 kg. It gave tracker 4/7,
tri-star 5/7, rocker 1/7, but several of those results flipped once the parcel was fixed to 4 kg, which is why the
current table uses randomized repeats. Kept in `eval/sweep_results.json` and section 1 of `out/evaluation.md`.

## Evaluator's targeted runs (6.49 kg parcel)

| # | Run | Result | Meaning |
| --- | --- | --- | --- |
| E1 | Tracker, 7.75 in steps | Stuck at 40 deg pitch | Flippers in the air; load on one roller at a step edge |
| E2 | + flippers tipped up 0.3 rad on stairs | Stuck | Hypothesis wrong |
| E3 | + flippers pressed down 0.3 rad on stairs | Delivered, 58 s, max pitch 46 deg | Fix works but marginal (sat 7 s on one edge) |
| E4 | Same controller, 7 in baseline | Delivered, 46 s | No regression |
| E5 | Same controller, 8.5 in steps | Stuck, 48 deg | Safe stall instead of a back-flip |
| E6 | Descent from the porch, 7 in steps | Down in 7.5 s | Nose-dived at the edge: pitch -14 to -44 deg in 0.25 s |

Script: `eval/exp.py`; data: `eval/extra_runs.json`. The press-down flipper change is **not** yet in `sim/course.py`.

## Physics check: why tracks fail on wet steps

A smooth belt resting on step edges needs grip of at least the tangent of the flight angle (evaluator's analysis):

| Steps (riser / tread) | Flight angle | Grip needed |
| --- | --- | --- |
| 7 / 11 in | 32.5 deg | 0.64 |
| 7.75 / 10 in | 37.8 deg | 0.78 |
| 8.5 / 10 in | 40.4 deg | 0.85 |

Wet rubber on concrete is around 0.5 to 0.7 (estimate), so real tracks need lugs (grousers) that hook the step edges.

## Videos

`*_mission.mp4` (kept out of git; in the project folder) show one nominal run per robot, recorded before the parcel
fix (6.5 kg parcel): tracker and tri-star deliver, rocker stalls at the first step. `out/*_storyboard.png` are frames
from those videos.
