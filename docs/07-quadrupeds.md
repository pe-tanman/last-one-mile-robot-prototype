# 7. Quadruped concepts (D-S, D-M, D-L)

**Headline:** the large quadruped (D-L, 0.38 m thigh and shin) delivered in 17 of 21 randomized runs, including
3 of 3 on 7.75 in code-limit steps and 3 of 3 on 8.5 in out-of-code steps, where every wheeled and tracked
design scored 0 or 1 of 6. It is about twice as slow as the tracker (88 s vs 46 s). The medium size (6/21) and
small size (0/21) are not reliable with this controller.

![Lineup](../out/blender/robots_lineup.png)

## Designs

All three share the cargo tray, parcel and course used by designs A to C. The geometry is parametric
(`sim/quadruped.py`, `quad(...)`); the presets differ only in size:

| | D-S small | D-M medium | D-L large |
| --- | --- | --- | --- |
| Thigh = shin length | 0.22 m | 0.30 m | 0.38 m |
| Hip spacing (length x width) | 0.50 x 0.26 m | 0.66 x 0.30 m | 0.80 x 0.34 m |
| Standing size L x W x H (incl. cargo bay) | 0.80 x 0.38 x 0.79 m | 1.02 x 0.39 x 0.90 m | 1.22 x 0.43 x 1.02 m |
| Mass with 4 kg parcel | 27 kg | 35 kg | 42 kg |
| Joint torque limit | 114 N m | 156 N m | 198 N m |

Each leg: hip abduction, hip pitch and knee (knee bends backward), position-controlled joints, rubber ball foot.
Models: `out/models/quad_*.glb|stl`, sheets `out/quad_*_sheet.png`, Blender scene `out/blender/robots_lineup.blend`.

## Controller (what it took to make it walk)

Statically stable 4-beat gaits, no learned policy:

- **Crawl** on steps, curbs and turns (2.2 s cycle, one leg at a time) and a faster **walk** with the same footfall
  order on straight, flat ground (1.5 s cycle). A diagonal trot was tried and tipped over within seconds on every
  setting; it would need real dynamic balance control (left as `gait="trot"`).
- **Sideways sway** over the 3-foot support triangle, sinusoidal so peak lateral acceleration stays near 1 m/s².
  A fast sway (several m/s²) pushed the effective support point outside the 15 cm half-stance and was the first
  cause of tipping.
- **Footholds** from terrain ray casts (same perfect depth sensing as A to C), shifted away from step noses and
  sideways edges; rays start just above the robot so porch roofs and door frames are ignored.
- **Body pose** from the terrain slope under the body (follows the 33 deg stair angle), plus a belly-clearance
  constraint so the chassis clears every step nose, plus a small forward lean on slopes (the cargo bay puts the
  center of mass high).
- **Body follows the feet**: the body may lead the foot centroid by at most 6 cm. Without this the body ran ahead
  of footholds that edge-avoidance had pushed back, the legs straightened, and the robot fell off the stairs.
- Roll, pitch and heading feedback on the commanded body pose.

## Results: 63 randomized runs

Same randomization as the main study (parcel 2 to 7 kg, start +-15 cm and +-9 deg, grip +-10%), 3 runs per cell,
160 s limit. Reproduce: `cd sim && python3 sweep.py --designs quad_s,quad_m,quad_l --seeds 3 --procs 4 --tmax 160`.
Raw data: `eval/quadruped_mc/`.

| Scenario | D-S | D-M | D-L | best of A to C (6 runs) |
| --- | --- | --- | --- | --- |
| Baseline 7 x 11 in | 0/3 | 1/3 | **3/3** | Tracker 5/6 |
| Low steps 6 x 12 in | 0/3 | 1/3 | **3/3** | Tracker 6/6 |
| Code limit 7.75 x 10 in | 0/3 | 1/3 | **3/3** | Tri-Star 3/6 |
| Older steps 8.5 x 10 in | 0/3 | 0/3 | **3/3** | Tri-Star 1/6 |
| No curb cut (6 in curb) | 0/3 | 1/3 | 0/3 | Tracker 5/6 |
| Wet (friction 0.6) | 0/3 | 0/3 | **2/3** | Tri-Star 3/6 |
| Heaved slab 1.5 in | 0/3 | 2/3 | **3/3** | Tracker 4/6, Tri-Star 4/6 |
| **Total** | **0/21** | **6/21** | **17/21 (81%)** | Tracker 20/42 (48%) |

Successful runs, medians:

| | D-M | D-L | Tracker (for reference) |
| --- | --- | --- | --- |
| Time curb to door | 106 s | 88 s | 46 s |
| Max body pitch | 32 deg | 29 deg | 42 deg |
| Parcel peak shock | 3.0 g | 2.1 g | 3.2 g |
| Motor mechanical energy | 3.2 Wh | 3.2 Wh | 2.8 Wh |

### Where they failed

- **D-L** (4 failures): all tip-overs on flat ground right after the 90 deg left turn onto the walkway
  (8.4 to 9.5 m), including all 3 no-curb-cut runs. Not a stair problem; the turn while crawling is the weak spot.
- **D-M** (15 failures, all tip-overs): 3 at the same turn, the rest at the steps (14.2 m, bottom) or the top step
  and porch (15.1 to 15.8 m).
- **D-S** (21 failures): every run reached the steps (14 to 14.9 m) and then tipped, got stuck, or lost the parcel.
  0.44 m of total leg is too short for 7 in steps with this gait and a cargo bay on top.

Every quadruped failure is a tip-over. Unlike the tracker, which stalls safely, a falling 35 to 42 kg legged robot is
the dangerous failure near people.

## Takeaways

1. Leg length is the deciding parameter: in these runs, success went from 0% to 29% to 81% as leg length grew from 0.22 to 0.30 to 0.38 m.
   Step height barely mattered for D-L (6 to 8.5 in all 3/3), which no wheeled design could do.
2. The cost is speed (about 2x slower, crawl gait) and the failure mode (tips, not stalls).
3. The weak spot is turning, not stairs: next fix is a proper turn-in-place crawl and wider stance.

## Limits specific to this study

- Hand-built kinematic gait controller; real quadrupeds use model-predictive or learned controllers that walk
  faster (Spot-class robots trot at 1.5 m/s) and recover from slips. These results are a lower bound on legged
  performance with simple control, not a ceiling.
- Only 3 runs per cell (vs 6 for A to C); position-controlled joints with ideal torque, no motor heating or battery model.
- Perfect state estimation and terrain sensing, like the other designs.
