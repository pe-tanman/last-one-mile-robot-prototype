# 3. Design process: brainstorm, choices and what went wrong along the way

## Brainstorm: eight ways up the porch

Goal: simple, buildable from parts you can buy today, no learned walking controller for v0.

| Concept | How it gets up the steps | Parts and complexity | Verdict |
| --- | --- | --- | --- |
| A. Tracks + front flippers | Rubber tracks ride the step edges; flippers lift the nose onto the first step and pull it over the top lip | 2 track motors + 1 flipper motor; rubber track kits exist | Modeled (`tracker`) |
| B. Tri-Star clusters | Each corner has 3 wheels on a rotating hub; wheels roll on flat ground, the hub tumbles from step to step | 4 hub motors + wheel drive (geared, or 4 more motors); used on stair-climbing hand trucks and wheelchairs | Modeled (`tristar`) |
| C. Rocker-bogie, big wheels | Rear wheels push the front wheels up each riser; passive links keep six wheels down | 6 e-scooter hub motors, no stair logic | Modeled (`rocker`) |
| D. Wheel-on-leg quadruped | Walks the steps, rolls on flat ground | 12 to 16 joints and a trained controller; best capability, hardest build | Not modeled; RIVR's approach |
| E. Lift-axle six-wheeler | Lifts one axle at a time onto the next step; body stays level | 6 hub motors + 3 linear lifts; needs step sensing | Strong v2 idea |
| F. Whegs (spoked wheels) | Three-spoke wheels hook the step edges | Cheapest; rough ride for parcels | Parcel ride too harsh |
| G. Porch-reach mast | Stops at the bottom step and lifts the parcel onto the porch | Avoids climbing; fails on long flights and deep porches | Add-on or fallback |
| H. Arm or drone from the vehicle | Skips the walk | Safety, rules and reach problems at houses | Out of scope |

Why A, B and C: each is a different answer to "how do wheels get up a step" (belt on edges, tumbling clusters,
pushing linkage), each can be built from commodity drive parts, and none needs a trained gait. D is the most capable but
is what RIVR (now Amazon) already builds.

## Shared cargo module

All three robots carry the same bay: a lidded tray on a pitch hinge that (1) stays level on the stairs and (2) tips
forward about 60 degrees at the door so the parcel slides out. One actuator does both jobs.

## Dev log: decisions and fixes, in order

1. **Simulator.** MuJoCo 4.0 (pip), headless rendering with EGL. Robots and the house lot are generated as MJCF
   from Python parameters so every dimension can be swept.
2. **Tracks as rollers.** MuJoCo has no conveyor belts, so each track is a row of rollers (first 10, then 14, then 18
   per side). Fewer rollers left 1.5 to 3 cm "valleys" between them that trapped step edges; 18 rollers got the
   valley under 1 cm. This is the biggest modeling shortcut (see 05-limitations.md).
3. **Motor control was unstable.** A Python speed loop at 100 Hz on very light wheels went unstable (wheels
   oscillated between -12 and +29 rad/s between control ticks). Fix: MuJoCo's built-in velocity and position
   actuators, integrated implicitly, with Python only setting targets.
4. **Steering.** Skid steering scrubs and lags, so the path follower uses a long look-ahead (0.8 m), turns in place
   when heading error exceeds 35 degrees, and adds yaw-rate feedback.
5. **Flipper timing (tracker).** Flippers that folded down as soon as the body pitched drove their tips into the riser.
   Final schedule: tip up (0.5 rad) until the body passes 20 degrees, fold flat on the flight, and at the crest
   (depth probe sees flat porch ahead) press down 0.65 rad on the porch to pull over the top lip. The evaluator later
   found that pressing the flippers down on the treads during the climb fixed a code-limit stall (see 04).
6. **Self-leveling bay moved the center of mass backward.** The first bay hinged at its front edge; leveling it on a
   33 degree flight swung the parcel up and back, and the tracker balanced on the first step edge. Fix: pivot the bay
   about its middle on two posts, lower it, and move the battery forward. Lesson: on stairs, keep mass low and forward.
7. **Parcel blocked at the drop.** Tipping the bay slid the parcel onto the chassis top and against raised flippers.
   Fix: move the bay forward so its front edge overhangs the chassis nose, tip to about 60 degrees.
8. **Tri-Star flipped backward.** With a 0.52 m wheelbase the front clusters climbed two steps before the rear reached
   the first riser; the body reached about 65 degrees. Fixes: wheelbase 0.80 m, battery and bay forward, firmer
   cluster hold, and a pitch governor that pauses the front clusters past 30 degrees until the rear catches up.
9. **Rocker stalled on 7 in risers.** Rear wheel pinned against the first riser with the bogie swung up. Tried a
   bogie travel limit, 40 N·m hubs, 0.15 m wheels and a longer wheelbase: still stuck at 7 in, fine at 6 in. It climbs
   about 1.25 wheel radii, which matches rocker-bogie experience.
10. **Independent evaluation.** A separate agent re-ran everything, ran 6 targeted experiments, and wrote
    `out/evaluation.md`. It found the test parcel weighed 6.49 kg instead of 4 kg (a visual stripe had no `mass="0"`).
11. **Single runs were misleading.** After the parcel fix, one deterministic run per scenario flipped several pass/fail
    results. The sweep now runs repeated randomized trials (`python3 sim/sweep.py --seeds 6`), see 04.
