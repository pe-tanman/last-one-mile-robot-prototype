# 9. Go2 Courier: Unitree Go2 Air + belt-floor cargo module, and the conveyor-fed van

**Headline:** a Go2 Air carrying a 2 kg belt-floor cargo module lays parcels on the doormat in
**199 of 200** randomized simulated drop-offs (the 200th landed flat 5 cm past the mat; 70% the right way up, the rest
are tall, short boxes that land on their end). The rebuilt van (sequenced roller lanes, shuttle car, powered dock leveler, robot lift) loads the robot
in about **10 s of dock time**, with **91% of loads placed** on flat ground. Every miss was caught as a jam: the gate stays
open and the parcel stays in the system. The open problem is the slope-to-flat transition at the robot's gate.

| | |
| --- | --- |
| ![Hero](../out/go2/go2_courier_hero.png) | ![Exploded](../out/go2/go2_courier_exploded.png) |
| ![Loading](../out/go2/go2_courier_loading.png) | ![Drop-off](../out/go2/go2_courier_dropoff.png) |

![Van conveyor](../out/go2/van_conveyor.png)

## The robot

Base: **Unitree Go2 Air**, simulated with Unitree's official MuJoCo model
([unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), BSD-3; fetched by
`sim/fetch_go2.py`, not committed). Its 12 torque motors are driven by a software PD loop
(Kp 60, Kd 5, the gains in Unitree's Go2 stand example), exactly what the low-level `LowCmd` interface does, so the same
loop can run through `unitree_sdk2py_bridge` or on a real Go2 EDU.

Go2 Air figures used: 70 x 31 x 40 cm, about 15 kg, payload about 7 kg, 8,000 mAh battery at about 28.8 V, 2.5 m/s
(retailer listings; check against Unitree's spec sheet).

### Cargo module (2.0 kg; `sim/go2_courier.py` MOD)

| Part | Detail |
| --- | --- |
| Mount | 3 mm aluminium clamp plate on the Go2 back, four M5 standoffs; bay floor 85 mm above the trunk center (clears the hip motors at full abduction) |
| Frame | 20 x 20 T-slot aluminium, 0.44 x 0.30 x 0.235 m outer, smoke polycarbonate side windows |
| Bay | 0.38 x 0.27 x 0.19 m; parcels up to **0.36 x 0.24 x 0.18 m, 4.5 kg** (module + parcel 6.5 kg, under the Go2 Air's ~7 kg) |
| Belt floor | PU belt on a 24 V motorized drum (rear) and idler (front); runs inward to load, outward to deliver |
| Rear gate | aluminium with a UHMW slide face, side rails, 3 powered rollers, smart servo; closed while walking, tilted up 22 deg as a gravity bridge at the van, down 20 deg as a slide at the door |
| Ramp extension | telescoping, 0.17 m, rubber tip; extends the slide toward the ground |
| Clamshell hatch | rear 0.15 m of the roof lifts (linear actuator) so tall parcels clear the opening while loading and unloading |
| Front | EPDM bump stop with a ToF presence sensor; the gate only shuts on a parcel the ToF sees at the stop |
| Electronics | MCU board, belt/gate drivers, DC-DC 28.8 to 24 V, harness to the Go2's rear expansion port; LED status bars |

Width limit: the ramp passes **between the hind legs**, so parcels wider than 0.24 m cannot use the rear drop-off.

### Drop-off at the door ("lay-down")

1. Crouch (trunk 0.17 m, 6 deg nose up), hatch up, gate down to 20 deg, ramp out.
2. Belt out at 0.12 m/s.
3. When the parcel reaches the ramp tip, walk forward 0.45 m while the belt keeps running, so the parcel is laid on the ground behind the robot.
4. Ramp in, gate shut, stand up.

How the design got there (40 random parcels per setting):

| Version | Delivered | Why it failed |
| --- | --- | --- |
| Gate as a slide, parcel drops off its end | 15 to 18 / 40 | tall parcels jam on the roof edge; short tall ones somersault |
| + clamshell hatch + ramp to the ground | 13 to 16 / 40 | steep ramp: long parcels end up leaning on it, standing on end |
| + walk forward while feeding (lay-down) | 24 to 26 / 40 | ramp friction (MuJoCo was using cardboard's mu on the ramp) |
| + UHMW ramp face (mu 0.2) | **39 / 40** | one parcel 25 cm wide jammed between the ramp rails: width limit set to 24 cm |
| Final (with powered gate rollers), 200 randomized parcels | **199 / 200** on the mat (`out/go2/dropoff_results.json`) | one parcel landed flat 5 cm past the mat edge |

Crouch depth and nose-up pitch made no difference; slide angle 20 to 25 deg was best. **Right way up:** 140 of 200 (70%).
Every "on its end" landing is a box taller than about half its length. Landing shock is 3.7 g median, 4.3 g max
(similar to a 15 to 20 cm drop for a cardboard box). Joint torque peaks at 75 to 82% of the Go2's limits in the crouch with a
4.5 kg parcel.

The forward walk is applied kinematically in simulation (trunk pulled forward through a weld, legs held in the crouch
pose). On the robot it is Unitree's own locomotion (sport mode `Move`), which is not part of `unitree_mujoco`.

## The van: conveyor + shuttle + lift (`sim/van_conveyor.py`)

Because the drop-off order is planned at the depot, the van needs no picking robot:

1. **Two motor-driven roller lanes** along the walls, loaded in delivery order (zone control holds the queue).
2. **Shuttle car** at the rear: a short roller section on a cross slide drives to the lane with the next parcel, takes it in line, then moves to the center.
3. **Powered dock leveler** (three rollers, lead-in funnel) folds down onto the robot's open gate; conveyor height is 11 cm above the robot's cargo floor and the gate tilts up 22 deg, so the last stretch is a gravity slide onto the robot's belt.
4. **Docking cradle** on the lift: the Go2 sits its trunk on two pads (charging contacts), which fixes the cargo floor height. Standing on its legs alone, it sagged under the parcel and the gate tilted; the cradle fixed that.
5. **Lift (VRC)** lowers the robot 0.53 m to the street. The robot stands 16 cm further out than the van floor edge because the Go2's backward hind knees otherwise snag it.

Results, 20 runs x 6 random parcels per scenario:

| Scenario | Placed | Jams caught | Robot waits at dock | Parcel peak g (median / max) |
| --- | --- | --- | --- | --- |
| Flat street | 109/120 | 10 | 9.9 s | 0.82 / 2.29 |
| Van on an 8% hill, 3% crown | 100/120 | 12 | 10.0 s | 1.09 / 2.78 |
| Slick parcels (mu 0.25 to 0.35) | 112/120 | 7 | 9.9 s | 0.83 / 3.04 |
| Heavy parcels (3.5 to 4.5 kg) | 106/120 | 14 | 9.9 s | 0.85 / 1.38 |

Placement in the bay within 7 cm; the lift puts the robot on the street with under 8 deg of tilt; robot joint load on the
cradle is 8 to 10% of the limit. The dock time assumes the next parcel is staged on the shuttle while the robot is out;
including lane indexing, a cycle is about 17 s.

### What did not work (kept for the record)

- **Cross-transfer table + pusher:** the parcel stalls when its front reaches the cross rollers, which cannot roll in the travel direction. Replaced by the shuttle car.
- **Passive leveler:** nothing drives a short parcel across 40 cm of passive bridge; the leveler is now powered.
- **Leveler wider than the gate rails:** it rested on the rails and left a 5.7 cm step; now it sits between them.

### Open problem

About 9% of loads still stall where the 22 deg gate slope meets the flat belt (mostly 3 to 4 kg parcels 0.21 to 0.30 m
long). The system detects every one and never shuts the gate on a parcel, but the fix is mechanical: make the gate a
short powered conveyor that is level with the belt while loading (raise the robot or the cradle instead of tilting the
gate), so there is no slope-to-flat corner.

## Important for buying hardware

Retailers list the Go2 **Air** as "no program": it does not expose the low-level SDK this design needs (custom crouch,
gate/belt timing, the lay-down walk). Plan on a **Go2 EDU** (or equivalent SDK access) for the prototype; the
simulation code already speaks the EDU's low-level interface.

## Reproduce

```
python3 -m pip install mujoco numpy imageio imageio-ffmpeg pillow bpy
cd sim
python3 fetch_go2.py                                  # Unitree's model into third_party/
python3 go2_courier.py dropoff --video ../out/videos/go2_dropoff.mp4
python3 go2_courier.py dropoff-sweep --seeds 200
python3 van_conveyor.py --n 6 --video ../out/videos/van_conveyor.mp4
python3 van_conveyor.py --sweep --seeds 20
python3 blender_go2_courier.py                         # renders + go2_courier.blend / .glb, van_conveyor.blend
```
