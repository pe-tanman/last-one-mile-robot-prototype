# 8. In-van loading system

**Headline:** a 4-axis ceiling gantry with a suction pad loads parcels from staging shelves into the docked robot's
cargo tray in about 21 s per parcel. A slide-out rear lift then puts the robot on the street in 19 s. With its two
safeguards (a second look at the parcel on the pad, and a weigh check that caps acceleration), it placed
1,293 of 1,320 simulated loads (98%) across 11 conditions and dropped none. The 27 misses were parcels it
correctly refused because they were too heavy for a deliberately weakened pad.

| Loading pose | Deployed pose |
| --- | --- |
| ![Loading](../out/blender/van_loader_loading.png) | ![Deployed](../out/blender/van_loader_deployed.png) |

## Layout

Generic high-roof cargo van, interior 3.30 x 1.75 x 1.90 m, cargo floor 0.55 m above the street.

| Part | What it does | Key numbers |
| --- | --- | --- |
| Staging shelves | Both walls, waist high, one tier, lips front and back. Parcels pre-sorted in delivery order, long side along the van | top 0.62 m above the floor, 3.2 m per side (about 8 to 10 parcels per side) |
| Ceiling gantry | X carriage on two roof rails, Y carriage, telescoping Z mast, wrist yaw, 140 x 140 mm suction pad | X 0.1 to 3.15 m, Y +-0.72 m, Z stroke 1.25 m, yaw +-180 deg, 400 N pad |
| Robot dock + slide-out lift | Robot stands on a 1.32 x 0.80 m platform in the rear doorway. Platform slides out 1.60 m, then lowers 0.53 m on two posts | the robot never walks inside the van |

The tray limits set the parcel envelope: up to 0.46 x 0.32 x 0.24 m and 7 kg (same tray on every robot design).

## Load cycle (one parcel)

1. Open the tray lid. Gantry travels at safe height: X first (along the shelf side), then Y over the parcel; the wrist turns to the parcel's yaw.
2. Lower, final 5 cm at 0.12 m/s until the pad touches; suction on.
3. **Weigh check:** lift 2 cm, estimate the mass from the Z motor (+-5%). If the pad force is less than 1.25 x the parcel's weight, put it back for the driver. Otherwise cap the gantry acceleration so the pad keeps that margin.
4. Lift to safe height. **Second look:** measure where the parcel actually sits on the pad (+-3 mm, +-0.5 deg) and correct the place position and wrist angle.
5. Travel along X (stays beside the open lid), then across in Y over the tray.
6. Lower square into the tray, release 1.5 cm above the tray floor, lift away.
7. Close the lid, slide the platform out, lower it, robot walks off. Coming back is the reverse.

Motion uses synchronized minimum-jerk moves (1.0 / 0.8 / 0.6 m/s, 3 m/s^2). Code: `sim/loader.py`.

## Experiments: 1,680 loads

20 random seeds x 6 parcels per condition. Parcels 0.15 to 0.46 m long, 0.3 to 7 kg, friction 0.35 to 0.6, random shelf slot and +-8 deg yaw.
Reproduce: `cd sim && python3 loader_sweep.py --seeds 20 --procs 4`. Raw data: `out/loader_results.json`, table `out/loader_table.md`.

| Condition | Placed | Dropped | Refused (safe) | Median cycle | Parcel peak g (median / max) |
| --- | --- | --- | --- | --- | --- |
| Baseline | 120/120 | 0 | 0 | 21.1 s | 0.16 / 1.09 |
| Van on an 8% hill with a 3% road crown | 120/120 | 0 | 0 | 21.1 s | 0.21 / 1.03 |
| Parcels up to 12 kg | 120/120 | 0 | 0 | 21.1 s | 0.21 / 1.08 |
| Suction 150 N (worn pad or porous box) | 120/120 | 0 | 0 | 21.1 s | 0.16 / 0.77 |
| Gantry 2x speed | 120/120 | 0 | 0 | 12.9 s | 0.47 / 1.04 |
| Gantry 4x speed | 120/120 | 0 | 0 | 9.3 s | 1.01 / 1.12 |
| Vision off by 2 cm / 4 deg | 120/120 | 0 | 0 | 21.1 s | 0.16 / 1.09 |
| Lopsided parcels (60% of mass at one end) | 120/120 | 0 | 0 | 21.0 s | 0.16 / 1.11 |
| Suction 120 N with parcels up to 12 kg | 93/120 | 0 | 27 | 20.4 s | 0.16 / 0.75 |
| Worst case: hill + vision error + lopsided + 2x speed | 120/120 | 0 | 0 | 12.8 s | 0.47 / 1.09 |
| Tracked robot (design A) docked instead | 120/120 | 0 | 0 | 23.7 s | 0.17 / 1.19 |

Placement error stayed at or under 1.0 cm in every condition with the safeguards on; every deploy lowered the robot
the full 0.53 m with under 0.5 deg of tilt.

### Safeguards on vs off

| Condition | Safeguards on | Safeguards off |
| --- | --- | --- |
| Vision off by 2 cm / 4 deg | 120/120, error 1.0 cm | 110/120, 1 drop, error 5.2 cm (parcels land on a tray wall and tilt) |
| Suction 120 N, parcels to 12 kg | 93/120, **0 drops**, 27 refused | 107/120, **13 drops** in transit |
| Worst case | 120/120 | 117/120, error 5.0 cm |

Refusing a parcel is the safe failure: it stays on the shelf for the driver. A drop inside a moving gantry is not.
The weigh check's margin trades refusals for risk: with the 120 N pad, a 1.1x margin placed 102/120, 1.25x placed 93,
1.5x 79 and 2.0x 58, all with zero drops, because capping acceleration to the weighed load is what prevents the drops.

## Design notes from building it

- **Hind-knee clearance.** The large quadruped's backward knees stick out behind its hips. With a 1.35 m slide-out they
  snagged the van floor edge as the platform lowered and tipped the robot 14 deg nose down. The slide-out is now 1.60 m.
- **Travel order.** The open lid stands up behind the tray, so the gantry moves along X beside the shelves first and
  only then across Y over the tray; it never sweeps a parcel through the lid.
- **4x speed is possible** (9 s cycles) but the parcel feels about 1 g; 2x (13 s, 0.5 g) is a better default once the
  hardware supports it.

## Limits

- Rigid boxes only. Poly mailers, soft bags and very small or crushed boxes are a problem for a top suction pad and
  were not simulated. A second end effector (fork or clamp) would be needed.
- Perfect contact detection on the pad and perfect knowledge of shelf geometry; vision error is modeled only as Gaussian
  pose noise. No van vibration while driving, no loading while the van moves.
- Shelf capacity of about 16 to 20 parcels per trip; a full route needs restocking from bulk storage or a second tier
  with a side-pick tool.
- The suction pad is a MuJoCo adhesion actuator; real vacuum pads lose force on porous cardboard and seams.
- Cycle time assumes one robot. Two robots sharing the dock would hide the 19 s deploy behind the next load.
