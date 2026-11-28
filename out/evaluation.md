# Last-100-ft robot: independent evaluation

28 Nov 2026 · MuJoCo sweep (3 designs × 7 scenarios) plus 6 targeted runs · tooling in `eval/`

> **Note added after this report (main session, 28 Nov):** the evaluator found that the test parcel weighed 6.49 kg instead of 4 kg. That bug is fixed in `sim/robots.py`. With the 4 kg parcel, single runs flipped several pass/fail results, so the sweep was re-run as 6 randomized runs per cell (parcel 2-7 kg, start pose +-15 cm / +-9 deg, grip +-10%). See `montecarlo_table.md`. Totals: tracker 20/42, tri-star 21/42, rocker 5/42. The tracker is the most reliable on ordinary 6-7 in steps and curbs but failed every code-limit, 8.5 in and wet run; the tri-star climbs steeper and wet steps sometimes but tips over. The sweep table in section 1 and the targeted runs below used the 6.49 kg parcel. The recommendations still stand.

## Bottom line

- **Build the tracker (A) first**, with one sim-backed change: on the stairs the flippers **press down** onto the treads ahead instead of folding flat. That fixed the code-max (7.75 in) stall, kept the 7 in baseline passing, and stopped the back-flip on 8.5 in steps.
- **The tri-star (B) climbed every step height**, but it is the hardest to build and failed the curb and wet steps. Keep it as plan B.
- **The rocker (C) only climbs 6 in risers.** Drop it unless the porch survey finds mostly low steps.
- **Nothing passed wet steps.** For tracks this is physics, not only a sim artifact: a smooth belt on nosings needs friction of at least the tangent of the stair angle (0.64–0.85). Real tracks need grousers (moulded lugs).
- **Use the sim to compare geometries, not to predict reliability:** one deterministic run per cell, perfect perception, and the belt is a chain of separately driven rollers.

## 1. Sweep (stock designs)

| Scenario | A Tracker | B Tri-star | C Rocker |
|---|---|---|---|
| baseline 7/11 in, curb cut, dry | ✅ 51.6 s, 3.7 g | ✅ 52.2 s, 3.8 g | ❌ stuck at first riser |
| low_steps 6/12 in | ✅ 44.6 s, 3.0 g | ✅ 49.6 s, 2.4 g | ✅ 57.0 s, 1.9 g |
| code_max 7.75/10 in | ❌ stuck | ✅ 50.5 s, 3.2 g | ❌ stuck |
| tall_old 8.5/10 in | ❌ **flipped over backwards** | ✅ 52.1 s, 2.8 g | ❌ stuck |
| no_curb_cut (6 in curb) | ✅ 46.2 s, 3.0 g | ❌ stuck; parcel thrown out after a 7.4 g jolt | ❌ stuck at steps (8.1 g at curb) |
| wet (μ 0.6) | ❌ stuck at first riser | ❌ **slid sideways off the 4 ft steps, rolled** | ❌ stuck |
| heave 1.5 in lip | ✅ 46.7 s, 3.0 g | ✅ 50.2 s, 2.7 g | ❌ stuck at steps |
| **Pass count** | **4/7** | **5/7** | **1/7** |

g = parcel peak, smoothed over 40 ms. Full data: `sweep_results.json`, `sweep_table.md`.

## 2. Targeted runs (6)

| # | Run | Result | Meaning |
|---|---|---|---|
| E1 | Tracker, 7.75 in, with log and still | Stuck at 38.5° pitch | Flippers in the air; load on one roller at the first nose |
| E2 | + flippers tipped **up** 0.3 rad on stairs | Stuck, identical | My first hypothesis was wrong |
| E3 | + flippers pressed **down** 0.3 rad on stairs | ✅ 58.3 s, max pitch 46° | Fix works, but marginal: it sat 7 s on one nose (the stuck timeout is 10 s) |
| E4 | Same controller, 7 in baseline | ✅ 45.9 s (stock: 51.6 s) | No regression |
| E5 | Same controller, 8.5 in | Stuck, max pitch 48° | Safe stall instead of a back-flip, but still can't climb |
| E6 | Descent from the porch, 7 in, empty bay | ✅ 7.5 s | Can get back down, but nose-dives at the edge: pitch went from −14° to −44° in 0.25 s, about 2.8 g body jolt (proxy) |

Not re-run with the new controller: low_steps, no_curb_cut, heave and wet.

## 3. Scorecard

| | A Tracker | B Tri-star | C Rocker |
|---|---|---|---|
| Reliability (sim) | 4/7 stock; code-max fixed (marginal) | 5/7; best on tall steps | 1/7 |
| Speed (16 m course) | 45–58 s | 50–52 s | 57 s |
| Parcel g in passes | 3.0–3.7 | 2.4–3.8 (7.4 at curb) | 1.9 (8.1 at curb) |
| Parcel lands flat* | 5 of 7 drops | 1 of 5 (others on end/side) | 1 of 1 |
| Max pitch in passes / static tip-back angle | 37–46° / 66° | 30–45° / 69° (shifts as clusters turn) | 29° / 58° |
| Side-tip angle | 56° | 50° | 44° |
| Drive actuators | 2 drive + 1 flipper shaft | 4 cluster drives + wheel drives (or custom planetary gearing) | 6 hub motors |
| Off-the-shelf parts | Rubber track undercarriage kit; wheelchair gearmotors (built-in fail-safe brakes); dual BLDC/brushed controller | No powered cluster exists at this size; machined spiders | E-scooter hub motors; simplest |
| v0 BOM class (rough) | $2.5–6k | $6–12k + machining | $1.5–4k |
| Mechanical energy, curb to door | 2.7–3.9 Wh | 2.0–2.3 Wh | ~1.9 Wh |
| Trust in sim | Low–medium on stairs | Medium geometry, low actuators | Medium |

\*Inferred from the parcel's final height. The scorer counts a parcel on its end, or leaning on the robot, as delivered (±12 cm tolerance).

All three robots weigh about 37–38 kg, plus the parcel. Passing climbs left only 20–30° of static tip-back margin; the stock tracker on 8.5 in steps used all of it.

## 4. How far to trust the sim

**All designs**
- **Perfect perception:** terrain from vertical ray casts 4 m up, ground-truth pose, pre-mapped path; no noise, latency, glare or misdetection.
- **One deterministic run per cell:** small changes move times by 5 s, so a pass near a limit could flip. Needs ≥20 randomized runs per cell.
- **Idealised steps:** square nosings, no overhang, rails, leaves or loose mats.
- **Model bugs and shortcuts.** I did not edit the sim files; these are flagged for you:
  - **Parcel mass:** the parcel weighs **6.49 kg, not 4 kg**. The tape-stripe geom in `package_xml` has no `mass="0"`, so it gets default density (+2.49 kg).
  - **Lid:** visual only (`contype=0`), so nothing holds the parcel in. A latched lid would have stopped the curb-run ejections; the 7–8 g jolts are real.
  - **Self-collision:** robot parts never collide, so the levelling tray can swing through the chassis. A real tray needs clearance, raising the centre of mass.
- **Ideal torque-capped servos;** energy is mechanical only (expect roughly 2–3× as electrical, my estimate).
- **Not modelled:** return to the vehicle, loading, people, pets, cars.

**Per design**
- **Tracker:**
  - **Model:** 18 rollers per side, each with its own 25 N·m motor (44 driven wheels), no grousers.
  - **Stalls:** load sat on one roller at a nose and contacts chattered (one snapshot carried only 148 N of 370 N), so stair results could be wrong either way.
  - **Why wet is still real:**

    | Stairs (riser/tread) | Friction needed |
    |---|---|
    | 7/11 in | 0.64 |
    | 7.75/10 in | 0.78 |
    | 8.5/10 in | 0.85 |

    Wet rubber on concrete is roughly 0.5–0.7 (my estimate).
- **Tri-star:** credible cluster kinematics, idealised 150 N·m actuators. Wheels lock while clusters tumble, so it can't steer on the stairs; that is why it drifted off when wet.
- **Rocker:** climbs about 1.25 wheel radii (0.15 m, not 0.18 m), consistent with rocker-bogie experience.

## 5. Remaining obstacles → buildable ideas

| Obstacle | Idea 1 | Idea 2 |
|---|---|---|
| Steps taller than code | Flippers press down (sim-verified to 7.75 in); battery forward and low; 0.85–0.9 m tracks | Bottom-step drop with photo; opt-in aluminium step ramp |
| No curb cut | Vehicle stops only at mapped driveway aprons | Fold-out ramp; tracks with flippers climb a 6 in curb at 3 g |
| Wet steps | Grousers spaced to hook nosings; soft rubber | Rain mode: slower, abort on slip |
| Narrow steps, no rail | Side edge sensors; lateral-offset control on stairs | Back down if roll >15° |
| Door mats | Stop before the mat edge, flippers raised | Low slide-out (tray lip ≤15 cm), confirm with the camera |
| Screen/storm doors | Never block an outward-swinging door: drop on the hinge side | Customer marks the drop spot on an onboarding photo |
| Gates/fences | v1 serves open front yards only | Later: smart-latch partner |
| Pets | Dog detection → pause, retreat, remote operator | Guard sprocket/flipper pinch points; customer "dog out" flag |
| Kids | Top-mounted e-stop, locked lid, ≤1 m/s | Load sensor on the lid: someone climbing on it → stop |
| Car across the driveway | Wide arcs over the lawn (pivot turns tear turf) | Operator picks a route via the walkway from the sidewalk |
| Parcel too big | Size gate at loading | Open-top bay with a strap (v2) |
| Theft | GPS, alarm, camera, locked lid; leave right after the drop | Photo proof; tip into the customer's lockbox |
| Night | Lights visible at 500 ft (§552A) plus an IR illuminator | Daylight windows during the pilot |
| Austin heat | LFP pack, insulated white shell; charge below 45 °C | Ride in the vehicle's cooled bay; outdoor-rated stereo depth |
| Descending | Approach the edge at 0.1 m/s with the flippers forward-down as landing gear | Reverse down |
| Back into the vehicle | Ramp ≤15° + V-funnel dock with pogo-pin charging and latch | Two robots leapfrog so the vehicle needn't wait ~2 min per stop |

## 6. Recommendation and v0

**Build the tracker.** Fewest actuators, buyable parts, gentle on the curb, lands the parcel flat most often, and comes back down in the sim. Its failures are the most likely to be sim artifacts (roller chain) or fixable (grousers, flipper press-down). **Switch to the tri-star** only if v0 can't climb 7.75 in steps dry and wet with grousers.

**v0 bench prototype** (Feb–Apr, $3–6k): it answers the one question the sim can't, which is whether a real gripping track climbs and descends code-max steps.
- **Robot:**
  - Teleoperated over a hobby RC radio. No autonomy yet.
  - Rubber track kit driven by 2 wheelchair gearmotors with fail-safe brakes, which also covers §552A's braking requirement.
  - One worm-gear motor on a cross-shaft moves both flippers together.
  - Simple tilt tray; a 6.5 kg dummy parcel carrying a phone or IMU logger.
  - Target weight ≤30 kg.
- **Test rig:** a plywood staircase with adjustable risers (6–8.5 in), treads (10–12 in) and nosing overhang (0–1 in), plus swappable surfaces (broom-finish pavers, painted, sprayed wet). Use a safety rope during stair tests.
- **Go/no-go:**
  - 7.75/10 in dry: ≥48/50 climbs.
  - Wet with grousers: ≥45/50.
  - Descent: 50/50, with nose-down under 50°.
  - No tip events; parcel under 5 g.

## 7. Roadmap (Dec 2026 – Nov 2027, about $15–35k total)

| When | Milestone | Budget | What you learn | Go/no-go |
|---|---|---|---|---|
| Dec–Jan | **Sim v2**: fix parcel mass and lid; belt-with-grousers model, 20-seed Monte Carlo, descent and return, noisy depth camera | ~$0 | Which failures are artifacts | Tracker ≥90% dry on code steps |
| Jan–Feb | **Porch survey**: 60–100 Austin homes, with permission (risers, nosings, rails, mats, storm doors, curb cuts, gates) | <$300 | The real envelope | ≥70% of homes inside it |
| Feb–Apr | **v0 bench prototype** and stair rig | $3–6k | Real traction, tip margin, motor current | v0 criteria in §6 |
| May–Jul | **v1 autonomy**: depth camera + IMU + odometry, step/door/mat detection, LTE teleop, latched lid; test on the mock porch plus 3 friendly porches | +$3–6k | Intervention rate | 20 consecutive autonomous round trips, ≤1 intervention per 10 |
| Aug–Sep | **Vehicle integration and safety case**: ramp and dock on a rented van, guards, e-stop, §552A lights and marker, $100k insurance quote, legal review, LLC or university umbrella | $3–8k | Dwell time per stop | 30 curb-to-door-to-van cycles, each ≤3 min |
| Oct–Nov | **Supervised pilot**: 10–20 volunteer households, 100–200 deliveries, with a walking spotter and a remote operator | $5–15k | Success rate, damage, homeowner trust | ≥95% success, ≤1 intervention per 10, zero injuries → approach partners |

Plan around the academic calendar; if the summer is busy, shift v1 later by a month.

## 8. Positioning vs RIVR/Amazon (honest version)

**Where things stand:**
- RIVR has a more capable wheel-legged robot and real Austin doorstep pilots (with Veho, from May 2025).
- Amazon now owns RIVR (March 2026).
- Amazon Scout's 2022 shutdown suggests the doorstep is where sidewalk-only robots fall short.
- Don't claim better capability, cost or speed until the pilot measures them.

**Credible angles:**
1. **Partner:** be the cheap, serviceable curb-to-door module for AV and courier fleets that would rather not depend on an Amazon-owned supplier.
2. **Component play:** dock and ramp, the tip-out cargo bay, and the porch-geometry dataset plus sim benchmark. The survey is useful to anyone in this space.
3. **Niche first:** single-storey homes with 0–3 low steps (verify how common these are with the survey).
