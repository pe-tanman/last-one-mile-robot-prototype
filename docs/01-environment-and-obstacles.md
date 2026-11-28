# 1. The environment: curb to door at a suburban Texas house

**Scope:** single-family houses first, not apartments (no elevators, corridors or long stairwells). Start in Texas, where
sidewalk delivery robots are already legal statewide (see [02-regulations.md](02-regulations.md)).

A typical delivery is a 15 to 25 m walk from the curb to the door, with one curb, two turns and two to four porch steps.
The porch steps are the hard part.

## The delivery path

Sizes are typical values (approximate unless a source is linked in 02-regulations.md). The right column is what the
simulated lot in `sim/scene.py` uses; every number there is a parameter.

| Segment | Typical house | What the robot must do | In the sim (`scene.DEFAULTS`) |
| --- | --- | --- | --- |
| Street and curb | 6 in (15 cm) curb; the vehicle stops at the curb | Leave the vehicle, use the driveway apron (curb cut) or climb the curb | 0.9 m apron ramp up 15 cm; `curb_cut=False` variant |
| Public sidewalk | 4 to 5 ft wide concrete slabs | Cross it and yield to people | 1.2 m slab |
| Driveway | 10 to 20 ft wide concrete, gentle grade | Climb the grade, avoid parked cars | 3 m at 5%, then flat |
| Front walkway | 3 to 4 ft wide, often branching off the driveway; slabs lift and crack on expansive clay soil | Two turns, narrow path, small lips | 1.0 m wide, two 90 degree turns, 2 cm heaved lip |
| Porch steps | 1 to 4 risers; code allows up to 7.75 in risers and down to 10 in treads; older homes vary | Climb a 30 to 38 degree flight with the parcel level | 3 risers, 7 in by 11 in |
| Porch and door | 5 to 8 ft deep porch, door mat, often a storm or screen door | Stop, set the parcel by the door, leave | 1.6 m porch with a mat |
| Conditions | Summer highs near 100 F (approx.), heavy rain, night deliveries | Sealed, cooled, lit | Dry and wet friction only |

## Obstacles

| Obstacle | Why it is hard | Modeled? |
| --- | --- | --- |
| Porch steps, 6 to 7 in risers | Body tilts about 30 to 33 degrees; can stall at the top lip or flip backward | Yes |
| Steps at the code limit, 7.75 in by 10 in | 38 degree flight, little tread to land on | Yes |
| Older steps, 8.5 in risers | Outside code, common on older houses | Yes |
| No curb cut | Must climb a 6 in curb straight out of the street | Yes |
| Wet steps and concrete | Grip drops to about 0.6 | Yes (friction only) |
| Heaved slab lips, 1.5 in | Expansive clay lifts slabs; small wheels catch | Yes |
| Narrow walkway with turns | Skid steering scrubs and slips | Yes |
| Door mat, threshold | Bump exactly where the parcel lands | Mat only |
| Storm or screen doors | Outward-swinging door must not be blocked | No |
| Gates, fences, side yards | Need a hand or an open path | No |
| Pets, kids, pedestrians | Safety; Texas law requires yielding | No |
| Cars across the driveway, bins, hoses, toys | Path must change on the fly | No |
| Grass, gravel, mud | Soft or loose ground when the walkway is blocked | No |
| Night, rain, heat | Sensing, sealing, battery temperature | No |
| Going back down and into the vehicle | Descending forward can nose-dive; reloading needs a ramp or dock | Descent tested once (evaluator) |

## Design requirements that follow

These are starting targets, to revise after measuring real porches and parcels.

| Requirement | Target | Why |
| --- | --- | --- |
| Width | 0.6 m or less | Fits 3 ft walkways and 36 in gates with margin |
| Steps | 4 risers of 7.75 in by 10 in (38 degrees), stretch 8.5 in; up and back down | Code limit plus older houses |
| Curb | Climb a 6 in curb when there is no curb cut | Vehicle stops won't always line up with the driveway |
| Parcel | One box up to about 14 x 10 x 8 in and 20 lb (sim: 13 x 10 x 7 in, 4 kg) | Typical small e-commerce parcel (a pick, not data) |
| Speed | 1 to 1.5 m/s on flat, about 0.3 m/s on steps | Curb to door in about a minute; far under the 10 mph limit |
| Parcel handling | Within about 10 degrees of level; set down, not dropped | Fragile items; the sim's tip-out drops it about 0.3 m |
| Legal kit | Lights, brakes, ID marker, remote takeover | Texas ch. 552A |
| Weather | Sealed against rain; batteries kept cool | Austin weather |
| Simplicity | Few motors, off-the-shelf drive parts, no learned walking controller for v0 | A small team can build and fix it |
