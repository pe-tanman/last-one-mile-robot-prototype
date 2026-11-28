# 6. Recommendation, 12-month roadmap and competition

From the independent evaluation (`out/evaluation.md`), with the corrected randomized results. Budgets are rough
estimates.

## Recommendation

| | A. Tracker | B. Tri-Star | C. Rocker |
| --- | --- | --- | --- |
| Verdict | Build first | Plan B | Drop unless porches turn out low |
| Motors | 2 drive + 1 flipper | 4 cluster drives + wheel drives | 6 hub motors |
| Parts you can buy | Rubber track kit, wheelchair gearmotors with fail-safe brakes | No powered cluster at this size; machined parts | E-scooter hub motors |
| First prototype parts | $2.5k to $6k | $6k to $12k plus machining | $1.5k to $4k |
| How it fails | Stalls | Tips over | Stalls |

Changes to make to the tracker: flippers press down on the treads during the climb, lugged (grouser) tracks, battery
low and forward, latched lid, soft-mounted bay.

## v0 bench prototype (Feb to Apr, $3k to $6k)

- Remote-controlled tracked base under 30 kg, no autonomy yet.
- Plywood staircase with adjustable risers (6 to 8.5 in), treads (10 to 12 in) and nosings; dry and wet surfaces; safety rope.
- Go/no-go: 48 of 50 dry climbs and 45 of 50 wet climbs on 7.75 in steps, 50 of 50 descents without nosing down past
  50 degrees, no tip-overs, parcel shocks under 5 g.

## 12-month roadmap (Dec 2026 to Nov 2027, about $15k to $35k total)

| When | Milestone | Budget | Go if |
| --- | --- | --- | --- |
| Dec to Jan | Sim v2: tracks with lugs, randomized runs, descent and return trip, noisy depth camera, latched lid | About $0 | Tracker delivers 90% of dry code-limit runs |
| Jan to Feb | Porch survey: measure 60 to 100 Austin homes with permission | Under $300 | At least 70% of homes fit the robot's limits |
| Feb to Apr | v0 bench prototype and stair rig | $3k to $6k | v0 criteria above |
| May to Jul | v1 autonomy: depth camera, IMU, step/door/mat detection, LTE remote takeover; 3 friendly porches | $3k to $6k more | 20 autonomous round trips in a row, at most 1 takeover per 10 |
| Aug to Sep | Vehicle ramp and dock on a rented van, safety case, Texas lights and ID marker, $100k insurance quote, legal review | $3k to $8k | 30 curb-to-door-to-van cycles, each under 3 minutes |
| Oct to Nov | Supervised pilot: 10 to 20 volunteer households, 100 to 200 deliveries, spotter and remote operator | $5k to $15k | 95% success, at most 1 takeover per 10, zero injuries |

## Ideas for obstacles the sim did not cover

| Obstacle | Buildable idea |
| --- | --- |
| Wet or steep steps | Lugs spaced to hook step edges, soft rubber, slow rain mode that backs off on slip |
| No curb cut | Vehicle stops at driveway aprons; carry a fold-out ramp |
| Going back down | Approach the edge at 0.1 m/s with flippers forward and down as landing gear, or reverse down |
| Back into the vehicle | Ramp under 15 degrees and a V-shaped dock with charging pins and a latch; two robots leapfrog |
| Storm and screen doors | Never block an outward-swinging door; customer marks the drop spot on a photo |
| Gates and fences | Serve open front yards only in v1 |
| Pets and kids | Detect dogs and pause or retreat; top-mounted stop button; locked lid; 1 m/s or slower; guard pinch points |
| Car across the driveway | Remote operator picks a route along the walkway; wide arcs, not pivot turns, on lawns |
| Theft | Locked lid, camera, GPS, photo proof of delivery, leave right after the drop |
| Night and heat | Lights visible at 500 ft plus infrared; LFP battery in an insulated white shell; ride in the vehicle's cooled bay |

## Competition

- RIVR (Swiss; a wheel-on-leg robot its CEO calls "a dog on roller skates") ran a supervised doorstep pilot with the
  courier Veho in Northwest Austin from May 2025:
  https://techcrunch.com/2025/05/27/veho-is-piloting-rivrs-dog-like-robots-for-last-100-yards-parcel-delivery-in-austin
- Amazon acquired RIVR (announced March 2026; terms not disclosed). The same article notes Amazon's six-wheel sidewalk
  robot Scout was shut down in 2022:
  https://www.therobotreport.com/amazon-acquires-robotic-doorstep-delivery-provider-rivr/

Honest angles for a small team (hypotheses to test with fleet conversations, not findings):

1. Partner: a cheap, serviceable curb-to-door module for AV and courier fleets that would rather not depend on an
   Amazon-owned supplier.
2. Components: the vehicle dock and ramp, the tip-out cargo bay, and an Austin porch-geometry dataset with this sim
   as a benchmark.
3. Niche first: single-storey homes with 0 to 3 low steps, if the porch survey shows they are common.

Don't claim better capability, cost or speed until a pilot measures them.
