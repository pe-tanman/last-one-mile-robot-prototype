# 5. Limitations: how far to trust these results

Use the sim to compare geometries and find failure modes, not to predict real-world reliability.

## Modeling shortcuts

- **Tracks are rollers, not a belt.** 18 separately driven rollers per side (25 N·m cap each), no grousers. Step edges
  can still sit between rollers and contacts chatter, so tracker stair results could be wrong in either direction.
- **Perfect perception.** Step detection and the crest check are vertical ray casts on the true geometry; pose is
  ground truth; the path is pre-mapped. No noise, latency, glare, rain on the lens or misdetection.
- **Idealized steps.** Square concrete blocks, no nosing overhang, no rails, leaves, loose mats or chipped edges.
- **Wet = lower friction only.** No water film, mud or algae.
- **Visual-only lid.** Nothing holds the parcel in; real latched lids would prevent the ejections seen at the curb.
- **No self-collision.** Robot parts never collide with each other, so the leveling bay can swing through the chassis
  in principle; a real bay needs clearance, which raises the center of mass.
- **Ideal actuators.** Torque-capped servos with no gear backlash, heating or battery sag; energy is mechanical only.
- **Masses and motors are first guesses** (about 37 to 38 kg robots), not sized from real parts.
- **Drop, not place.** The parcel slides off the tipped bay and falls about 0.3 m. Fine for soft parcels only.

## Not modeled

- The trip back down the steps and into the vehicle (one descent test only, by the evaluator)
- People, pets, kids, cars, bins, hoses, toys
- Storm and screen doors, gates, fences
- Grass, gravel and mud as driving surfaces
- Night, heat, battery temperature, rain sealing
- Theft and vandalism
- Remote supervision and communication delays

## Statistics

- 6 randomized runs per cell is a small sample; a pass rate of 3/6 has a wide uncertainty band.
- The randomization covers parcel mass, start pose and grip only, not step geometry noise or sensor noise.
- The controllers were tuned on the baseline course, so baseline results are optimistic relative to unseen porches.

## Research gaps

- Regulations: the Texas summary is from the 2019 enrolled bill text; later amendments and city ordinances were not checked.
- Stair dimensions: from a summary of the 2021 IRC, not the code text; Texas cities adopt with local amendments.
- Porch geometry of real Austin homes is unknown until a survey is done.
