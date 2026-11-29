| Scenario | Loads placed | Drops in transit | Refused (safe) | Median cycle | Parcel peak g (median / max) | Max placement error | Deploys with parcel kept | Max robot tilt in deploy |
|---|---|---|---|---|---|---|---|---|
| baseline: flat street, parcels 0.3 to 7 kg, 400 N suction | 120/120 | 0 | 0 | 21.1 s | 0.16 / 1.09 | 0.8 cm | 20/20 | 0.1 deg |
| hill: van parked on an 8% grade with a 3% road crown | 120/120 | 0 | 0 | 21.1 s | 0.21 / 1.03 | 1.0 cm | 20/20 | 0.3 deg |
| heavy: parcels up to 12 kg (beyond the 7 kg spec) | 120/120 | 0 | 0 | 21.1 s | 0.21 / 1.08 | 0.8 cm | 20/20 | 0.1 deg |
| weak_suction: 150 N suction (worn pad or porous box) | 120/120 | 0 | 0 | 21.1 s | 0.16 / 0.77 | 0.8 cm | 20/20 | 0.1 deg |
| fast: gantry at 2x speed and acceleration | 120/120 | 0 | 0 | 12.9 s | 0.47 / 1.04 | 0.8 cm | 20/20 | 0.1 deg |
| noisy_vision: parcel pose estimate off by 2 cm / 4 deg (1 sigma) | 120/120 | 0 | 0 | 21.1 s | 0.16 / 1.09 | 1.0 cm | 20/20 | 0.1 deg |
| lopsided: 60% of each parcel's mass in one end | 120/120 | 0 | 0 | 21.0 s | 0.16 / 1.11 | 0.8 cm | 20/20 | 0.1 deg |
| weak_heavy: 120 N suction with parcels up to 12 kg | 93/120 | 0 | 27 | 20.4 s | 0.16 / 0.75 | 0.8 cm | 16/20 | 0.1 deg |
| fast4x: gantry at 4x speed and acceleration | 120/120 | 0 | 0 | 9.3 s | 1.01 / 1.12 | 0.8 cm | 20/20 | 0.1 deg |
| worst: hill + noisy vision + lopsided + 2x speed | 120/120 | 0 | 0 | 12.8 s | 0.47 / 1.09 | 0.9 cm | 20/20 | 0.3 deg |
| noisy_vision_off: noisy vision, second look OFF | 110/120 | 1 | 0 | 21.1 s | 0.18 / 1.50 | 5.2 cm | 19/20 | 0.1 deg |
| weak_heavy_off: 120 N suction, up to 12 kg, weigh check OFF | 107/120 | 13 | 0 | 20.4 s | 0.21 / 2.83 | 0.8 cm | 19/20 | 0.5 deg |
| worst_off: worst case with both safeguards OFF | 117/120 | 0 | 0 | 12.3 s | 0.47 / 1.88 | 5.0 cm | 19/20 | 0.3 deg |
| tracker: tracked robot (design A) docked instead of the large quadruped | 120/120 | 0 | 0 | 23.7 s | 0.17 / 1.19 | 0.8 cm | 20/20 | 0.0 deg |
