| Group | Metric | Model | Reference | Kind | Verdict | Note |
|---|---|---|---|---|---|---|
| crash | residual crush, rigid wall 15 km/h (m) | 0.079 | 0.08 | physical (Campbell law) | within 25 % (-1 %) | calibration point |
| crash | residual crush, rigid wall 22 km/h (m) | 0.167 | 0.16 | physical (Campbell law) | within 25 % (+4 %) | never simulated before the parameters were frozen |
| crash | residual crush, rigid wall 30 km/h (m) | 0.246 | 0.252 | physical (Campbell law) | within 25 % (-2 %) | not fitted, but its earlier error guided the redesign |
| crash | residual crush, rigid wall 50 km/h (m) | 0.487 | 0.481 | physical (Campbell law) | within 25 % (+1 %) | not fitted, but its earlier error guided the redesign |
| crash | residual crush, rigid wall 56 km/h (m) | 0.55 | 0.55 | physical (Campbell law) | within 25 % (+0 %) | calibration point |
| crash | residual crush, rigid wall 64 km/h (m) | 0.654 | 0.641 | physical (Campbell law) | within 25 % (+2 %) | not fitted, but its earlier error guided the redesign |
| crash | residual crush, rigid wall 72 km/h (m) | 0.761 | 0.733 | physical (Campbell law) | within 25 % (+4 %) | never simulated before the parameters were frozen |
| crash | residual crush, rigid wall 80 km/h (m) | 0.848 | 0.825 | physical (Campbell law) | within 25 % (+3 %) | calibration point |
| crash | pulse mean, 56 km/h (g, time to zero) | 23.5 | 18-25 | physical range | inside |  |
| crash | pulse peak, 56 km/h (g, CFC 60) | 35.2 | 30-50 | physical range | inside |  |
| crash | pulse duration, 56 km/h (s) | 0.068 | 0.06-0.1 | physical range | inside |  |
| crash | restitution, 56 km/h | 0.098 | 0.05-0.2 | physical range | inside |  |
| crash | restitution, 15 km/h | 0.264 | 0.2-0.5 | physical range | inside |  |
| crash | time step: residual crush at 2 kHz against 8 kHz (%) | 0.5 | close to 0 | numerical check | inside |  |
| crash | energy books, 56 / 80 km/h: booked minus measured loss (% of the initial energy) | +0.4 / +0.4 | close to 0 | numerical check | inside |  |
| crash | largest rise of the mechanical energy during a crash, worst of 17 (% of the initial energy) | 0.72 | close to 0 | numerical check | inside |  |
| crash | pole 25 cm, 30 km/h, deepest crush (m) | 0.538 | 0.232-0.554 | published regression, +-9 km/h | inside | regression coefficients quoted from memory |
| crash | residual rear crush, rigid wall 30 km/h (m) | 0.193 | 0.166 | physical (CRASH3 rear stiffness) | within 25 % (+16 %) | rear forces set on 30 and 50 km/h |
| crash | residual rear crush, rigid wall 40 km/h (m) | 0.255 | 0.302 | physical (CRASH3 rear stiffness) | within 25 % (-16 %) | not fitted |
| crash | residual rear crush, rigid wall 50 km/h (m) | 0.426 | 0.439 | physical (CRASH3 rear stiffness) | within 25 % (-3 %) | rear forces set on 30 and 50 km/h |
| car to car | head-on 56 + 56 km/h, crush of each car (m) | 0.599 / 0.595 | 0.55 | symmetry: each car as against a wall | +9 % | difference between the two identical cars 0.4 cm |
| car to car | head-on, momentum created by the contact (share) | 0.0033 | close to 0 | conservation law | inside | tyre forces included |
| car to car | head-on with a 1500 kg car: delta-v ratio | 1.44 | 1.43 | momentum: inverse mass ratio | +1 % |  |
| car to car | side impact 50 km/h, door and B-pillar crush (m) | 0.339 | 0.216-0.361 | physical (CRASH3 side stiffness) | inside | door strength set on this case |
| car to car | side impact 50 km/h, front of the striking car (m) | 0.23 | 0.156-0.2 | physical (equal force) | above |  |
| suspension | heave frequency (Hz) | 1.4 | 1.0-1.5 | physical range | inside |  |
| suspension | heave damping ratio | 0.28 | 0.2-0.4 | physical range | inside |  |
| driving | yaw-rate response time, 80 km/h step (s) | 0.18 | 0.15-0.35 | physical range | inside |  |
| driving | roll gradient (deg/g) | 6.3 | 3-8 | physical range | inside |  |
| driving | steer gradient on a 40 m circle (deg/g) | 1.34 | 1-5 | physical range | inside | path-following driver, noisy |
| driving | highest lateral acceleration, 40 m circle (g) | 0.76 | 0.7-0.85 | usual range | inside |  |
| driving | rolling resistance at 30 km/h | 0.0126 | 0.01-0.015 | physical range | inside |  |
| driving | rolling resistance at 60 km/h | 0.0135 | 0.01-0.015 | physical range | inside |  |
| driving | rolling resistance at 100 km/h | 0.0128 | 0.01-0.015 | physical range | inside |  |
| driving | braking 100-0 with ABS, MFDD (g) | 0.915 | 0.85-1.0 | usual range | inside | stops in 45.2 m |
| driving | braking 100-0, wheels locked, MFDD (g) | 0.785 | 0.7-0.8 | physical range | inside | wheels locked: 1/1 (front/rear) |
| driving | 0-100 km/h (s) | 11.19 | 12.4 | BeamNG published output (Covet 1.5 DXi M) | -10 % | gear ratios, drag area and launch are hypotheses; BeamNG does not publish them |
| driving | top speed (km/h) | 170.42 | 190 | BeamNG published output (Covet 1.5 DXi M) | -10 % | gear ratios, drag area and launch are hypotheses; BeamNG does not publish them |
| damage-to-driving | lateral drift (m): undamaged car, steering locked, 60 m | -0.0 | no numeric reference | qualitative (BeamNG: damaged cars pull) | measured | toe FL 0.05 deg, FR -0.05 deg |
| damage-to-driving | lateral drift (m): after 20 cm kerb at 60 km/h, 60 m | 5.664 | no numeric reference | qualitative (BeamNG: damaged cars pull) | measured | toe FL -0.10 deg, FR 0.61 deg |
| damage-to-driving | lateral drift (m): after 30 % offset crash at 30 km/h, 60 m | 4.821 | no numeric reference | qualitative (BeamNG: damaged cars pull) | measured | toe FL 0.29 deg, FR 0.92 deg |
| irreversibility | second 30 km/h hit adds (m) | 0.148 | positive and smaller than the first | qualitative | inside | first hit 0.246 m |
