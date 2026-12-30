# Mission 17 · NodeBeam, a BeamNG-style soft-body car you can measure

NodeBeam is a node-beam vehicle simulator written from BeamNG's public documentation. It contains no BeamNG code or data. It runs a 1,051 kg front-wheel-drive hatchback at **2 kHz**, BeamNG's documented physics rate:
- **Structure:** 474 nodes and 2,588 beams, with doors, pillars, glass, an engine block on breakable mounts and closed outer skins that collide with other cars.
- **Tyres:** pressurised, built from BeamNG's documented example values.
- **Running gear:** double-wishbone suspension, anti-roll bars, rack steering, a 5-speed powertrain, optional ABS.

Thirty-seven reproducible scenarios measure crashes into walls, poles and other cars, suspension, driving, and how damage changes the drive. Every number below comes from a file in [results/](results/) that one command regenerates.

It follows [Mission 16](../continuation/mission-16/README.md), which closed the decompilation route. French summary: [README_FR.md](README_FR.md). The full account of what still differs is in [GAP_REPORT.md](GAP_REPORT.md).

> **What the comparison can and cannot say.** No BeamNG installation was available, so **no BeamNG run was captured**. The prototype is compared at three levels:
> 1. BeamNG's **documented model**, checked by unit tests.
> 2. The only **numbers BeamNG publishes from its own simulation** for the reference car: 0–100 km/h and top speed.
> 3. **Physical references** that BeamNG cars are built to approximate (Campbell's crush law, NHTSA stiffness categories, textbook ranges).
>
> A [capture kit](beamng-capture/) replays the same scenarios in BeamNG and drops its numbers into the same gap table. It is untested.

## Run it

Windows x64, MinGW-w64 g++ (C++17) and Python 3.10+ on PATH. From the repository root:

```powershell
python -B nodebeam/tools/run_all.py
```

The run takes about 70 s on an i7-1255U. In order it:
1. Builds two static executables with zero warnings.
2. Runs the 44 unit checks.
3. Plays every scenario.
4. Checks that two runs of the 56 km/h crash give bit-identical output.
5. Writes `results/summary.json`, `results/gap_table.md` and `results/SHA256SUMS.txt`.
6. Writes the figures under `figures/`.

Other commands:

```powershell
nodebeam\bin\nodebeam.exe wall speed=56 replay=1 out=nodebeam\results   # one scenario
nodebeam\bin\nodebeam.exe side speed=50 replay=1 out=nodebeam\results   # one car into the door of another
python -B nodebeam/tools/calibrate_crash.py nodebeam/bin/nodebeam.exe nodebeam/results/calibration   # re-run the crash calibration
python -m http.server 8000   # then open http://localhost:8000/nodebeam/viewer/ to replay crashes in 3D
```

The viewer opens a given replay with `?replay=side_50kmh&t=0.3`.

## What it implements from BeamNG's documentation

| BeamNG documents | NodeBeam | Checked by |
|---|---|---|
| Physics core at 2 kHz ([technical paper](https://beamng.tech/blog/2021-06-21-beamng-tech-whitepaper/bng_technical_paper.pdf)) | Fixed 0.5 ms step, semi-implicit Euler | determinism check; crush at 2 kHz within 0.5 % of 8 kHz |
| `beamSpring`, `beamDamp`; NORMAL, SUPPORT, BOUNDED, ANISOTROPIC, HYDRO beams | Same five types and parameters | `src/nb_tests.cpp`: at least one check per type |
| `beamDeform`: force at which the beam deforms permanently; plastic deflection changes the rest length | The rest length moves so the force stays at the threshold, so plastic work = threshold × flow | yield at 10.2 kN for a 10 kN threshold; set of 1.98 cm left after a 3 cm push |
| `deformLimitStress` "limits the beamDeform gain" | The threshold grows with the rest-length ratio (**hypothesis**: no law is published), capped by `deformLimitStress` | cap reached exactly; plastic work 7,829 J |
| `beamStrength`: break force; brittle if `beamDeform` ≥ `beamStrength` | Ductile and brittle breaks; `deformLimit` breaks | 3 checks |
| Pressure wheels: 16 rays, 0.11 kg tread nodes, 0.40 kg hub nodes, documented spring/damp/deform values per beam family | Same values; topology of each family is a **hypothesis** | tyre load 3.16 kN front, 2.01 kN rear; 193 kPa inflation |
| Tyre friction per node: `noLoadCoef` 1.28, `loadSensitivitySlope` 0.00019 /N, `fullLoadCoef` 0.4 | Coefficient falls linearly with the node's own load, floored (**hypothesis**: no formula is published) | sliding deceleration matches the law at 196, 1,962 and 7,848 N |

What NodeBeam adds to the documented model, each argued in the gap report:
- **Implicit beam damping.** The documented 0.11 kg tread nodes with their documented damping are unstable with explicit damping at 2 kHz. NodeBeam applies damping implicitly. With that change the documented hub stiffness runs unchanged.
- **Tyre losses and grip set on physics.** With the documented tyre damping the rolling-resistance coefficient was 0.04–0.12. NodeBeam scales tyre damping by 0.15, makes the loss per turn independent of speed, as rubber does, and lets a sliding tyre grip less than a rolling one.
- **Crushed metal is solid.** A folded beam stops at 18 % of its length and gets stiffer as it shortens. A body cell squeezed below 22 % of its volume pushes back, so a crushed nose never turns inside out.
- **Skins.** Closed triangle surfaces collide node against triangle, in both directions, with friction. This is what makes car-to-car crashes possible.

## Results

Car: original 14-station unibody sized like BeamNG's published Ibishu Covet 1.5 DXi (M): 1,051 kg, 61 % front (hypothesis), 88 bhp, 125 Nm. Centre of gravity 0.54 m above the road. Three crash parameters (crush force at the bumper and at the firewall, bumper stiffness) were fitted on the crush at 15, 56 and 80 km/h and the mean pulse at 56 km/h ([calibration.json](results/calibration.json)).

### Crash into a rigid wall

| Rigid wall | 15 km/h | 22 km/h | 30 km/h | 50 km/h | 56 km/h | 64 km/h | 72 km/h | 80 km/h |
|---|---|---|---|---|---|---|---|---|
| Residual crush, NodeBeam | 0.079 m | 0.167 m | 0.246 m | 0.487 m | 0.550 m | 0.654 m | 0.761 m | 0.848 m |
| Campbell law (physical) | 0.080 m | 0.160 m | 0.252 m | 0.481 m | 0.550 m | 0.641 m | 0.733 m | 0.825 m |
| Difference | −1 % | +4 % | −2 % | +1 % | 0 % | +2 % | +4 % | +3 % |
| Role | fit | **blind** | seen | seen | fit | seen | **blind** | fit |

"Blind" speeds were first simulated after the parameters had been frozen. "Seen" speeds were never fitted, but their errors in the first version of the car (+34 % at 30 km/h) are what showed that the front had to be rebuilt, so they are not independent evidence.

At 56 km/h:
- **Crush.** Dynamic 0.63 m, residual 0.550 m.
- **Pulse at the cabin floor.** 35 g peak (CFC 60), 23.5 g mean, 68 ms to zero velocity.
- **Restitution.** 0.10. At 15 km/h it is 0.26: low-speed impacts are more elastic, as on real cars.
- **Cabin.** The toe-pan comes in by 5 cm. At 80 km/h it comes in by 20 cm.
- **Energy.** 65 % of the energy lost goes into plastic work. In all 17 crash scenarios the booked losses match the measured mechanical loss within 1.4 % of the initial energy.

![Residual crush versus speed](figures/crush-vs-speed.svg)

The chart puts NodeBeam next to the lab's two earlier crash models:
- **SoftBody V 2 cage, offline:** 0.50 m at 50 km/h.
- **GTA V's own visible dent, measured in game ([E8](../in-game/README.md#measured-in-game)):** 8–11 cm at 50 km/h.

### Other obstacles

| Impact | NodeBeam | Reference |
|---|---|---|
| 25 cm pole, centre, 30 km/h | the front **wraps around the pole**: 0.54 m at the deepest point, 0.10 m on average across the bumper | 0.23–0.55 m (published regression, coefficients quoted from memory) |
| 40 % offset barrier, 56 km/h | 0.73 m on the struck side, 0.13 m on the other; 10 glass beams break; front wheels knocked to 17° and 12° of toe | — |
| Two 30 km/h hits | the second adds 0.148 m to the first 0.246 m: damage accumulates and never heals | — |
| Reversing into the wall, 30 / 40 / 50 km/h | 0.193 / 0.255 / 0.426 m | 0.166 / 0.302 / 0.439 m (NHTSA rear stiffness; 40 km/h not fitted) |

### Car against car

| Impact | NodeBeam | Reference |
|---|---|---|
| Head-on, 56 + 56 km/h, same car | 0.599 / 0.595 m | 0.55 m: by symmetry each car meets a wall (+9 %) |
| Head-on, 50 + 50 km/h, against the same car at 1,500 kg | speed changes in a ratio of 1.44 | 1.43 (inverse ratio of the masses) |
| Rear-end, 50 km/h | both change speed by 29.5 km/h; 0.20 m on the striking front, 0.13 m on the struck rear | — |
| Side, 50 km/h into the door | 0.34 m at the door and B-pillar | 0.22–0.36 m (NHTSA side stiffness; door strength set on this case) |
| Same crash, front of the striking car | **0.23 m, too soft** | 0.16–0.20 m |

### Suspension and driving

| Measure | NodeBeam | Reference |
|---|---|---|
| Heave frequency / damping ratio | 1.40 Hz / 0.28 | 1.0–1.5 Hz / 0.2–0.4 (physical) |
| 0.5 m drop | 17 g body peak, bump stops engaged, no plastic damage | — |
| 0–100 km/h | **11.2 s** | **12.4 s, BeamNG published output** (−10 %) |
| Top speed | **170 km/h** | **190 km/h, BeamNG published output** (−10 %) |
| 100–0 km/h braking, ABS | 45.2 m, MFDD 0.92 g | 0.85–1.0 g (usual) |
| 100–0 km/h braking, wheels locked | 51.4 m, MFDD 0.79 g | 0.7–0.8 g (physical) |
| Rolling resistance at 30 / 60 / 100 km/h | 0.0126 / 0.0135 / 0.0128 | 0.010–0.015 (physical) |
| Step steer at 80 km/h | 0.35 g, yaw gain 6.5 s⁻¹, response time 0.18 s, 15 % overshoot | 0.15–0.35 s (physical) |
| Roll gradient | 6.3 °/g | 3–8 °/g (physical) |
| 40 m circle | 0.76 g held on the line; steer gradient 1.3 °/g | 0.7–0.85 g; 1–5 °/g (usual) |
| Double lane change | 60 km/h: passed, 0.61 m deviation; **80 km/h: not completed**, 1.38 m deviation, 2° sideslip at 0.59 g | — |

### Damage changes the drive

After each impact the car is straightened and coasts at 40 km/h with the steering locked at zero:

| Before the coast | Front toe, left / right | Lateral drift after 60 m |
|---|---|---|
| Undamaged | +0.05° / −0.05° | under 0.1 mm |
| 20 cm kerb at 60 km/h and 60° (261 J plastic in the suspension) | −0.10° / +0.61° | **5.7 m** |
| 30 % offset crash at 30 km/h (the crushed corner moved the suspension pivots) | +0.29° / +0.92° | **4.8 m** |

![Coasting after damage](figures/damage-drift.svg)

More figures: [56 km/h pulse](figures/pulse-56kmh.svg) · [56 km/h crush history](figures/crush-56kmh.svg) · [80 km/h step steer](figures/stepsteer-80kmh.svg). [Every compared metric with its verdict](results/gap_table.md).

## Files

| Path | Content |
|---|---|
| [src/nb.h](src/nb.h), [src/nb_core.cpp](src/nb_core.cpp) | Nodes, five beam types, plasticity, breaking, gas pressure, crushed cells, torsion bars, static and skin contacts, stick-slip friction, implicit damping, energy bookkeeping |
| [src/nb_body.h](src/nb_body.h), [src/nb_body.cpp](src/nb_body.cpp) | The body shell: stations, crush forces in newtons, doors, pillars, glass, engine block, outer skin. Any car shape can be passed in |
| [src/nb_vehicle.cpp](src/nb_vehicle.cpp) | The rest of the car: suspension, pressure wheels, steering, driveline, brakes, drag |
| [src/nb_main.cpp](src/nb_main.cpp) | The scenarios and their metrics |
| [src/nb_tests.cpp](src/nb_tests.cpp) | 44 checks of the documented laws and invariants |
| [tools/run_all.py](tools/run_all.py), [tools/calibrate_crash.py](tools/calibrate_crash.py), [tools/svgplot.py](tools/svgplot.py) | Runner, calibration, figures |
| [reference/](reference/) | BeamNG documentation and published outputs, physical references, each with its source |
| [results/](results/) | CSV time series, metric JSON, replays, gap table, determinism record, checksums |
| [viewer/index.html](viewer/index.html) | Dependency-free 3D replay viewer |
| [beamng-capture/](beamng-capture/) | Untested BeamNG capture kit producing the same metrics |

## Next steps

See [GAP_REPORT.md](GAP_REPORT.md#next-steps).
