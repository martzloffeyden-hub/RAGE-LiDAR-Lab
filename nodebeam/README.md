# Mission 17 · NodeBeam, a BeamNG-style soft-body car you can measure

NodeBeam is a node-beam vehicle simulator written from BeamNG's public documentation. It contains no BeamNG code or data. It runs a 1,051 kg front-wheel-drive hatchback at **2 kHz**, BeamNG's documented physics rate:
- **Structure:** 354 nodes and 1,746 beams.
- **Tyres:** pressurised, built from BeamNG's documented example values.
- **Running gear:** double-wishbone suspension, rack steering, a 5-speed powertrain.

Twenty-one reproducible scenarios measure crashes, suspension, driving and how damage changes the drive. Every number below comes from a file in [results/](results/) that one command regenerates.

It follows [Mission 16](../continuation/mission-16/README.md), which closed the decompilation route. French summary: [README_FR.md](README_FR.md). The full account of what still differs is in [GAP_REPORT.md](GAP_REPORT.md).

> **What the comparison can and cannot say.** No BeamNG installation was available, so **no BeamNG run was captured**. The prototype is compared at three levels:
> 1. BeamNG's **documented model**, checked by unit tests.
> 2. The only **numbers BeamNG publishes from its own simulation** for the reference car: 0–100 km/h and top speed.
> 3. **Physical references** that BeamNG cars are built to approximate (Campbell's crush law, textbook ranges).
>
> A [capture kit](beamng-capture/) replays the same scenarios in BeamNG and drops its numbers into the same gap table. It is untested.

## Run it

Windows x64, MinGW-w64 g++ (C++17) and Python 3.10+ on PATH. From the repository root:

```powershell
python -B nodebeam/tools/run_all.py
```

The run takes about 70 s on an i7-1255U. In order it:
1. Builds two static executables with zero warnings.
2. Runs the 29 unit checks.
3. Plays every scenario.
4. Checks that two runs of the 56 km/h crash give bit-identical output.
5. Writes `results/summary.json`, `results/gap_table.md` and `results/SHA256SUMS.txt`.
6. Writes the figures under `figures/`.

Other commands:

```powershell
nodebeam\bin\nodebeam.exe wall speed=56 replay=1 out=nodebeam\results   # one scenario
python -B nodebeam/tools/calibrate_crash.py nodebeam/bin/nodebeam.exe nodebeam/results/calibration   # re-run the crash calibration
python -m http.server 8000   # then open http://localhost:8000/nodebeam/viewer/ to replay crashes in 3D
```

## What it implements from BeamNG's documentation

| BeamNG documents | NodeBeam | Checked by |
|---|---|---|
| Physics core at 2 kHz ([technical paper](https://beamng.tech/blog/2021-06-21-beamng-tech-whitepaper/bng_technical_paper.pdf)) | Fixed 0.5 ms step, semi-implicit Euler | determinism check |
| `beamSpring`, `beamDamp`; NORMAL, SUPPORT, BOUNDED, ANISOTROPIC, HYDRO beams | Same five types and parameters | `src/nb_tests.cpp`: one check per type |
| `beamDeform`: force at which the beam deforms permanently; plastic deflection changes the rest length | The rest length moves so the force stays at the threshold, so plastic work = threshold × flow | yield at 10.2 kN for a 10 kN threshold; set of 1.98 cm left after a 3 cm push |
| `deformLimitStress` "limits the beamDeform gain" | The threshold grows with the rest-length ratio (**hypothesis**: no law is published), capped by `deformLimitStress` | cap reached exactly; plastic work 7,829 J |
| `beamStrength`: break force; brittle if `beamDeform` ≥ `beamStrength` | Ductile and brittle breaks; `deformLimit` breaks | 3 checks |
| Pressure wheels: 16 rays, 0.11 kg tread nodes, 0.40 kg hub nodes, documented spring/damp/deform values per beam family | Same values; topology of each family is a **hypothesis** | tyre load 3.14 kN front, 2.0 kN rear; 193 kPa inflation |
| Tyre friction per node: `noLoadCoef` 1.28, `loadSensitivitySlope` 0.00019 /N, `fullLoadCoef` 0.4 | Coefficient falls linearly with the node's own load, floored (**hypothesis**: no formula is published) | sliding deceleration matches the law at 196, 1,962 and 7,848 N |

Two things are not BeamNG's documented values, and the gap report argues each:
- **Implicit beam damping.** The documented 0.11 kg tread nodes with their documented damping are unstable with explicit damping at 2 kHz. NodeBeam applies damping implicitly, which is stable for any coefficient. With that change the documented hub stiffness runs unchanged.
- **Tyre losses calibrated on physics.** With the documented tyre damping the rolling-resistance coefficient was 0.04–0.12. NodeBeam scales tyre damping by 0.15 and uses a 0.1 contact damping ratio, which gives ≈ 0.013 at 60 km/h.

## Results

Car: original 9-station unibody sized like BeamNG's published Ibishu Covet 1.5 DXi (M): 1,051 kg, 61 % front (hypothesis), 88 bhp, 125 Nm. CoG 0.53 m. Crash calibration: four parameters fitted on 15/56/80 km/h crush and the 56 km/h pulse mean ([calibration.json](results/calibration.json)); 30/50/64 km/h are hold-out.

### Crash

| Rigid wall | 15 km/h | 30 km/h | 50 km/h | 56 km/h | 64 km/h | 80 km/h |
|---|---|---|---|---|---|---|
| Residual crush, NodeBeam | 0.076 m | 0.337 m | 0.505 m | 0.565 m | 0.643 m | 0.773 m |
| Campbell law (physical) | 0.080 m | 0.252 m | 0.481 m | 0.550 m | 0.641 m | 0.825 m |
| Role | fit | hold-out (+34 %) | hold-out (+5 %) | fit | hold-out (+0 %) | fit |

At 56 km/h:
- **Crush.** Dynamic 0.65 m, residual 0.565 m.
- **Pulse at the cabin floor.** 43 g peak (CFC 60), 23.8 g mean, 67 ms to zero velocity.
- **Restitution.** 0.16. At 15 km/h it is 0.25: low-speed impacts are more elastic, as on real cars.
- **Energy.** 69 % of the energy lost goes into plastic work. The booked dissipation matches the measured mechanical loss within 0.5 % of the initial kinetic energy.

The other impacts:
- **40 % offset barrier, 56 km/h.** The struck side crushes 0.94 m against 0.13 m on the other. 20 glass beams break and the left wheel is knocked to 25° of toe.
- **Centre pole, 30 km/h.** 0.30 m residual. The front crushes flat across its whole width. With no node on the centreline, the pole pushes the bumper cross-beam back as one piece instead of wrapping it, a resolution gap ([GAP_REPORT.md](GAP_REPORT.md)).
- **Two 30 km/h hits.** The second adds 0.068 m to the first 0.339 m. Damage accumulates and never heals.

![Residual crush versus speed](figures/crush-vs-speed.svg)

The chart puts NodeBeam next to the lab's two earlier crash models:
- **SoftBody V 2 cage, offline:** 0.50 m at 50 km/h.
- **GTA V's own visible dent, measured in game ([E8](../in-game/README.md#measured-in-game)):** 8–11 cm at 50 km/h.

### Suspension and driving

| Measure | NodeBeam | Reference |
|---|---|---|
| Heave frequency / damping ratio | 1.42 Hz / 0.39 | 1.0–1.5 Hz / 0.2–0.4 (physical) |
| 0.5 m drop | 15 g body peak, bump stops engaged, no plastic damage | — |
| 0–100 km/h | **10.6 s** | **12.4 s, BeamNG published output** (−14 %) |
| Top speed | **157 km/h** | **190 km/h, BeamNG published output** (−17 %) |
| 100–0 km/h braking | 39.8 m, MFDD 1.05 g, rear wheels lock | 0.8–1.05 g (physical) |
| Step steer at 80 km/h | 0.42 g, yaw gain 8.4 s⁻¹, response time **0.42 s**, no overshoot | 0.15–0.35 s (physical) |
| Roll gradient | 8.1 °/g | 3–8 °/g (physical) |
| 40 m circle | 0.61 g held on the line, 0.74 g reached while running wide; steer gradient 3.2 °/g | 1–5 °/g (physical) |
| Double lane change | 60 km/h: passed, 0.71 m deviation; 80 km/h: failed, 7° sideslip at 1.08 g | — |

### Damage changes the drive

After each impact the car is straightened and coasts at 40 km/h with the steering locked at zero:

| Before the coast | Front toe | Lateral drift after 60 m |
|---|---|---|
| Undamaged | ±0.01° | 0.0003 m |
| 20 cm kerb at 60 km/h and 60° (848 J plastic in the suspension) | −0.05° / +0.03° | −0.43 m |
| 30 % offset crash at 30 km/h (the crushed corner moved the suspension pivots) | +8.1° / −2.9° | **19.5 m** |

![Coasting after damage](figures/damage-drift.svg)

More figures: [56 km/h pulse](figures/pulse-56kmh.svg) · [56 km/h crush history](figures/crush-56kmh.svg) · [80 km/h step steer](figures/stepsteer-80kmh.svg). [Every compared metric with its verdict](results/gap_table.md).

## Files

| Path | Content |
|---|---|
| [src/nb.h](src/nb.h), [src/nb_core.cpp](src/nb_core.cpp) | Nodes, five beam types, plasticity, breaking, gas pressure, contacts, stick-slip friction, implicit damping, energy bookkeeping |
| [src/nb_vehicle.cpp](src/nb_vehicle.cpp) | The car: zoned body cells, engine block, suspension, pressure wheels, steering, driveline, brakes, drag |
| [src/nb_main.cpp](src/nb_main.cpp) | The 21 scenarios and their metrics |
| [src/nb_tests.cpp](src/nb_tests.cpp) | 29 checks of the documented laws and invariants |
| [tools/run_all.py](tools/run_all.py), [tools/calibrate_crash.py](tools/calibrate_crash.py), [tools/svgplot.py](tools/svgplot.py) | Runner, calibration, figures |
| [reference/](reference/) | BeamNG documentation and published outputs, physical references, each with its source |
| [results/](results/) | CSV time series, metric JSON, replays, gap table, determinism record, checksums |
| [viewer/index.html](viewer/index.html) | Dependency-free 3D replay viewer |
| [beamng-capture/](beamng-capture/) | Untested BeamNG capture kit producing the same metrics |

## Next two weeks

See [GAP_REPORT.md](GAP_REPORT.md#next-two-weeks).
