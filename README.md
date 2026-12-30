# RAGE-LiDAR-Lab — open-source LiDAR simulator for GTA V

> Independent research project on GTA V and the Rockstar Advanced Game Engine. Not affiliated with Rockstar Games or Take-Two Interactive. No game assets are redistributed: the `.yft` and `.ytyp` files under `continuation/campaign-11-15/fixtures/` are synthetic fixtures produced by this lab.

**A game engine is easy to render and hard to measure.** This lab turns Grand Theft Auto V (GTA V) and the Rockstar Advanced Game Engine (RAGE) into a reproducible test bench: synthetic LiDAR on moving triangle meshes, deformable vehicle physics, continuous collision detection, and hybrid coupling to a simulated physics host. Every result below is tied to a fixture, a test and a data file you can rerun offline on Windows x64.

The repository includes original synthetic fixtures, source code and benchmark data. **On December 5, 2026 the story-mode pilot ran inside GTA V**: an automated Python-driven bench measured shape tests, pose timing, impulses, streaming, bone poses and native deformation in the live engine. [In-game results](in-game/README.md). Those measurements power **SoftBody V 2**, a playable BeamNG-style crash mod shipped in this repository. See [Evidence status](#evidence-status) for the scope of each finding.

- **Research guides** · [GTA V and RAGE collision evidence](RAGE.md) · [Synthetic LiDAR](lidar/LIDAR.md) · [Deformable vehicle physics](softbody/SOFTBODY.md) · [Hybrid simulation](HYBRID.md)
- **Cite and measure** · [Versioned offline campaign](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/releases/tag/offline-missions-01-15) · [Citation metadata](CITATION.cff) · [GitHub discoverability audit and benchmark](discoverability/README.md)

- **Decide and measure (December 6, 2026)** · [Mission 16: decompiling RAGE is exhausted](continuation/mission-16/README.md) · [Mission 17: NodeBeam, a BeamNG-style soft-body car with 37 measured scenarios](nodebeam/README.md) · [Gap report](nodebeam/GAP_REPORT.md)
- **Play** · [SoftBody V 2: BeamNG-style crashes for GTA V](softbody-v/README.md) · [Download SoftBody.dll](softbody-v/release/SoftBody.dll) · [SoftBody.ini](softbody-v/release/SoftBody.ini)
- **Measured in game** · [December 5 in-game validation](in-game/README.md) · [Per-run reports](in-game/results/) · [In-game bench source](in-game/bench/)
- **Get started** · [Download the complete lab (ZIP)](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/archive/refs/heads/main.zip) · [Playable counterpart: GTA-LIDAR](https://github.com/martzloffeyden-hub/GTA-LIDAR) · [Run it on Windows](#run-the-lab) · [Verify the build](#reproduce-offline)
- **Explore** · [Latest results](#latest-results) · [Figures](#visual-results) · [Benchmarks and data files](#benchmarks-and-data) · [Mission reports](#research-missions)
- **Inspect** · [Code and technical guides](#code-and-documentation) · [Evidence and limits](#evidence-status) · [Changelog](CHANGELOG.md)

## SoftBody V 2 · BeamNG-style crashes in GTA V

Each car gets a node-beam cage (63 nodes, 238 beams) at its first crash. A crash replays as a virtual crash of that cage, calibrated on Campbell's crush law (~55 cm at 56 km/h into a rigid wall). The cage then drives the car's parts, its sheet metal and its glass, latches and hinges. GTA keeps its collisions and the player is never harmed.

| Crash in game (Blista into a frozen container) | 15 km/h | 30 km/h | 50 km/h |
|---|---|---|---|
| Cage front crush | 1.8 cm | 21 cm | 41 cm |
| Front bumper pushed back | 0.5 cm | 12 cm | 31 cm |
| Sheet metal depth (GTA alone at 50 km/h: 8–11 cm) | 3.9 cm | up to 57 cm | 45 cm |
| Breakage | none | none | windscreen, bonnet latch |

**Install:** copy [SoftBody.dll](softbody-v/release/SoftBody.dll) and [SoftBody.ini](softbody-v/release/SoftBody.ini) into `Grand Theft Auto V\scripts\` (ScriptHookVDotNet 3), then press Ctrl+Alt+S in story mode. [Full guide, settings and limits](softbody-v/README.md) · [Source](softbody-v/src/)

## Latest results

### Decompilation decision and NodeBeam · December 6, 2026

| Result | Evidence |
| --- | --- |
| **The executable code of GTA V Legacy 1.0.3889.0 is ciphertext on disk.** Its two code sections sit at 7.99 bits/byte. Only 1 of 90,719 functions has a prologue matching its unwind data, against 97–99.4 % in five MSVC controls. RTTI holds 30 descriptors, none physical. Decompiling would mean dumping the protected running process, which the lab excludes, so the vein is closed. | [Mission 16](continuation/mission-16/README.md) · [Census](rage/evidence/static-surface.json) |
| The plaintext data layer still answers questions. It declares 18,000 physics instances and 213 materials with friction and elasticity, and **no shape-test pool**. The 10-request async reserve measured in game is fixed in code. | [Data layer](rage/evidence/data-layer.json) |
| **NodeBeam** follows BeamNG's documented model: 2 kHz, the documented beam laws and the documented pressure-wheel example. At 56 km/h into a rigid wall: **0.550 m** residual crush, 23.5 g mean pulse, restitution 0.10, 65 % of the lost energy in plastic work. The crush stays within about 4 % of Campbell's law at eight speeds, two of them simulated blind. Poles wrap, and cars collide with cars. | [Mission 17](nodebeam/README.md) · [Gap table](nodebeam/results/gap_table.md) |
| Against BeamNG's only published outputs for the reference car: 0–100 km/h in 11.2 s vs 12.4 s, top speed 170 vs 190 km/h. **No BeamNG run could be captured**; an untested capture kit closes that loop. | [Gap report](nodebeam/GAP_REPORT.md) · [Capture kit](nodebeam/beamng-capture/) |
| Damage changes the drive. With the wheel locked, the undamaged car stays within 0.1 mm of its line over 60 m; after a 30 % offset crash at 30 km/h it drifts 4.8 m, after a hard kerb strike 5.7 m. | [Figure](nodebeam/figures/damage-drift.svg) |

```powershell
python -B nodebeam/tools/run_all.py
```

### In-game validation · December 5, 2026

The staged pilot ran in GTA V Legacy 1.0.3889.0 (story mode, offline, ScriptHookVDotNet 3.7). A C# agent executes protocols frame by frame; Python drives it, analyses the raw data and records a verdict per hypothesis.

| Result measured in the live engine | Evidence |
| --- | --- |
| One script tick is exactly one RAGE frame (599/599). Game time and host clock agree within 1.2 ms. | [E0](in-game/README.md#measured-in-game) |
| The async shape-test reserve holds **10 requests in flight**. A request is ready exactly one frame later and destroyed if not read then. Sync probes are refused when the reserve is full. | [E1](in-game/README.md#measured-in-game) |
| Probes see the pose read in the same tick (**no pose lag**, 682/682). A miss writes only the hit flag. | [E2](in-game/README.md#measured-in-game) |
| Native impulse gives **Δv = J/m** with handling mass, but **gain 0.5 when the frame lasts ≤ 1/60 s**. Doubling J fixes it (80/80). | [E3, E3b](in-game/README.md#measured-in-game) |
| Static collision is streamed only within **400–700 m**. | [E4](in-game/README.md#measured-in-game) |
| A bone pose moves one vehicle instance's rendering and persists. `SET_VEHICLE_DAMAGE` depth depends only on **damage × radius** (cap 27.3 cm). | [E5, E8](in-game/README.md#measured-in-game) |
| `SET_VEHICLE_FIXED` zeroes a moving car's velocity (9/9): that, not the engine, is what stops a car grazing a wall at 300–500 km/h when a menu repairs it automatically. | [E10](in-game/README.md#high-speed-contacts-december-13-2026) |
| The revised LiDAR V passes its 18-step in-game autotest. SoftBody V 1 and 2 are verified on controlled crashes. | [E6, E7, E9](in-game/README.md#measured-in-game) |

[All in-game findings, open questions and consequences](in-game/README.md)

### Offline campaign close · December 4, 2026

Missions 11–15 closed the offline campaign and staged the story-mode pilot that ran on December 5.

| Result | Evidence |
| --- | --- |
| A moving synthetic target isolates an earlier sampled pose even with two later pending polls. The static control admits seven frames. | [Collision timing](continuation/campaign-11-15/mission-11.md) |
| A visual LOD variant adds a 0.30 m marker with identical decoded physics metadata. The original fixtures include YFT and YTYP resources. | [LOD and streaming](continuation/campaign-11-15/mission-12.md) |
| The host gate rejects four confirmations previously accepted after the evidence expired or changed. | [Native dynamics](continuation/campaign-11-15/mission-13.md) |
| Contact collection is stable across all six fold permutations and preserves 108,392 distinct-layer cases. The candidate passes the SoftBody geometry exchange. | [Kernel and exchange](continuation/campaign-11-15/mission-14.md) |
| The real SHVDN probe builds, a detached harness exercises complete and stalled captures, and the staged pilot has a predeclared test order. | [Validation](continuation/campaign-11-15/mission-15.md) · [Build the pilot](continuation/campaign-11-15/Build-Pilot.ps1) |

[Campaign index and reproduction commands](continuation/campaign-11-15/README.md)

### December 3 reference

| Research advance | What the offline tests showed |
| --- | --- |
| **LiDAR contact collection** | The revised collector preserved both interfaces on **108,392 of 108,392** distinct-layer oracle shots. It also kept both contacts where the ranges were identical on planes crossing at **7.13°**. In the twelve-layer scene the median paired cost was **+3.43 ms per 4,096-ray batch** against the Mission 05 reference. |
| **Symmetric geometry audit** | Reversing the input order gave identical verdicts and measurements for **10,475,096 pairs**. The audit found **579,234 projected overlaps** in 18 exports. An independent rational check agreed on all **1,633** sampled cases. |
| **Exact contacts and rigid identity** | Of **2,245** previously unexplained pairs, **2,217** were disjoint in 3D, **4** shared a point and **24** shared a segment. The 18 exports contained **17 distinct geometries**. |
| **T-junction subdivision** | The test fixture went from **150 missed front returns per API to zero**. On the retained exports, **14 faces were split into 52** with their exact area and orientation preserved. |
| **Native returns, firing and clocks** | The bridge now rejects stale hits after a failed batch. Across **5,760** firing windows, out-of-window firings went from **67,190 to zero**. All **53 physics checks** passed. The revised RAGE probe logs script ticks, RAGE frames, game milliseconds and host ticks separately. |

The December 3 collector exhibits order dependence on the folded-edge fixture. The Mission 14 candidate resolves that witness. The timing model and the newer probe establish what a matched in-game capture can test.

### Reproduce the certified collector

Run from the repository root on Windows x64 with MinGW-w64 and Python 3.12.

~~~powershell
python -B continuation/revision-2026-12-03/build_kernel.py build/certified
python -B continuation/revision-2026-12-03/check_kernel.py build/certified
~~~

[Detailed report and evidence](continuation/revision-2026-12-03/README.md) · [All reproduction commands](REPRODUCE.md#missions-08-10-and-the-december-revision)

## Visual results

[![Native LiDAR point cloud in a synthetic urban scene. The full footprint and an oblique detail show 20,858 returns coloured by height.](figures/lidar-point-cloud.png)](figures/lidar-point-cloud.png)

### Benchmarks at a glance

| BVH rebuild rate | LiDAR close-layer separation |
| --- | --- |
| [![Paired median and p95 effects of SAH at four rebuild rates](figures/bvh-cadence.png)](figures/bvh-cadence.png) | [![False merges for five LiDAR variants on a two-interface sweep](figures/lidar-false-merges.png)](figures/lidar-false-merges.png) |

Select a figure to open it at full size. [Regenerate the figures](REPRODUCE.md#regenerate-the-figures) · [Figure renderer](figures/render.py)

## Run the lab

Extract the [source ZIP](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/archive/refs/heads/main.zip) and open PowerShell in the extracted folder on Windows x64. Have MinGW-w64 and Python 3.10 or later on PATH.

```powershell
.\Run-Research.cmd
```

The offline run builds the LiDAR V reference and runs the seam fixtures, collision-window solver, burst replay and synthetic geometry audit. It writes the shot CSVs and JSON results under `build/research-*`. [Launcher source](Run-Research.cmd) · [All benchmark commands](REPRODUCE.md)

## Benchmarks and data

Open the reports, measured data and counterexamples directly from this table.

| Study | Direct links |
| --- | --- |
| LiDAR seam and overlap experiments | [Mission 06 report](continuation/mission-06/seams/SEAMS.md) · [Mission 07 report](continuation/mission-07/seams/SEAMS.md) · [Close-layer sweep JSON](continuation/mission-07/seams/evidence/sweep.json) · [Counterexamples JSON](continuation/mission-07/seams/evidence/witnesses.json) |
| BVH rebuild rates | [Benchmark](continuation/mission-06/bvh/README.md) · [Raw samples CSV](continuation/mission-06/bvh/evidence-final/samples.csv) · [Summary JSON](continuation/mission-06/bvh/evidence-final/summary.json) |
| LiDAR scans and mesh preparation | [Earlier benchmark notes](continuation/missions-01-05/README.md) · [Scan replay CSV](evidence/lidar-replay.csv) · [First-scan timings CSV](continuation/missions-01-05/lidar/evidence-catalog/first-scans.csv) · [Mesh revision timings CSV](continuation/missions-01-05/lidar/evidence-revisions/samples.csv) |
| RAGE geometry audit | [Exact audit](continuation/mission-06/rage/GEOMETRY.md) · [Near-coplanar audit](continuation/mission-07/rage/GEOMETRY.md) · [Corrected counts JSON](continuation/mission-07/rage/evidence-geometry/aggregate.json) · [Near-overlap counts JSON](continuation/mission-07/rage/evidence-near/aggregate.json) |
| December 3 validation | [Certified sweep](continuation/revision-2026-12-03/evidence/seam-check.json) · [Paired dense samples](continuation/revision-2026-12-03/evidence/dense-samples.csv) · [Symmetric audit](continuation/mission-09/evidence/summary.json) · [Exact contact census](continuation/mission-10/evidence/contacts.json) |
| Final offline campaign | [Collision windows](continuation/campaign-11-15/evidence/temporal-qualification.json) · [LOD controls](continuation/campaign-11-15/evidence/fixture-matrix.csv) · [Host outcomes](continuation/campaign-11-15/evidence/host-after.csv) · [Paired timings](continuation/campaign-11-15/evidence/paired-samples.csv) |
| RAGE collision windows | [Burst error model](continuation/mission-06/time/BURSTS.md) · [Qualified journals JSON](continuation/missions-01-05/time/fixtures.json) · [Burst replay JSON](continuation/mission-06/time/burst-results.json) |
| SoftBody and hybrid physics | [SoftBody timing JSON](evidence/softbody-paired-replay.json) · [Mobile world controls CSV](hybrid/evidence/world-controls.csv) · [Host exchange latency CSV](hybrid/evidence/exchange-latency.csv) |
| Interop, suspension and convoy | [Interop CSV](evidence/interop.csv) · [Quarter-car CSV](evidence/quarter-car.csv) · [Convoy results CSV](towing/planar.csv) |

## Research missions

- **[Missions 01–05](continuation/missions-01-05/README.md)** · Articulated geometry oracle, prepared catalogs, shared rigid mesh trees, corrected optical transmission and collision-window inference.
- **[Mission 06](continuation/mission-06/README.md)** · LiDAR junctions and overlaps, four BVH rebuild rates, exact geometry and burst errors.
- **[Mission 07](continuation/mission-07/README.md)** · Tolerant LiDAR collector, false merges and corrected geometry counts.
- **[Mission 08](continuation/mission-08/README.md)** · Dense LiDAR contact collection and paired timings.
- **[Mission 09](continuation/mission-09/README.md)** · Symmetric overlap predicate and rational cross-check.
- **[Mission 10](continuation/mission-10/README.md)** · Exact contact census, rigid identity and equal-range witnesses.
- **[December revision](continuation/revision-2026-12-03/README.md)** · Certified interfaces, subdivision, managed corrections and clock-qualified telemetry.
- **[Missions 11–15](continuation/campaign-11-15/README.md)** · Collision time, streamed proxies, native response, kernel verification and the story-mode validation pilot.
- **[Mission 16](continuation/mission-16/README.md)** · Static surface of GTA5.exe, plaintext data layer and the decision to stop decompiling.
- **[Mission 17](nodebeam/README.md)** · NodeBeam soft-body car: BeamNG's documented laws, crash calibration with hold-out speeds, suspension, driving, damage-to-driving and the gap report.
- **[Claude’s independent audit](continuation/missions-01-05/CLAUDE_AUDIT.md)** · Optical, latency and temporal reanalyses with preserved counterexamples and replayable inputs.

## Code and documentation

| Component | Source and guide |
| --- | --- |
| LiDAR V | [Native engine](lidar/lidar_lab.cpp) · [C API](lidar/lidar_lab.h) · [Mission 07 experiment](continuation/mission-07/seams/seam_study.py) · [LiDAR guide](lidar/LIDAR.md) |
| SoftBody Physics V | [Dynamics](softbody/softbody.cpp) · [Continuous collision detection](softbody/ccd.cpp) · [SoftBody guide](softbody/SOFTBODY.md) |
| Hybrid simulation | [Host exchange](hybrid/coupling/hybrid_exchange.cpp) · [Mobile world](hybrid/world/mobile_world.cpp) · [Geometry exchange](hybrid/geometry/geometry_exchange.cpp) · [Hybrid guide](HYBRID.md) |
| Atomic scans and host acknowledgement | [Scan code](continuation/scan/scan_batch.cpp) · [Acknowledgement code](continuation/host/HostAckGate.cs) · [Continuation guide](CONTINUATION.md) |
| RAGE analysis | [Collision-window solver](continuation/missions-01-05/time/collision_runs.py) · [Exact mesh audit](continuation/mission-06/rage/mesh_junctions.py) · [Near-coplanar audit](continuation/mission-07/rage/near_audit.py) · [RAGE guide](RAGE.md) |
| Interop and suspension | [Interop probe](bridge/InteropProbe.cs) · [Quarter-car model](suspension/quarter_car.cpp) · [Integration guide](INTEGRATION.md) |
| Convoy | [Native chain model](towing/tow_chain.cpp) · [Convoy report](towing/TOWING.md) |
| In-game bench | [Python driver](in-game/bench/ragelab.py) · [Protocols](in-game/bench/ragelab/experiments.py) · [C# agent](in-game/bench/agent/Agent.cs) · [In-game guide](in-game/README.md) |
| NodeBeam soft-body prototype | [Core](nodebeam/src/nb_core.cpp) · [Car](nodebeam/src/nb_vehicle.cpp) · [Scenarios](nodebeam/src/nb_main.cpp) · [Checks](nodebeam/src/nb_tests.cpp) · [Runner](nodebeam/tools/run_all.py) · [3D viewer](nodebeam/viewer/index.html) |
| Static surface census | [Entropy, unwind and RTTI](rage/static_surface.py) · [Data layer](rage/data_layer_probe.py) · [Decision](continuation/mission-16/README.md) |
| SoftBody V 2 (playable mod) | [Cage solver](softbody-v/src/CageRules.cs) · [Core solver](softbody-v/src/SoftBodyRules.cs) · [Game script](softbody-v/src/SoftBody.cs) · [Tests](softbody-v/tests/SoftBodyTests.cs) · [Mod guide](softbody-v/README.md) |

## Related work

Three open projects solve adjacent problems on GTA V. This lab differs in what it measures: the sensor model and the collision/physics layer, shipped as fixtures and tests rather than as a dataset or a plugin.

| Project | What it provides | What this lab adds |
|---|---|---|
| [PreSIL](https://arxiv.org/abs/1906.08889) (Hurl et al., 2019) | A synthetic image and LiDAR dataset captured in GTA V for autonomous-driving perception | A sensor model you run yourself, with per-shot physics and echo ground truth |
| [LiDAR-GTA-V](https://github.com/UsmanJafri/LiDAR-GTA-V) | A plugin that exports a labelled LiDAR point cloud from the game world | Link budget, multi-echo, material reflectance, and the gap between collision and visual geometry |
| [A-virtual-LiDAR-for-DeepGTAV](https://github.com/gdpinchina/A-virtual-LiDAR-for-DeepGTAV) | An early virtual LiDAR for the DeepGTAV driving platform, since deprecated | A maintained harness with versioned fixtures and automated checks |

The point is not to replace them. It is to give a reader the numbers behind a claim, in a form that can be re-run.

## Evidence status

- **Confirmed offline.** The cold-scan and revision replays, conforming-seam controls, discrete collision inference and verified export aggregates are scoped to their recorded inputs. The corrected decimal geometry totals use [17 distinct geometries](continuation/mission-07/rage/GEOMETRY.md#distinct-geometries-and-corrected-mission-06-counts).
- **Experimental.** The world-plane and tolerant-interface variants expose opposite errors on coincident and genuinely separate surfaces. The most tolerant variant merges 24,472 of the 108,392 exact two-interface rays in the sweep. [Tolerant collector experiments](continuation/mission-07/seams/SEAMS.md) · [Certified collector and remaining counterexamples](continuation/revision-2026-12-03/README.md#limits-and-next-measurements)
- **Measured in GTA V (December 5, 2026).** Shape-test admission and latency, pose timing, impulse units and the frame-time anomaly, streamed collision range, per-instance bone poses, native deformation and the LiDAR V autotest. [In-game results](in-game/README.md)
- **Measured offline in NodeBeam (December 6, 2026).** Crash, suspension and driving metrics with their references in the [gap table](nodebeam/results/gap_table.md). BeamNG comparisons are limited to its documented model and two published performance figures. No BeamNG run was captured.
- **Still open in GTA V.** The consumer that held one async slot early in the session, impulse gain above 33 ms frames, streaming focus, the city collision radius and whether collision follows a bone pose. Optical calibration still needs a dedicated capture. [Validation plan](GTA_VALIDATION.md)

## Reproduce offline

Use Windows x64 with MinGW-w64 GCC and G++ on PATH, Python 3.10 or later and the Windows .NET Framework 4.x x64 C# compiler. The reference build used GCC 16.2.0 and .NET Framework 4.8. The self-checks compile and run against original synthetic test scenes.

```powershell
.\Verify.cmd
```

<details>
<summary>Earlier LiDAR and SoftBody timing runs</summary>

For the timed LiDAR workload, enter `lidar` and run `build-and-test.cmd --bench` followed by `python valider_sorties.py`. Wall times vary by machine and workload. The CSVs and JSON reports are reference measurements with their respective configurations. `SHA256SUMS.txt` covers the staged inputs and evidence files.

A clean rebuild from the publication source measured 4.76 ms p95 for the pinhole pipeline and 14.11 ms p95 for the five-sample pipeline on the same fixture. At a 60 Hz deadline of 16.67 ms, the latter leaves 2.56 ms before any additional work on the same critical path. [Replay samples](evidence/lidar-replay.csv)

The previous sampler's original lab sources are in `softbody/baseline-src` for rebuilding the performance control. After the main verification, the following commands reproduce paired timing measurements. Both runs use the same procedural capacity fixtures.

```powershell
Push-Location softbody/baseline-src
g++ -std=c++17 -O3 -D_GLIBCXX_ASSERTIONS -static -DSB_BUILD_DLL -shared softbody.cpp -o SoftBodyCore.dll '-Wl,--out-implib,libSoftBodyCore.dll.a'
g++ -std=c++17 -O3 -D_GLIBCXX_ASSERTIONS -static bench.cpp libSoftBodyCore.dll.a -o SoftBodyBench.exe
Pop-Location
python softbody/compare_baseline.py softbody/baseline-src/SoftBodyBench.exe softbody/bin/SoftBodyBench.exe build/offline/paired.json
```

In five pairs from the clean source build, the median of the frame p95 for 16 cages was 1.55 ms with the previous sampler and 2.55 ms with CCD. The native benchmark excludes game work and mesh upload. The build also reproduced the interop, quarter-car and convoy CSV values exactly. [Paired replay measurements](evidence/softbody-paired-replay.json)

</details>

Blender, Sollumz, Ghidra and a separately acquired ScriptHookVDotNet reference are optional for the corresponding [RAGE and integration checks](RAGE.md). The offline verification driver runs lab-built executables. The offline checks above run without the game. The in-game bench needs GTA V Legacy in story mode with ScriptHookV and ScriptHookVDotNet 3. [In-game guide](in-game/README.md) · [Story-mode validation plan](GTA_VALIDATION.md)

[Step-by-step reproduction](REPRODUCE.md) · [File checksums](SHA256SUMS.txt) · [Research credits](AI_CONTRIBUTIONS.md)
