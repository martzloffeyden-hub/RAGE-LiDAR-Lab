# RAGE sensor and vehicle physics lab

This repository contains an offline Windows x64 hybrid simulation stack. LiDAR V traces timestamped laser pulses against moving geometry. SoftBody Physics V simulates deformable bodies and exports separate render and collision surfaces. The hybrid layer exchanges impulses with a host, steps mobile SoftBody contacts and publishes the resulting geometry for independent query. The host tests use a mock and local wrapper metadata.

![Native LiDAR point cloud in a synthetic urban scene. The full footprint and an oblique detail show 20,858 returns coloured by height.](figures/lidar-point-cloud.png)

## Run the lab

From a Windows x64 checkout with MinGW-w64 and Python on PATH:

```powershell
.\Run-Research.cmd
```

This builds the native LiDAR V reference, runs the seam fixtures and regenerates the collision-window and burst proofs. The run writes raw shots, witness JSON and proof outputs under `build/research-*`. [Full candidate and benchmark commands](REPRODUCE.md)

## Research through Mission 07

The release includes the early offline studies, their independent counterexamples, and the Mission 06 and 07 packages. Measurements refer to the fixtures and workloads identified in each report. [Reproduction and prerequisites](REPRODUCE.md) · [Changelog](CHANGELOG.md)

| Workstream | Evidence available |
| --- | --- |
| [Missions 01–05 evidence](continuation/missions-01-05/README.md) | Articulated geometry oracle, prepared catalogs, shared rigid mesh trees, corrected optical transmission and exact collision-window inference. |
| [Independent audit](continuation/missions-01-05/CLAUDE_AUDIT.md) | Claude’s optical, latency and temporal reanalyses with preserved counterexamples and replayable inputs. |
| [Mission 07 research](continuation/mission-07/README.md) | A tolerant LiDAR interface collector with its false-merge limit, and a validated near-coplanar audit of the RAGE exports with corrected duplicate-geometry counts. |
| [Mission 06 research](continuation/mission-06/README.md) | LiDAR seam corrections and their limits, four BVH rebuild rates, exact exported-geometry counts and collision windows with burst errors. |
| [Continuation](CONTINUATION.md) | Persistent planar contact, atomic scans across physics windows, acknowledgement with observed linear and angular response, and an articulated-collision observation probe. |
| [Hybrid foundation](HYBRID.md) | Fixed-step clock and acknowledged exchange, mobile deformable contact response, timed geometry publication, and a compiled managed port. The combined one-triangle-per-body fixture reaches 5.77 ms p95 at 256 bodies. |
| [LiDAR V](lidar/LIDAR.md) | 9,225 rays compared with rebuilt shot-time geometry. The 120-window benchmark measured 4.57 ms p95 for the pinhole receiver and 12.69 ms p95 for the five-sample beam, including scene updates. |
| [SoftBody Physics V](softbody/SOFTBODY.md) | Continuous face and edge contact fixtures, chassis impacts, permanent plastic strain, momentum and signed volume checks, and regenerated geometry exports. |
| [Integration and suspension](INTEGRATION.md) | Compiled C# x64 interop, timestamped mesh and pose updates, two echoes, a two-mass numerical reference and clock-boundary regression. |
| [RAGE evidence](RAGE.md) | Independent PE scans, verified managed API boundaries, and tests of physics resources and bone-bound collision in the authoring pipeline. |
| [Secondary convoy study](towing/TOWING.md) | Synthetic constraint and contact experiments that characterize stability across convoy sizes. |

## Evidence status

- **Confirmed offline.** The cold-scan and revision replays, conforming-seam controls, discrete collision inference and verified export aggregates are scoped to their recorded inputs. The corrected decimal geometry totals use 17 distinct geometries under the Mission 07 key. [Geometry correction](continuation/mission-07/rage/GEOMETRY.md#distinct-geometries-and-corrected-mission-06-counts)
- **Experimental.** The world-plane and tolerant-interface variants expose opposite errors on coincident and genuinely separate surfaces. The most tolerant variant merges 24,472 of the 108,392 exact two-interface rays in the sweep. The installed baseline verification uses the original offline prototype. [Collector experiments](continuation/mission-07/seams/SEAMS.md)
- **Deferred in GTA V.** Collision attribution, execution timing, observed run lengths of errors and optical calibration still need runtime measurements. [Validation plan](GTA_VALIDATION.md)

## Benchmarks at a glance

| [BVH rebuild rate](continuation/mission-06/bvh/README.md) | [LiDAR close-layer separation](continuation/mission-07/seams/SEAMS.md) |
| --- | --- |
| [![Paired median and p95 effects of SAH at four rebuild rates](figures/bvh-cadence.png)](figures/bvh-cadence.png) | [![False merges for five LiDAR variants on a two-interface sweep](figures/lidar-false-merges.png)](figures/lidar-false-merges.png) |

[Rebuild the figures from the native point cloud and benchmark data](REPRODUCE.md#regenerate-the-figures)

## Reproduce offline

Use Windows x64 with MinGW-w64 GCC and G++ on PATH, Python 3.10 or later and the Windows .NET Framework 4.x x64 C# compiler. The reference build used GCC 16.2.0 and .NET Framework 4.8. The self-checks compile and run against original synthetic test scenes.

```powershell
.\Verify.cmd
```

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

Blender, Sollumz, Ghidra and a separately acquired ScriptHookVDotNet reference are optional for the corresponding [RAGE and integration checks](RAGE.md). The offline verification driver runs lab-built executables. All validation during this research was offline. The [story-mode validation plan](GTA_VALIDATION.md) lists the outstanding runtime questions.

The repository includes project sources, synthetic fixtures and the research measurements identified in each study. [Changelog](CHANGELOG.md) · [AI contribution record](AI_CONTRIBUTIONS.md)
