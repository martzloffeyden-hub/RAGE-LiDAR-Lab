# SoftBody Physics V native solver

The Windows x64 prototype detects continuous contact between a deforming triangle mesh and oriented static triangles. It closes the sample-gap failure observed in the previous phase. An obstacle 0.16 m wide and shifted sideways by 0.22 m now blocks the deformable face during the substep, even though every moving vertex misses it. The native solver preserves the version 1 calls and PE export ordinals. All results here come from standalone processes using original synthetic geometry. [Native benchmark](resultats/banc-natif.json) · [ABI and rerun verification](resultats/verification-exports.json)

## Reproduction

Run these commands in this source directory on Windows x64. The build locates WinLibs MinGW-w64 or uses the compiler passed as `-Cxx`. The measured build used GCC 16.2.0 and `-O3` on an Intel Core i7-1255U. Python 3.12 runs the independent verifier with the standard library.

```powershell
rtk proxy powershell -NoProfile -ExecutionPolicy RemoteSigned -File .\build.ps1
rtk proxy .\bin\SoftBodyBench.exe resultats
rtk proxy py -3.12 -B .\verifier_exports.py --rerun
```

The build checks the header as C17 and compiles the DLL and benchmark as C++17 with warnings treated as errors. Its products are `bin/SoftBodyCore.dll`, `bin/SoftBodyBench.exe` and `bin/libSoftBodyCore.dll.a`. The verifier reruns the benchmark, compares physical measurements exactly on the same build, validates the OBJ geometry independently and records SHA-256 digests. It resolves the native exports by both their names and ordinals. [Build](build.ps1) · [ABI](softbody.h) · [Export table](softbody.def) · [Verifier](verifier_exports.py)

## Continuous collision and response

The static world builds an immutable median-split bounding volume hierarchy when `sb_create` copies the scene. Current and proposed collision positions produce swept AABBs. For a triangle pair, the solver checks moving vertex versus static face, static vertex versus moving face and moving edge versus static edge. A moving face against a static vertex produces a cubic coplanarity polynomial. A moving edge against a static edge produces a quadratic. The root search splits the substep interval at derivative roots and validates each potential hit against barycentric or segment bounds. This covers face interiors and edge intersections over the linear vertex trajectories. The world triangle's winding defines its front side and response normal. [CCD implementation](ccd.cpp) · [Bridson, Fedkiw and Anderson, 2002](https://graphics.stanford.edu/papers/cloth-sig02/) · [Wang et al., 2021](https://continuous-collision-detection.github.io/tight_inclusion/)

When every moving vertex is already supported on a plane or remains in front of it, the solver skips redundant feature tests for that plane. This follows from the position of every point on a linear triangle being a convex combination of its vertices. Movements supported by a finite face are still tested where a vertex can pass behind the plane without a point contact. The solver deduplicates witnesses with matching weighted node bindings and coplanar static supports. It considers the earliest face features and their simultaneous witnesses within `1e-8` of a normalized substep. Subsequent constraint iterations can discover newly exposed contacts on the corrected path. [Implementation](ccd.cpp)

For a contact point `x = Σ w_i x_i` with signed gap `C` and plane normal `n`, the effective inverse mass is `Σ w_i² / m_i`, with zero inverse mass for fixed nodes. The solver projects the gap and redistributes the correction as `Δx_i = n Δλ w_i / m_i`. It updates beams, the signed volume guard and contact positions in each iteration. One final contact-only pass applies outward corrections, preventing a late multiplier release from undoing an earlier coplanar projection. The velocity pass cancels inward speed for supported witnesses and bounds tangential impulse by Coulomb friction. `world_impulse` includes the position and velocity impulses transferred to movable nodes. With fixed bindings, the absorbed anchor share is excluded from this statistic. Pinned beams can supply their own reactions. [Solver](softbody.cpp) · [XPBD](https://mmacklin.com/xpbd.pdf)

`sb_copy_ccd_stats` is additive at ordinal 10. It reports BVH visits, point and face query candidates, and the numbers of impulsive point, static-vertex and edge contacts from the last successful step. The first contact fraction is normalized to `[0, 1]` for the linear prediction that yielded the retained contact. It is `-1` when the step applied zero contact impulses. `sb_step` recalculates the trajectory after constraint projections, so this fraction is a collision diagnostic rather than an event-clock value for the time integrator. A rejected step preserves the prior state and diagnostics. [C header](softbody.h)

## Verified results

| Fixture | Result |
| --- | --- |
| Previous point and face-center sampler | A centered plate stopped the sampled center at 0.55 m. The same plate with a 0.22 m offset generated zero contacts. Moving vertices alone advanced to 0.583333 m. |
| Centered plate and offset plate at `x=0.55 m` | Both first contact fractions were 0.6 at 240 Hz. The complete clipped collision meshes over the plate footprint reached 0.549999560 m and 0.549992116 m, respectively. The clip independently maximizes x on both surfaces at the end of the substep. The offset case transferred −268.383 N·s along x with a linear momentum residual of `7.34e-13 N·s`. |
| Occlusion and winding controls | A second plate 20 mm farther along the motion path and reversed triangle input order preserved the first fraction, displacement and impulse for the nearer plate. Flipping the plate winding allowed traversal with zero contacts. |
| Crossing edges | Two interleaved triangles with all vertices outside the other triangle registered six edge contacts and no vertex contacts, at fraction 0.4. The measured overlap center stopped at 0.4 m. |
| Deforming face | Three distinct vertex velocities produced a continuous static-vertex contact at fraction 0.37100000000000044 against the calculated 0.371. |
| Parallel sweep oracle | An independent separating-axis test agreed on 270 positive and 330 negative seeded configurations. Maximum contact-fraction error was `1.12e-16` and maximum momentum residual was `2.28e-13 N·s`. |
| Weighted anchored contact | A 50% fixed and 50% movable binding delivered −480 N·s to the movable node and left the anchor position fixed. The momentum residual was zero. |

[Candidate output](resultats/banc-natif.json) · [Previous solver control](resultats/baseline/banc-natif.json) · [Fixture code](bench.cpp)

### Plasticity, chassis and shared surfaces

The prescribed-displacement axial test uses the analytic inverse of an isolated XPBD position projection. At 120, 240, 480 and 960 Hz, extension and unloading left the rest length at 1.09 m. Compression changed it to 0.97 m, a second unload preserved it, and the final extension saturated the cap at 1.18 m. For the uncapped loading cycle, the work diagnostic approached the analytic 126 J as the step was halved. Its excess fell from 6.040 J to 3.020 J, 1.510 J and 0.755 J. This isolates the constitutive update from the instability and numerical damping of a freely evolving chassis.

The 540 kg chassis contains 16 nodes, 47 beams and 18 tetrahedra. Its closed collision mesh has 28 faces. The 448 visual triangles subdivide the same weighted surface. The 5 m/s frontal impact yielded six beams at 240, 480 and 960 Hz. The final shortening was 37.49, 44.13 and 48.35 mm, with successive differences of 6.64 and 4.22 mm. Use step refinement when calibrating a crash because changing the substep still changes the deformation dynamics. Across seven wall impacts, no collision vertex crossed the wall plane at the recorded endpoints and the largest linear momentum residual was `3.58e-9 N·s`. At 8 m/s and 240 Hz, a 0.25 volume target raised the minimum relative signed volume from −0.853 to +0.243. Treat the target as a projection goal and monitor the achieved value.

All 45 profile rays agreed between the visual and collision surfaces in each of the seven cases within `9e-16 m`. The 5 m/s, 240 Hz case had a median error of 112.29 mm against the rigid rest proxy at peak shortening. The independent OBJ check measured the closed collision mesh at 1.0500 m³ at rest and 0.9694 m³ at 79.167 ms. This agreement follows from the fixtures sharing affine support. Any independently simplified collision proxy needs a separate error target. [Rest mesh](resultats/chassis-repos.obj) · [Impact mesh](resultats/chassis-contact.obj) · [Bindings and frames](resultats/chassis-correspondance.json)

The 250 kg and 30 kg two-mass suspension still settled near its analytic 98.1 mm sag and 2746.8 N ground reaction at 240 and 480 Hz. The Coulomb sled matched the analytic velocity at 0.5 s, and the separate mounted component broke its two mounts at 16 m/s while its six internal beams stayed intact. The benchmark uses simplified components. A full vehicle model still needs wheel kinematics, tire forces and mechanically appropriate hard points. [Standalone log](resultats/execution.log)

### Cost and operating scale

With 2, 4,098 and 32,770 static triangles, the offset plate test reached 94 primitive candidates in every case. The decoys were placed far from the moving mesh. BVH visits including the body bounds check were 153, 1,093 and 1,375. Median step times were 30, 35 and 85 µs over 11 trials. The largest build took a median of 11.25 ms, so reuse the index for static scenes. Dense overlapping bounds or complex contact patches need additional profiling. [Broad-phase measurements](resultats/banc-natif.json)

The capacity comparison alternates baseline and CCD runs on the same machine. Each run contains 150 frame samples per instance count. A simulated 60 Hz frame executes four 240 Hz substeps with eight iterations per cage. Median p95 across five runs was 0.098, 0.359 and 1.417 ms for 1, 4 and 16 baseline cages, and 0.084, 0.471 and 2.182 ms for CCD. At the one-cage scale, individual timing runs fluctuate and give overlapping ranges. These timings cover the native solver and scene used by the benchmark. [Alternating runs and hashes](resultats/performance-baseline-vs-ccd.json) · [Comparison driver](compare_baseline.py)

The raycast still traverses the selected mesh directly. A high-throughput LiDAR consumer should publish an immutable collision vertex snapshot once per committed physics tick and refit its own BVH against that snapshot. Replaying the 4,500-ray workload against both surfaces quantifies the cost of visual-level geometry separately from the solver. [Ray measurements](resultats/banc-natif.json)

## Integration and remaining validation

1. Use a single owning thread per handle and convert all positions, velocities, gravity, static triangles and rays to one fixed right-handed frame in metres. Run `sb_step` with a fixed substep. Consume `sb_copy_vertices` for collision and visual geometry before the next step, tag both with the same simulation tick and keep their buffers independent from the solver.
2. In a visual layer driven by the host physics, feed observed motion and impacts into the cage and leave host contacts in control. Proceed to reciprocal reactions only after demonstrating who owns each contact. Use the synthetic plate, off-axis impact and detachable mounts as original addon test cases to compare the rendered pose, engine collider and external collision surface at the same tick.
3. Measure transform and latency against an original static reference panel in a later single-player validation. Compare physics- and render-frame timing, axis orientation, ray distances and deformation recovery. Once those agree, compare dynamic vehicle hits and wheel contact telemetry under a fixed input replay. Host runtime behavior and access to mutable host collision or visual buffers require direct validation.
4. Before wider vehicle use, exercise moving obstacles, simultaneous corner contacts, oblique pile-up and material-specific friction. The current narrow phase uses linear vertex trajectories, a `1e-8 m` geometric tolerance, and a `1e-6 m` front-side tolerance. It handles front-side impacts against static triangles. Initial interpenetration, purely coplanar sliding and nearly degenerate features require dedicated handling. The solver retains contact constraints within a substep and selects one initial plane per point, so it can retain a witness after fast sliding. A strict geometric guarantee requires filtered or interval tests, a minimum separation envelope and a response that advances to the contact time before continuing. [Tight Inclusion benchmark and dataset](https://continuous-collision-detection.github.io/tight_inclusion/)

## Contributions

The earlier AI research phase produced the C ABI, the initial XPBD and plasticity solver, procedural chassis, benchmark and export verifier. The Codex native SoftBody agent added triangle feature CCD, static BVH and contact diagnostics, extended the native benchmark with independent geometry oracles, verified the legacy export ordinals, and measured the new method against the previous sampler. The coordinating Codex agent owns the managed integration and additional suspension validation in the parent package.
