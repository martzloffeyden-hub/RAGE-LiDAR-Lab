# LiDAR V native prototype

The native library traces timestamped pulses through static, rigid and deforming triangle geometry. It builds on the earlier fixed-cadence scanner and two-level BVH. The offline work here adds vertex-frame refits, a finite beam and a configurable receiver. The library uses external geometry and pose providers, making its scan results reproducible without a game session.

## Offline research extensions

Mission 05 gathers a bounded sequence of physical interfaces and applies transmission before deciding which returns the receiver reports. The corrected median kernel is the reference for the Mission 06 rebuild-rate bench. The SAH timing comparison depends on rebuild rate and firing phase. Mission 07’s tolerance fixes several eligible overlap failures but merges genuinely distinct close layers. Its result qualifies the candidate for further study. [Mission 05 controls](../continuation/missions-01-05/README.md#static-mesh-sharing-and-traversal) · [Rebuild-rate benchmark](../continuation/mission-06/bvh/README.md) · [Collector limits](../continuation/mission-07/seams/SEAMS.md)

## Build and reproduce

Use a Windows x64 MinGW-w64 toolchain with C++20 and C11 support. From this directory, run these commands. The full benchmark writes both datasets to `build/`. The Python validator checks their schema, counts, timing totals, point-cloud records and hashes.

```powershell
.\build-and-test.cmd
.\build-and-test.cmd --bench
python .\valider_sorties.py
```

Local outputs are `build/lidar_lab.dll`, the MinGW import library `build/liblidar_lab.dll.a`, and the three test executables. `build-and-test.cmd` runs a C consumer, the historical C++ test suite and the maturation suite. `objdump -p build/lidar_lab.dll` shows the ten named exports. The retained evidence comprises [the benchmark CSV](evidence/maturation.csv), [the run log](evidence/maturation-resultats.txt) and [the validator output](evidence/validation.json). Each scene is generated from primitives in the C++ fixtures.

## Threading, clocks and updates

1. Register each fixed-connectivity triangle mesh with `lv_add_mesh`. Triangle indices refer to a dense array of vertex positions in mesh-local metres. Multiple rigid instances can share a mesh ID. Each independently deforming object requires its own mesh ID.
2. Call `lv_set_snapshot` with unique instance IDs and the start and end poses for a scan window. A later `lv_refit_snapshot` accepts the same instance IDs and mesh IDs in the same order and updates the poses and time gate. Use `lv_set_snapshot` to change the layout or rebuild the top-level tree.
3. Submit the two dense local-space vertex frames for each deformed mesh with `lv_update_mesh_vertices`. Each call copies both arrays. A component is interpolated linearly between its two times and held at the closest endpoint outside that interval. The snapshot gate still applies to every ray. The local deformation interval and rigid pose interval can be different. A failed writer call preserves the previous visible state for that call.
4. Generate scheduled shots over the half-open interval `[begin_ns, end_ns)` with `lv_vlp16_schedule`. Use `lv_sensor_rays` with the two sensor poses. Use the same monotonic nanosecond epoch for the scanner, instance poses and vertex frames. For a physics source that produces current state only, trace the just-completed interval once both endpoints are available.
5. Trace disjoint chunks with the writer idle and reuse the same scheduled `shot_id` for every replay. `lv_trace` accepts the legacy `LvRay` and `LvOptics`. `lv_trace_pulses` pairs each ray with its `shot_id`. Wait for every trace worker before mutating or destroying the scene. Place the writer group behind a frame barrier so any failed component update can abandon the whole scan window.

All coordinates are right-handed with scanner-local X right, Y forward and Z up. Coordinates are in metres. Poses store a quaternion in `x,y,z,w` order and a translation. Bake scale into the registered mesh. Use a mesh's current pose inverse to transform world-space SoftBody vertices into mesh space before publishing the endpoint frames. This gives the LiDAR engine and renderer the same vertex IDs. An already-local vertex buffer can be passed directly.

The ABI uses named exports and fixed-width integer fields. On Windows x64, `LvVec3` is 24 bytes, `LvRay` is 56, `LvPulse` is 64, `LvPulseOptics` is 80 and `LvResult` is 200. The two previous x64 executables also ran successfully against the replacement library using their existing imports.

### Why the swept bounds cover the motion

For a triangle with linearly moving vertices, every vertex remains inside the AABB enclosing the six endpoint positions. Every triangle point lies in their convex hull at the time sampled. Children are stored after their parents, so refitting the BLAS in reverse node order propagates these boxes up without repartitioning the tree. A fixed orientation and linear world translation use the rotated local AABB corners at both pose endpoints. A changing orientation uses an origin-centred enclosing sphere swept with translation. The norm of any linearly interpolated vertex is bounded by its endpoint norms, and rotation preserves that norm. Intersections and normals use the actual shot-time triangle.

Vertex frames are dense, keep connectivity and materials fixed, and accept finite component magnitudes up to `1e75` metres for safe double-precision arithmetic. Rotation, severe deformation, and large instance rearrangements can increase overlap in a tree that retains its original partition. Rebuild the top-level tree with `lv_set_snapshot` if traversal cost rises after a layout change. A heavily damaged mesh can receive a replacement mesh ID and fresh BLAS. Scene lifetime currently determines mesh registration lifetime. Localized tile scenes can bound memory for long sessions. [Embree geometry refit API](https://github.com/RenderKit/embree/blob/master/doc/src/api/rtcSetGeometryBuildQuality.md) · [Embree geometry time steps](https://github.com/RenderKit/embree/blob/master/doc/src/api/rtcSetGeometryTimeStepCount.md)

## Optional receiver and beam

| Parameter | Meaning |
| --- | --- |
| `gates.min_range_m`, `gates.max_range_m` | Acceptance interval for geometric range. An opaque contact within the blind zone can still mask the scene. |
| `gates.min_signal` | Receiver threshold, applied after contributions are combined. |
| `beam_half_angle_rad` | Zero for a pinhole. Positive for a circular beam with a centre sample and four equal-weight angular samples. |
| `range_resolution_m` | Candidate returns strictly closer than this to the first candidate of the group are merged. Exact ties also merge. |
| `extinction_per_m`, `power_scale` | One-way homogeneous extinction coefficient and receiver gain. Gain 1 and extinction 0 yield the baseline normalized scale for passive materials. |
| `range_noise_sigma_m`, `seed` | Gaussian range jitter sampled from shot identity and resolved echo index. The reported distance is clamped to the receiver gates. |
| `return_mode` | All resolvable peaks up to four, first, strongest, last, or strongest plus last. In dual mode use the second-strongest peak when the strongest is also the last. |

Set the `reserved` field to zero. With divergence enabled, the four outer samples use a per-shot rotated cross on the tangent plane. Their radius gives the five-sample pattern the second radial moment of a uniform disk on that plane. Each sub-ray has independent occlusion and transmission. A glass interface and an opaque edge can therefore produce different contributions even inside one pulse. A dark opaque surface blocks the path. At nearly coincident contacts on a sub-ray, the lower transmission wins and higher effective reflectance breaks a transmission tie. This resolves the zero-thickness edge case and prevents a hidden background return when materials share a surface ID.

For sample weight `w`, range `r`, transmission product of preceding interfaces `T`, extinction `alpha`, cosine of incidence `mu`, scale `g`, reflectance `rho`, and current interface transmission `tau`, the candidate strength is

```text
w * g * min(rho, 1 - tau) * abs(mu) * T^2 * exp(-2 * alpha * r) / r^2
```

Layered returns incur transmission in both directions. The receiver sums power within each range-resolution group and reports a power-weighted range. The strongest contributing contact supplies its instance ID, surface ID and normal. Consumers can project the measured range onto the nominal firing direction. `LV_RESULT_CONTACT_LIMIT` indicates that at least one sub-ray exhausted its contact budget. `LV_RESULT_ECHO_LIMIT` applies when the all-returns selector exceeds four output slots. A deliberately selected subset can still set the contact flag.

The firing cadence follows the manual. The software receiver models configurable range discrimination and reports unique peaks. The VLP-16 manual specifies one metre of dual-return separation and an additional packet-format rule for a repeated single return. Select one metre for the initial VLP-16-like experiment and calibrate the remaining parameters against measurements. The five-sample disk, extinction and range-noise law are engineering approximations. The current data format contains power in relative units and uses a scalar, two-sided diffuse response per triangle. Angular BRDF, retroreflectors, beam ellipticity, interference, multipath, saturation and receiver waveform reconstruction require additional model and calibration work. [Velodyne VLP-16 user manual, sections 6.2 and 9.3](https://data.ouster.io/downloads/velodyne/user-manual/vlp-16-user-manual-revf.pdf) · [LiMOX material and detector model](https://pmc.ncbi.nlm.nih.gov/articles/PMC10975039/)

## Verified offline

- The historical C and C++ consumers passed. The legacy dense run generated 28,939 firing times in one turn, and the six 60 Hz windows agreed on echo identity with a maximum range difference of `2.8422e-14 m`.
- The updated fixtures cover midpoint-only deformation hits, shared and independently changing instances, rotation, bent normals, degenerate-triangle recovery, independent clocks near the 64-bit limit, input ownership, and atomic failure. A spatial oracle compared 9,225 moving rays to separately registered shot-time meshes at nine sampled times. Its comparison tolerance was `1e-9` for range, normal and signal values.
- Analytical optics fixtures check intensity, transmission, atmospheric extinction, blind-zone behavior from the previous tests, passive energy bounds, range discrimination, dual selection and coincident materials. An opaque half-plane blocks three of five sub-rays at the boundary and yields a background return from the other two. Tests compare split and concurrent batches, reversed firing order, and alternate seeds.

The timed fixture uses 333 instances referencing 431,168 triangles, including 9,600 triangles on eight independently deforming meshes. It records 120 windows after 12 warm-up windows, 578,704 scheduled shots per mode, and four trace lanes. Three lanes are newly launched for each measured trace. The three trace modes alternate order between windows. Total time includes procedural vertex input, mesh and pose updates, sensor ray generation and the selected trace. Host was a 12-logical-processor Intel Core i7-1255U running MinGW-w64 GCC 16.2.0 at `-O3`. Percentiles are wall time, with an upper median and nearest-rank p95/p99.

| Per-window stage | p50 ms | p95 ms | p99 ms |
| --- | ---: | ---: | ---: |
| Eight mesh updates | 0.733 | 0.891 | 0.930 |
| Pose refit | 0.068 | 0.076 | 0.108 |
| Legacy trace | 1.882 | 3.049 | 3.440 |
| Pinhole receiver trace | 1.917 | 3.103 | 4.220 |
| Finite beam trace | 7.243 | 11.406 | 13.217 |
| Legacy pipeline | 3.228 | 4.406 | 4.750 |
| Pinhole receiver pipeline | 3.220 | 4.567 | 5.579 |
| Finite beam pipeline | 8.553 | 12.691 | 14.721 |

For the first future host integration, use the pinhole receiver as the throughput baseline and measure the finite beam in a worker, with its queue depth and age visible. Scene access, streamed geometry extraction, game-thread cost and contention still need host measurements. A single ray model remains available to give deterministic surface range when optical footprint cost is too high.

## Future single-player validation

1. Feed a local export of static render triangles and a separate set of collision proxies into the offline tester. Keep material provenance and separate IDs for optical interfaces. A translucent visual material, a collision material and near-infrared transmittance describe different properties. Use calibrated values for known surfaces and track unknown asset mappings.
2. Observe supported entity poses and lifecycle events from a future single-player bridge. Build against captured pose pairs, with instance IDs that survive within a spawn lifetime. Use one geometry source per optical surface. For glass with two geometric interfaces, use per-interface coefficients or model a single calibrated sheet covering the whole pane.
3. Run a future local A/B pass over an opaque wall, a grating, glass with an opaque background, a parked vehicle and a crossing vehicle. Capture the same ray origin, direction and time for the exported render geometry, the exported collision geometry and the supported game collision query. Record range error, hit/miss disagreement, material/instance disagreement, scan deferral and snapshot age.
4. For the SoftBody bridge, compare known marker vertices in the rendered frame, exported node stream and LiDAR snapshot. Check axis order, mesh and world transforms, damage LOD, detached components, and nearby panel silhouettes at subframe firing times. Compare opening or detached parts with the independent collision proxy and log each source separately.
5. On the eventual integration host, measure extraction, scene update, ray generation, worker trace and point publication separately. Test ordinary streaming and rapid vehicle motion. Track tail latency, discarded windows and returned contact-limit flags.

## Contributions

Earlier ChatGPT/Codex iterations developed the legacy C ABI, firing schedule, rigid snapshots and synthetic dense-scene test. The maturation LiDAR Codex agent implemented the timestamped mesh and pose refits, finite-beam receiver, native regression tests and benchmark. The evidence in this directory was generated by standalone executables with synthetic geometry. Measured hardware response and gameplay compatibility require their respective later validation passes.
