# Mission 06 offline research

| Study | Finding |
| --- | --- |
| [LiDAR seam and overlap controls](seams/SEAMS.md) | Subdividing the long side at an existing T vertex removed the missing rays in the reference fixture. Canonical world-plane coefficients corrected repeated attenuation on eligible coplanar faces. A translated off-lattice counterexample bounds the prototype’s use. |
| [BVH rebuild-rate sweep](bvh/README.md) | For the synthetic workload, two-level SAH changed paired median submission time from −0.41 ms at zero rebuilds to +2.47 ms at a rebuild on every scan, relative to median splitting. Phase and rebuild effects interact, and all four p95 intervals include zero. |
| [Geometry of the existing RAGE exports](rage/GEOMETRY.md) | Exact tests of serialized decimal coordinates found 864 positive-area coplanar pairs, 294 candidate T vertices and 22 candidates with opposite-side coplanar faces across 18 distinct contents. |
| [Collision windows with burst errors](time/BURSTS.md) | With a two-frame observation delay and a single two-frame error burst, nine lots suffice for three fixed seven-frame blocks in the discrete model. Two independently placed failures invalidate that schedule. |

> **Geometry correction in Mission 07.** The table above preserves the historical byte-content count. Under the geometry identity key the audit has 17 geometries, 589 positive-area pairs, 270 candidate T vertices and 19 opposite-side vertices. [Corrected counts and scope](../mission-07/rage/GEOMETRY.md#distinct-geometries-and-corrected-mission-06-counts)

## Continuity

The earlier hybrid work established offline scan-window publication, geometry revisions and host acknowledgements. The December 1 studies measured cold catalog builds, prepared collision LODs, interval observations, and 76,472 offline rays on exported geometry. Mesh-revision work then reused mesh trees across scene updates. Mission 04 found that a traversal policy could change optical returns near the echo merge threshold. It also replaced single-switch assumptions with exact counts of admissible schedules. Mission 05 integrated the canonical contact and attenuation fixes, measured paired latency by phase and extended the collision analysis to complete faulty lots. It audited the 21 catalogued OBJ exports for duplicates and incidence. Mission 06 uses those stable entry points and extends the geometry and timing models. [Hybrid continuation](../../CONTINUATION.md) · [Deferred game validation](../../GTA_VALIDATION.md)

## Scope and provenance

`source-m05` is a source-only snapshot of the laboratory kernel and profiled harness for the replay experiments. It contains project-authored sources, the project’s SAH partition study and the corrected collect-and-sweep implementation informed by Claude’s independent audit. The synthetic sources, seeds and outputs in this folder can be regenerated with the commands in each study. The RAGE report’s corpus aggregate comes from locally held exports. Its exact-geometry synthetic fixtures are embedded in the audit script. The game meshes, asset coordinates, individual witnesses from game assets, and third-party distributions stay in the local research archive.

The results cover offline simulation, synthetic probes and static exported geometry. Collision availability, execution windows, error dependence, optical calibration and timing on the running engine remain open. [AI contribution record](../../AI_CONTRIBUTIONS.md)
