# Mobile deformable contact

The native module queries simultaneous sweeps of separate triangle surfaces. Each vertex can have a different linear trajectory. The SoftBody static-world CCD remains in its original library. Both modules use its vector and triangle-index types. The mobile query emits geometry witnesses for a coordinator that owns advancing both bodies to the same time, contact response, and publication of the changed trajectories.

## Contract

Use a single right-handed world frame in metres. Keep each face's indices valid for both endpoints. If topology changes, end the current sweep at that boundary and start a separate query with the next topology. Supply one unique 64-bit ID per participating body. Inputs are borrowed for the call and must remain readable and unchanged until it returns. Every invocation has its own scratch state.

- `mc_detect` returns the earliest witness for each overlapping triangle pair. The witness contains the ordered body IDs, indexed face IDs, normalized time in the shared interval, two barycentric supports, position, unit normal, feature type, and flags. For a positive closing impulse, add along the reported normal on body A and against it on body B. Convert time using the short interval duration and the common epoch.
- `mc_detect_manifold` retains separate positions and normals within a `1e-10` fraction band of the earliest witness for each face pair. Overlapping face-face contact can produce several anchors. Features repeated across neighbouring face pairs can still duplicate physical constraints. The host should group the batch before solving.
- `mc_detect_events` retains witnesses at every valid feature root. This lets the host find a new impact after an initial support on the same face pair. A continuing coplanar feature can include endpoint samples. Filter the scheduled candidates with the current contact side and closing speed, then recompute after any change in velocity.
- All modes return sorted witnesses. A caller can reuse last frame's output capacity. An insufficient buffer remains intact and `required` reports the needed count. Queries with zero capacity count hits without storing the batch. Invalid indices, repeated face vertex indices, a repeated body ID, non-finite coordinates and coordinates outside `±1e9 m` are rejected. Use a local world origin for precision and keep outputs distinct from inputs and statistics.
- `MC_INITIAL` marks contacts at the left boundary. A history-aware response should use the last accepted side or a documented penetration recovery policy. A two-sided surface at exact coincidence gives no prior side by itself. `MC_COPLANAR` marks an identically coplanar feature equation. `MC_GRAZING` marks a witness whose relative motion along the returned normal is numerically negligible over this interval.

On Windows x64, the expected layout sizes are 40 bytes for `McBodySweep`, 136 for `McContact`, and 32 for `McStats`. The build checks C17 header consumption and the benchmark checks the native library versions. [C ABI](mobile_contact.h)

## Method

The broad phase sorts swept body bounds on the widest axis. The next filter intersects the times at which the interpolated endpoint boxes may overlap. Interpolation of endpoint extrema encloses every linear vertex trajectory. Per-body swept BVHs are built on demand for surviving partners. The counters distinguish swept body pairs, visited BVH node pairs, narrow-phase face pairs and reported witnesses.

The narrow phase handles vertex–face in both directions and edge–edge. Coplanarity is a polynomial of degree at most three. Derivative roots split the interval into monotone pieces. The implementation checks roots against triangle and segment support and rebases each pair before the geometric tests. It also checks initial transverse edge–face intersections. For a persistently coplanar vertex–face pair, the narrow phase tests quadratic cross products for the vertex meeting an edge and checks finite endpoints when trajectories remain collinear. [Numerical limits of CCD and an interval benchmark](https://continuous-collision-detection.github.io/tight_inclusion/)

For a single closing impact, evaluate each support velocity and distribute equal and opposite impulses with its barycentric weights. With one mass per triangle vertex, the normal effective inverse mass is the sum of each squared support weight divided by the corresponding mass on both bodies. For skin surfaces, combine the triangle weights with all `SbBinding` weights and sum weights per node before squaring. Keep pinned nodes at inverse mass zero. The benchmark passes the distributed impulse through `sb_add_impulse` on both original SoftBody DLL instances.

## Reproduction

Build the lab SoftBody core first with the existing offline build. From the repository root in PowerShell, with MinGW-w64 GCC and G++ on PATH, run:

```powershell
.\hybrid\contacts\build-and-test.cmd
```

The command produces the detector DLL, import library and benchmark. Its fresh evidence goes to `hybrid/contacts/build/evidence`. An optional first argument chooses an already compiled SoftBody bin directory. An optional second argument chooses an evidence directory. To compile the detector into a native coordinator without a DLL, compile `mobile_contact.cpp` with `MC_STATIC`.

## Verified offline

- Analytical cases cover a cubic root at `0.371`, the first of three cubic roots at `0.2`, repeated-root grazing at `0.5`, and coplanar entry at `0.25`. The comparison includes an initial transverse overlap and a million-metre translation. Two opposing faces at `2/3` yield three distinct supports. The event query sees later impacts at `0.5` and `0.75` after the same face pair touches at zero. The ordering and buffer checks cover simultaneous events on different pairs, insufficient capacity, bad topology and permutations of the body array. [Geometric controls](evidence/cases.txt)
- A separate continuous separating-axis oracle uses affine projection intervals for translating triangles at fixed orientation, including coplanar trials. All 1,600 cases agreed, with 249 contacts and 1,351 misses. The maximum absolute contact-fraction error was `6.94e-16` on this fixture. The two-SoftBody response test measured normal velocity changing from `−180` to `+72 m/s` with restitution `0.4`, with zero reported residual in total linear and angular momentum. [Oracle and impulse results](evidence/cases.txt)
- The capacity sweep reports 40 time samples after two warmup calls per row. It includes 60 triangles per body in three scene layouts. It excludes host calls, body integration and LiDAR. The 32-body parallel near-miss scene went from 301,056 narrow-phase tests to zero with temporal pruning. Count pairs as the primary before-and-after measure because the two timing runs had independent scheduler noise. [Spatial baseline](evidence/capacity-before-pruning.csv) · [Filtered measurements](evidence/capacity.csv)

| Synthetic workload | Detector mode | Witnesses | p95 |
| --- | --- | ---: | ---: |
| 32 parallel sweeps | One per face pair | 0 | 0.024 ms |
| 32 bodies in separated pairs | All feature times | 14,880 | 11.01 ms |
| 64 bodies in separated pairs | One per face pair | 8,224 | 14.83 ms |
| 16 bodies converging together | All feature times | 109,472 | 131.15 ms |

These results show why body count alone is insufficient for allocating a frame budget. The converging case exceeded a 60 Hz frame before response or host work. Track active pair and witness counts and give the integration a way to report overload explicitly.

## Remaining limits

- Sweeps use linear point motion and zero geometric thickness. A nonlinear motion source must bound its interpolation error or subdivide. Degenerate features, near-parallel normals and nearly coincident roots remain subject to floating-point tolerances. The oracle covers translations and targeted deforming fixtures. A certified interval narrow phase and larger deforming-geometry data are relevant for further robustness.
- Resolve the earliest valid world event, update the trajectories, and query the remaining interval. Compact duplicate constraints across triangles. Persistent friction and contact, self-collision, rest-state overlap recovery, and fracture response are separate responsibilities.
- Body and face pair counts can grow quadratically in true pileups. After capacity is exceeded, the query continues counting exact witnesses. Reserve a practical budget and treat overflow as an explicit host condition. The synthetic capacity fixture does not characterize RAGE. No game runtime was invoked.
