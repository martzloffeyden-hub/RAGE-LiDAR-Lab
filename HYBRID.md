# Hybrid simulation foundation

The final offline campaign exercises the connected-interface kernel through the deformable geometry exchange and verifies a stricter acknowledgement gate. [Native response](continuation/campaign-11-15/mission-13.md) · [Hybrid verification](continuation/campaign-11-15/mission-14.md)

The [continuation](CONTINUATION.md) adds persistent planar support, whole-scan publication and a host acknowledgement gate to these contracts.

The host supplies observed rigid motion and can accept an impulse request. External solvers own their deformable state. Geometry consumers use immutable, time-stamped frames. The executable fixtures cover each boundary and a path from a mock host through two mobile SoftBody instances to time-sliced LiDAR. GTA V integration remains a separate runtime test.

```mermaid
flowchart LR
    H[Host pose and velocity] --> E[Clock and impulse solve]
    S[SoftBody state] --> E
    E -->|Linear and angular impulse| H
    E -->|Weighted node impulses| S
    S --> C[Continuous mobile contacts]
    C -->|Time of impact and contact manifold| S
    S -->|Committed surface intervals| G[Geometry publisher]
    H -->|Rigid pose intervals| G
    G --> L[LiDAR and collision queries]
```

## Ownership and exchange

| Boundary | Entry point | Evidence |
| --- | --- | --- |
| Rigid host and impulse adapter | [RageEntityPort.cs](hybrid/rage/RageEntityPort.cs) | Managed wrapper compiled against SHVDN. Fake entity tests cover offsets, partial dispatch and identity checks. REA and Ghidra identify the public call path down to the ScriptHook exports. [Static and bench report](hybrid/rage/RAGE-HOST.md) |
| Clock and constraint solve | [hybrid_exchange.h](hybrid/coupling/hybrid_exchange.h) | C17 header, Windows x64 library, C++ suite and a .NET probe. The solver accepts rigid degrees of freedom, nodes or weighted combinations of either. [Native and managed controls](hybrid/evidence/exchange-controls.csv) · [P/Invoke round-trip](hybrid/evidence/managed-host.csv) |
| Mobile deformable world | [mobile_world.h](hybrid/world/mobile_world.h) | One isolated SoftBody implementation per body, step-boundary external impulses, roll back on failed steps, and owned render and collision frames. [World controls](hybrid/evidence/world-controls.csv) |
| Geometry consumers | [geometry_exchange.h](hybrid/geometry/geometry_exchange.h) | Optical and collision layers change together. Old views remain usable, and backpressure keeps a writer from overwriting pinned scenes. [LOD, failure and concurrent-reader report](hybrid/geometry/GEOMETRY.md) |

Use one owner for each simulated degree of freedom. RAGE owns rigid transforms until an explicit standalone fixture is given to the external world. The exchange solver computes a wrench in world SI units and reports residuals and saturated rows. For a contact, the same world witness and opposite linear impulses preserve total angular momentum for the ideal system. Joint rows may use different anchors. Each active degree of freedom has one ID and a nonzero generation. Nodes carry no inverse rotational inertia. Rigid bodies supply measured inverse mass and principal inverse inertia in the supplied quaternion frame.

Each pair has one contact authority. Use the solver's observe-only mode when native contacts remain active. A verified pair filter is required before external response takes over that pair. Treat RAGE's one-frame collision-filter call as an experiment until the exact callback scope and duration are measured. Keep game-native calls on the supported host thread.

## Scheduling and failure states

The clock uses `epoch + floor(tick * 1e9 / frequency)` with integer arithmetic. The 240 Hz test advances 20,736,000 deadlines over 24 hours without phase drift. The caller supplies a timestamped host sample for the exact step beginning and receives a monotone token. Observe and prepare do not apply impulses. Apply the batch at most once and acknowledge only after verifying both participants. A definite rejection leaves the same time slot available with a new token. A partial or uncertain side effect retires the token and stops new exchanges. Resume after reconciling both participants and accounting for discarded windows.

For a host with asynchronous, void impulse calls, a dispatch result alone cannot confirm application. Capture fresh motion, establish a calibrated response and retain one outstanding batch while waiting for verification. A host sample may need resampling or a new clock epoch when game ticks are irregular. Fast-forwarding a private solver with a reused, stale host pose is outside this contract.

The native mock host and the actual external solver transferred 12 N·s from host to body and 2 N·s back to the host when the external body received its own impulse. Their momentum residual was below `2e-12 N·s` over 480 fixed steps. The C# probe marshaled an off-centre command of −2 N·s and 4 N·m·s, then injected a transport failure after a possible side effect. The native clock refused a retry. [Native controls](hybrid/evidence/exchange-controls.csv) · [Managed controls](hybrid/evidence/managed-host.csv)

### Delayed feedback

The two-mass latency fixture conserves total linear momentum. Nevertheless, issuing a full gain correction every tick with a two-tick delay amplified kinetic energy by more than 50 million times over 64 steps. With one tick of delay the relative velocity continued oscillating. A single in-flight batch removed the test's initial relative velocity once the batch arrived, including at four ticks of delay. A gain of 0.25 bounded peak energy in this linear fixture and left 0.043 m/s relative speed at four ticks. These are controls for a free two-mass model. Nonlinear contacts, gains and lag jitter need their own measurements before a host policy can be tuned. [Latency sweep](hybrid/evidence/exchange-latency.csv)

## Mobile collision and shared geometry

1. Checkpoint the committed state of each SoftBody, including beam rest lengths, break state and CCD diagnostics. Apply an external command batch at the window boundary and speculatively step the same solver to the end of the interval.
2. Search swept collision meshes for all relevant vertex/face and edge/edge roots. The earliest simultaneous witnesses form the active contact manifold. Use per-vertex binding weights to distribute their impulses to the simulation nodes. Immediately recurring contacts reuse a recorded normal from the same face pair. An initially closing overlap without a side history is refused.
3. Restore the speculative step, advance to the candidate impact and compare the actual witnesses. Split and retry when the predicted trajectory and witness positions diverge. Per-window limits cap admitted CCD work, trial count and responses. A failure preserves the previous clock, beam state and geometry history.
4. Publish the committed subintervals across impacts. Use the same mesh frame and stable asset IDs for rendered and collision surfaces while preserving both geometries. Once the view is published, sensor workers see a single generation of both layers. Carry out topology or LOD transitions at a frame boundary.

Two mobile plates collide at 10 ms with exactly 36 N·s in the fixture's symmetric impulse activity metric and finish at −4 and +2 m/s. A three-body simultaneous impact conserves linear momentum within `2e-15 N·s`. A further test exchanges a wrench with the mock host and applies the external node impulses to the mobile world. Its collision shifts from 10 to 15 ms and its invalid command-batch control leaves the prior state intact. With the deformed three-beam plates, the world resolves eleven events and uses adaptive retries while retaining sub-piconewton-second momentum balance in the x direction. [Physics and rollback evidence](hybrid/evidence/world-controls.csv)

The optical and collision queries agree on both sides of the controlled impact. Collapsing its interval to two endpoints shifts the post-impact LiDAR sample by 30 mm. The committed piecewise geometry matches the analytical distance. Removing one early contact per pair allows a later collision on another vertex of the same pair to remain visible to the solver. [CCD fixtures](hybrid/contacts/MOBILE_CONTACTS.md) · [LiDAR and world fixture](hybrid/world/world_bench.cpp)

## Scaling and unresolved physics

Engine admission should budget collision work as well as accepted witnesses. Without a limit, the all-events mode on a converging synthetic cluster of 16 bodies required 109,472 witnesses and around 131 ms p95. The limited API counts validation vertices and faces, sweep-axis comparisons, BVH pair visits and narrow-phase candidates. Exceeding the remaining budget or the witness buffer returns no usable result. It deliberately avoids computing the exact full witness count on that path. The bound is on primitive work. Allocation, trial solver, rendering, scheduling and native overhead require separate wall-time budgets. [CCD capacity](hybrid/contacts/evidence/capacity.csv)

The coupled-stack benchmark measures a world step, two geometry publications and actual scheduled single-ray LiDAR in each 20 ms simulation window. Each world contains separated pairs of three-node plates with one triangle per collision surface. All pairs collide at the same time. At 256 bodies, 40 measured windows produced 231,481 shots. The combined p95 was 5.77 ms, including 3.47 ms p95 of physics, 1.14 ms p95 of geometry and 1.48 ms p95 of rays on one host. The total percentile is measured directly. The fixture excludes construction of the SoftBody instances and game work. Collision probe distances and split shot counts are checked in every run. [Coupled-stack capacity](hybrid/evidence/stack-capacity.csv) · [World-only capacity](hybrid/evidence/world-capacity.csv)

The geometry benchmark exercises larger synthetic meshes on a separate workload. At 1,024 rigid and 48 deformable instances, warm publication and query p95 was 8.87 ms. The two cold slots took 84.6 and 99.5 ms. Prepare replacement catalogs away from the active frame deadline. [Geometry capacity](hybrid/geometry/evidence/geometry-bench.csv)

The contact detector is continuous for linearly moving vertices. The world uses chords between discrete SoftBody predictions. Subdivision around observed contacts reduces timing error. A nonlinear surface can still cross and return between sampled states. This requires regular substeps or a certified motion envelope on more demanding cases. Dense self-contact, resting and coplanar manifolds, moving-contact friction, tire contact, and deformation-driven topology changes need separate treatment. An impact may change velocities several times within a vehicle tick and consume more solver work than the final sample count suggests.

Moving the external collision geometry is verified. Whether an in-game pose operation moves a RAGE collider, refreshes its broad phase or alters damage and contact authority remains unverified. Run isolated, staged tests in the order in the [deferred validation plan](GTA_VALIDATION.md).

## Add another subsystem

Use the existing boundary closest to its inputs. A sensor consumes a `GeometryView` and its stamp. A force-producing solver supplies a stable degree of freedom or adds a row with normalized weights, its own calibrated state and an explicit authority. A simulator whose internal state can be rolled back may stage an input batch and expose committed frames after success. A host that cannot roll back must acknowledge effects or enter the uncertain state. Keep generation changes and clock reconciliation outside the per-ray and per-primitive loops.
