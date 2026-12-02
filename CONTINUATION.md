# Hybrid continuity and validation

The continuation advances four boundaries using the existing native kernels and the Windows x64 managed bridge. The fixtures run with synthetic assets or a mock host. The game has not been started.

## Planar support and sliding

Use the additive `mw_create_with_support` entry point to enable support with a mobile friction coefficient. Existing `mw_create` callers retain their impact-only behavior. The new `hy_solve_coulomb` entry point projects both tangential components onto a circular friction bound proportional to the solved normal impulse. A separating contact produces zero friction.

The impact path records the orientation of a known planar pair. Later steps rebuild its vertex/face witnesses by projecting the current face vertices. This also handles a small retained overlap that has no new CCD root. The support impulse targets the predicted normal separation, the solver repeats the affected interval, and a second CCD pass checks the corrected path. All changes remain inside the existing step rollback. The fixture reader can inspect reactions from the last successful step.

In the under-load control, impact-only completed one 4 ms step and then reported an unresolved contact. The supported plate ran through a one-second control with a total normal impulse of 29.43 N·s. The oblique friction impulse was 2.70 N·s and the stopping distance was 116.16 mm, checked against discrete Coulomb motion. A separate lift impulse produced no reaction from the old support. [Native controls](hybrid/evidence/world-controls.csv) · [Coulomb projection control](hybrid/evidence/exchange-controls.csv) · [Sequential impulses](https://box2d.org/files/ErinCatto_SequentialImpulses_GDC2006.pdf) · [Contact and friction cones](https://mujoco.readthedocs.io/en/stable/computation/index.html)

The second fixture drops a plate onto a deforming cage that already rests on a floor. A fresh CCD impact interrupted the support prediction. When the remaining impact time fell below the solver's minimum substep, the response used a verified witness at the beginning of that subinterval. Over 100 steps, the fixture resolved three secondary impacts and measured a maximum opposing-surface overlap of 17.914 µm with a 20 µm witness tolerance. A separate invalid command retained the last committed support statistics. [Stack and rollback controls](hybrid/evidence/world-controls.csv)

The planar path uses a known signed side, a geometry proximity check and a bounded lifetime for retained face pairs. General moving curved manifolds, colliders that start in deep unknown overlap, richer friction laws and self-contact still require their own fixtures.

## Atomic LiDAR scans

`ScanTimeline` takes the committed geometry pieces of an entire scan interval and publishes one immutable batch. It generates one firing schedule, assigns shots to half-open windows and verifies continuity and capacities. A failed geometry publication or trace leaves the last scan available to readers even when several earlier windows have already been processed internally.

Ten mobile impacts produced eleven geometry intervals and 5,792 scheduled shots. The 1,561 returned ranges agreed with an independent analytical model within 33 nm. A late-failure fixture verified retry with the same sequence, and four reading threads observed 96 complete publications. The finite-beam warm path stayed at or below 15.73 ms p95 on the measured workloads. The cold rebuilds exceeded the 20 ms window. [Scan contract, workload and raw evidence](continuation/scan/SCAN.md)

## Acknowledged host effects

The new gate compares calibrated world-space velocity and angular-velocity changes with an observed before-and-after sample and a bounded passive contribution. It checks the tick, token, body generation and sample timing. The external solver still confirms its commit explicitly. An unobservable or ambiguous effect after dispatch blocks the token until reconciliation. The bench exercises delayed observations, noise, wrong axes, stale samples, a lost entity and partial delivery. [Acknowledgement protocol and controls](continuation/host/HOST-ACK.md)

## Articulated RAGE observation

The managed wrapper contains a bone-to-fragment-group index lookup. Its bone position reports skeleton geometry. The model and local-area collision readiness queries have distinct public entry points. Shape-test outputs carry entity information without bone or triangle attribution. Use isolated old, new and root rays around one procedural fixture to test movement after pose changes and streaming. The separately compilable observer now rejects stale frame changes, an invalid root basis and a recycled handle with a different model in synthetic tests. [REA trace, compiled observer and deferred comparison](continuation/rage/COLLISION-OBSERVATION.md)

## Research after the initial hybrid package

The offline continuation adds prepared catalogs, shared immutable mesh definitions, four reconstruction cadences and exact collision-window inference with per-lot or burst errors. The isolated optical candidates and report corrections are indexed with the data needed to reproduce each conclusion. [Missions 01–05](continuation/missions-01-05/README.md) · [Mission 06](continuation/mission-06/README.md) · [Mission 07](continuation/mission-07/README.md)

## Reproduce

Run `Verify.cmd` from the package root to build and exercise the offline fixtures. The scan, acknowledgement and RAGE snapshot targets can also be run separately from their component directories. Compile the two managed adapters against a separately acquired SHVDN reference for future work. The native application latency, contact ownership, and collision-volume updates in RAGE remain runtime questions. [Deferred validation](GTA_VALIDATION.md)
