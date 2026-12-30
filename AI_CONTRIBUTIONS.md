# Research credits

Codex and Claude contributed to the implementation and verification recorded below. The project collaborator defined the offline and story-mode scope and supplied the observation that motivated the convoy study.

## Initial research

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| RAGE static analysis | The static review cross-checked results from REA, Ghidra and Python on separate copies. It covered metadata and fragment layout. | Codex coordinator |
| Offline integration | The Blender fixture, .NET bridge and two-mass suspension model supported the offline package checks. The optional story-mode telemetry adapter has a separate validation plan. | Codex coordinator |
| LiDAR | Time-dependent mesh and pose refits, finite beam sampling, optical attenuation and receiver selection. The regression fixtures include analytic cases, geometric checks and scan timings. | Codex LiDAR agent |
| SoftBody | Continuous triangle contact and solver tests. The Windows x64 build was checked for penetration, momentum and consistency of the exported visual and collision surfaces. | Codex SoftBody agent |
| Convoy | Synthetic rigid-chain model and longitudinal reference, with repeatability checks across chain lengths, solver schedules and contact settings. | Codex convoy agent |

## Hybrid phase

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| Host exchange | Rational clock, exchange solver, mobile SoftBody response and rollback, and the managed bridge. The offline replay checked delayed feedback. | Codex coordinator |
| Mobile contacts | Triangle collision detection across moving bodies, feature manifolds, event enumeration and temporal broad-phase pruning. Independent continuous separating-axis tests served as a check. | Codex mobile contact agent |
| Geometry publication | Double-buffered scene publication, level-of-detail changes and reader backpressure. Timings cover warmed operation and cold catalog switching. | Codex geometry agent |
| RAGE boundary | Public wrapper dispatch checks with REA and Ghidra, an optional Windows managed port and impulse reconstruction calibrated on synthetic fixtures. | Codex RAGE boundary agent |

## Continuation

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| Hybrid solver and packaging | Circular Coulomb projection, persistent planar support, retiming under load, the associated regression fixtures and a rebuilt public package. | Codex coordinator |
| Scan assembly | Atomic scan windows with failure injection, an independent motion oracle and reader and capacity tests. | Codex scan agent |
| Host acknowledgement | Calibrated acknowledgement gate, exercised against the native ledger and a synthetic host. | Codex host acknowledgement agent |
| Fixture observation | Static evidence for managed calls and an observation adapter invoked by the operator. | Codex RAGE asset agent |

## Mission 06

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| Contact collection | The collect-then-sweep method and the independent review of Missions 04–05 informed the Mission 05 kernel. | Claude |
| LiDAR seams and overlaps | T-junction and overlap controls, a rational ray oracle and an experimental world-plane implementation. The source snapshot supports C ABI, native and offline scan replays. | Codex coordinator |
| BVH rebuild cadence | Balanced three-variant replay and paired uncertainty estimates by firing phase and rebuild status. | Codex BVH agent |
| Geometry and timing | Exact geometry witnesses and collision-window guarantees tested under one burst of faults. | Codex geometry and timing agent |
| Independent checks | One LiDAR counterexample checked against raw measurements, reconciliation of the geometry totals and recalculation of BVH timing estimates. | Codex reviewer |

## Mission 07

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| Collector and geometry audit | Tolerant collector study, near-coplanar audit, independent shot recall, triage, self-checks and geometry identity. The package includes corrections made after review. | Claude |
| Independent review | Checks of the seam replay and prediction, triage self-check and geometry identity hashes. The review identified the pair-order gap behind the audit-order check. | Claude reviewer agent |

## Publication of Missions 01–07

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| Historical evidence | Cold-scan, pose, revision, optical and grouped-collision experiments, published with qualified journals, portable replays, measured samples and scoped aggregates. | Codex research and integration |
| Independent audit | Traversal-order counterexamples, the canonical collector prototype and independent BVH and RAGE timing analyses. The original implementation and the Mission 05 attenuation changes have separate credits. | Claude |
| Release checks | Reconciliation of counts by export and by distinct geometry, source fingerprint checks and deterministic comparisons from the public inputs. | Codex publication verification |

## Missions 16–17

| Work | Evidence and deliverables | Credit |
| --- | --- | --- |
| Decompilation decision | Independent entropy, unwind-consistency and RTTI census of the executable against five MSVC controls, plus a plaintext data-layer probe. The decision is documented and reproducible. | Claude |
| High-speed contacts | In-game protocols, runs and analysis of wall, guardrail and car-to-car contacts from 300 to 525 km/h, with the invalid first attempts kept and labelled. | Claude |
| NodeBeam | A soft-body car written from BeamNG's public documentation: core, body shell, vehicle, 37 scenarios, 44 checks, car-to-car crashes, crash calibration with blind speeds, viewer, gap report and an untested BeamNG capture kit. | Claude |

The reports describe the inputs and checks that support each result. Runtime tests remain in the [deferred validation plan](GTA_VALIDATION.md).
