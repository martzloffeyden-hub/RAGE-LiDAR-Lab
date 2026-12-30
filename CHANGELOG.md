# Changelog

## 2026-12-30 — High-speed contacts measured in game

- Published the December 13 runs: 32 folders with reports, analyses and journals, including the failed first attempts and their notes. [Results](in-game/README.md#high-speed-contacts-december-13-2026)
- Added the `vitesse_choc` and `glissiere` protocols and their in-game agent code to the bench.

## 2026-12-22 — NodeBeam, second body

- Rebuilt the car body: 474 nodes and 2,588 beams with doors, pillars, glass and solid crushed metal. The crush now follows Campbell's law within about 4 % at eight speeds, two of them blind; a pole digs a pocket instead of pushing the front back flat, and the footwell gives way at high speed. [Results](nodebeam/README.md#results)
- Added car-to-car crashes through closed skins that conserve momentum: head-on, offset, rear-end and side impacts, with rear and side stiffness checked against NHTSA categories.
- Added anti-roll bars, ABS, sliding friction and speed-independent tyre losses. The yaw response went from 0.42 to 0.18 s and rolling resistance no longer grows with speed.
- Fixed a tie rod that straightened itself after a crash, and three errors in the energy books. Booked and measured losses now agree within 1.4 % in the 17 crash scenarios. [Checks](nodebeam/GAP_REPORT.md#7-checks-that-tried-to-invalidate-the-results)
- The viewer now replays both cars of a collision.

## 2026-12-06 — Missions 16 and 17

- Measured the static surface of GTA V Legacy 1.0.3889.0: both code sections are ciphertext on disk (1 of 90,719 prologues consistent, against 97–99.4 % in five MSVC controls), RTTI is stripped, and the data layer is plaintext. Decided to stop decompiling. [Mission 16](continuation/mission-16/README.md)
- Added NodeBeam, a node-beam soft-body car written from BeamNG's public documentation. It ships 29 unit checks, 21 scenarios, a crash calibration with hold-out speeds, a bit-for-bit determinism check, a 3D replay viewer, a gap report and an untested BeamNG capture kit. [Mission 17](nodebeam/README.md)

## 2026-12-05 — In-game validation and SoftBody V 2

- Ran the story-mode pilot inside GTA V with an automated bench: a C# agent driven from Python, frame-by-frame protocols and recorded verdicts. [In-game results](in-game/README.md)
- Measured the async shape-test reserve, pose timing, impulse units and the 1/60 s gain anomaly, the streamed collision range, per-instance bone poses and the `SET_VEHICLE_DAMAGE` response law.
- Published SoftBody V 2, a playable BeamNG-style crash mod. It uses a node-beam cage calibrated on Campbell's crush law and drives bones, sheet-metal dents and breakage. It ships with 67 offline checks and in-game verification. [Mod guide](softbody-v/README.md)

## 2026-12-04 — Missions 11–15

- Added clock-qualified paired shape-test logging and a trace reducer with explicit snapshot ambiguity.
- Added registered original fragments with a visual LOD marker and a discriminating ray deck.
- Hardened acknowledgement against expired and contradictory host observations.
- Added the connected-interface kernel, paired costs and a replay through the SoftBody geometry exchange.
- Staged the story-mode validation pilot and closed the offline campaign. [Reports and evidence](continuation/campaign-11-15/README.md)

## 2026-12-03 - Missions 08–10 and the December revision

- Publish the dense LiDAR timings, symmetric near-coplanar audit and exact contact and rigid-identity findings.
- Add a certified native collector with a public replay of the equal-range and close-layer witnesses. Retain the mixed edge and plane order counterexample.
- Publish exact T-junction subdivision controls, managed timing and capture fixes, and a RAGE probe with separate game and host clocks.
- Add self-checks for the new experiments and document the inputs needed for full corpus and runtime reproduction.

## 2026-12-02 — Public research update through Mission 07

- Publish the earlier cold-scan, articulated-fixture, prepared-catalog and mesh-sharing benchmarks with scoped evidence and replay instructions.
- Include the exact transition and per-lot error solvers, the Mission 06 burst model and Claude’s independent optical, latency and timing counterexamples.
- Record the Mission 07 geometry-identity correction beside the historical Mission 06 counts and retain the off-lattice, false-merge and pair-order failures.
- Add a Windows entry point that builds LiDAR V and regenerates optical and collision-window evidence from a clean clone.
- Add a rendered native LiDAR point cloud and two benchmark figures with a data-driven renderer.
- Verify exact source and evidence hashes and document the parts of the static export audit that require separately held inputs.

## 2026-12-02 — Mission 07

- Add the tolerant (hybrid) LiDAR interface collector study: ten fixtures across five kernels and two APIs, plus an exact two-layer sweep that predicts every false merge.
- Add the near-coplanar audit of the RAGE exports, the brute-force shot recall, the stage-by-stage triage of unrecorded overlaps and its self-checks.
- Correct the Mission 06 headline geometry counts for one duplicated optical geometry. The Mission 06 files are unchanged.

## 2026-12-02 — Mission 06

- Add reproducible LiDAR controls for T junctions, coplanar overlap, translated instances and distinct close layers. Include the experimental local- and world-plane variants and their counterexamples.
- Add the paired median-versus-SAH benchmark across four mesh reconstruction rates, with complete paired sample data, phase analysis and a sensitivity check.
- Add exact geometry checks and corpus aggregates for coplanar positive-area overlap and T vertices on the previously audited RAGE exports.
- Extend the collision-window model to one contiguous burst of errors. Record an exhaustive oracle, a failed schedule and the limits of the guarantee.
- Include the source snapshot needed for the Mission 05 kernel and update offline reproduction and file integrity records.

## Published baseline

- Added the initial offline LiDAR, SoftBody, hybrid integration, suspension and RAGE boundary studies. [Initial public commit](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/commit/0b6bc2481e50a4468256be3c0da788619eeb4f35)
