# Deferred story-mode validation

> **Status, December 5, 2026:** this pilot ran in GTA V. The measured answers are in [in-game/README.md](in-game/README.md), and the questions still open are listed there.


Start with the staged Mission 15 protocol. It provides fixed-ray capture, original GEN8 fixtures with registration resources, impulse and sham measurements, and explicit acceptance checks. This page retains the earlier rationale and integration details. [Story-mode pilot](continuation/campaign-11-15/mission-15.md)

These tests require a separate future, explicitly permitted story-mode session on disposable resources. Match the game edition, executable build, SHVDN assembly and native DLL architecture, and record that tuple before interpreting telemetry. Keep copies of the stable mods, use original procedural test assets and remove the test setup afterwards. The offline workflow never invokes this procedure.

## 1. Read-only shape probe

Build the optional adapter with a locally acquired x64 ScriptHookVDotNet3.dll reference. The command writes a managed DLL to the adapter's local bin directory. Loading the script starts no measurement. The build check used SHVDN assembly version 3.7.0.188. The future session supplies a compatible runtime separately.

```powershell
.\rage-adapter\Build-RageBoundaryProbe.cmd "<path to ScriptHookVDotNet3.dll>"
```

In the future session, aim a steady gameplay camera at the test target and trigger Shift+F9. The probe submits up to twelve pairs of asynchronous 30 m line tests, with identical endpoints within each pair and four requests at most in flight. It records admission, status, result geometry, material, and the ignored and returned handles. The revised CSV brackets submission and polling with script ticks, RAGE frame count, game milliseconds and host ticks. After 120 script ticks in pending it stops submitting and continues reading. At 360 ticks it reports a still-pending handle as unresolved.

A pending poll times result availability. A ready result establishes availability by the end of its read. The query window starts before submission. Separately calibrate when the engine sampled the collision geometry and how old that geometry was. The public oracle demonstrates why a pending poll cannot supply an execution lower bound. [Probe and qualification](continuation/revision-2026-12-03/README.md)

Repeat on a flat wall, glass in front of an opaque wall, a static prop, a stationary vehicle and a moving procedural target. Start in a location with known geometry and repeat after streaming out and back. Compare distances from the recorded ray inputs to the separate render and collision paths. Record p50, p95 and p99 completion latency and the fractions of `Ready`, `NonExistent`, `RequestFailed` and `PendingAtLimit`. Verify material and hit identifiers on accepted results in the specific wrapper version. A larger range or concurrency sweep requires its own controlled run. The four-handle probe provides low-load behavior only.

Record the issue, last pending poll and completed read separately for each ray. Retain the hit entity, the pose and catalog generation, the completion status, and controls for collision availability. A completed batch can still span several execution frames. Estimate bounds on window width, ambiguous signs, shared failures and consecutive corrupt issue frames before applying either temporal model. The static export audits supply geometric hypotheses for the controls. [Temporal evidence](continuation/missions-01-05/README.md#collision-windows-and-export-topology) · [Burst assumptions](continuation/mission-06/time/BURSTS.md)

## 2. LiDAR sensor calibration and integration

1. For the optical model, use independently measured planar target data at known ranges, angles and illumination. Fit noise, dropout and power from one split and retain another for evaluation. Use an opaque split edge, a transmitted surface and two targets separated by the selected receiver resolution. Measure false returns, missing echoes, range bias and intensity residuals.
2. In the game fixture, align a single timestamped sensor with three known target transforms. Gate validation on agreement with the offline render and collision queries within a tolerance established from the actual asset quantization and game pose jitter. Report failures by surface, distance and motion.
3. Exercise moving and deforming fixtures at expected angular and linear velocities. Compare whole-frame interpolation against piecewise physics endpoints near a sharp change in motion. Choose performance presets only after measuring CPU time for pose capture, mesh updates, ray tracing and publication together.

## 3. SoftBody integration

1. Spawn a procedural asset with two original bones and two separately bound collision proxies. Mark reference points on both render parts. Pose the child slowly in empty space and compare transform samples, render positions and approach rays on the root and child. Repeat across orientations and distances from the origin.
2. If only the render geometry moves, keep the soft collision authoritative inside the lab solver. If the proxy follows the public pose operation, test a low-speed contact and broad-phase refresh before using the pathway for gameplay. Test both split and rebuilt proxies when LOD or streaming changes.
3. Validate one-way drive following on level ground, then a wheel drop, then an oblique low-speed impact. Record chassis and wheel pose, relative contact speed, penetration, CPU budget, residual deformation and recovery. Compare visual and collision surfaces with the same frame ID.
4. After those gates, test feedback with one owner for each degree of freedom. Log applied impulse and momentum change, suppress duplicated native contact forces and test disengagement and restoration of stock behavior. Leave multi-vehicle coupling, fracture and wheel-specific feedback behind independent checks.

Use the stock collision behavior as the baseline until the asset test verifies a way to move or replace it. [SHVDN source and version guidance](https://github.com/scripthookvdotnet/scripthookvdotnet) · [CitizenFX shape test definitions](https://github.com/citizenfx/natives/tree/master/SHAPETEST)

## 4. Hybrid host gates

1. Check the public port against the future build tuple and get read-only poses, timestamps, entity generation and linear and angular velocity for the procedural body. Measure sample latency over several game frames and streaming cycles.
2. In an isolated session, apply one bounded impulse at a time and use a no-command trajectory as a control. Use symmetric offsets to recover a reference-to-COM vector and linear and angular gain, then evaluate held-out offsets. The calibration and fake port are already runnable offline. Record any missing acknowledgement or partial dispatch before issuing further actuation. [Wrench port and calibration](hybrid/rage/RAGE-HOST.md)
3. Separately test pair suppression. In the first pass, preserve native contact ownership and compare observed normal impulses with passive external estimates. In the next pass, permit external ownership of one pair only after demonstrating the inhibition window, reset, shape queries and contact broad-phase behavior.
4. Start a coupled run with one pending transaction and hard impulse budgets. Compare host and external momentum using the same event time. Include forced loss of identity and both success and ambiguous write outcomes. If reconciliation fails, suspend the feedback and keep the observer running.
5. Measure end-to-end p50, p95 and p99 by stage with physics, geometry and sensors active together. Record missed windows, queued acknowledgements, contact caps, pinned views and topology swaps. Increase scene density and coupling gain only after the previous workload passes.

The continuation provides the calibrated [acknowledgement gate](continuation/host/HOST-ACK.md) and a compiled [articulated observation probe](continuation/rage/COLLISION-OBSERVATION.md). Use the latter to validate root and child ray pairs before feeding a native geometry observation into the coupling.
