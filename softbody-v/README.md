# SoftBody V 2 · BeamNG-style crashes for GTA V

A ScriptHookVDotNet 3 mod for GTA V Legacy (story mode). Each vehicle, player or NPC, gets a **node-beam cage** at its first crash, in the spirit of BeamNG.drive. A crash becomes a virtual crash of that cage, calibrated on real crash data. The result is rendered in three ways:

- the rigid parts move (bumpers, bonnet, boot, doors);
- the sheet metal is dented to the computed depth;
- glass, latches and hinges break.

GTA keeps its own collisions. The mod never damages the player.

- **Download** · [SoftBody.dll](release/SoftBody.dll) · [SoftBody.ini](release/SoftBody.ini)
- **Source** · [Cage solver](src/CageRules.cs) · [Core solver, panels and settings](src/SoftBodyRules.cs) · [Game script](src/SoftBody.cs) · [67-check test bench](tests/SoftBodyTests.cs)
- **Evidence** · [In-game measurements E7–E9](../in-game/README.md#measured-in-game) · [Research model](../softbody/SOFTBODY.md) · [French guide](README_FR.md)

## Install

1. Install ScriptHookV and ScriptHookVDotNet 3.7 or later.
2. Copy `SoftBody.dll` and `SoftBody.ini` from [release/](release/) into `Grand Theft Auto V\scripts\`.
3. In story mode, press **Ctrl+Alt+S** to switch the mod on or off. Switching it off restores every body to new.

To remove it, delete the two files. Settings live in `SoftBody.ini` and use a decimal point:
- `[Cage] Strength = 1.5` makes cars 50% stronger.
- `[Cage] Enabled = false` falls back to the light v1 panels.
- `[General] Trace = true` writes a detailed `scripts\SoftBody.log`.

## What it borrows from BeamNG

| BeamNG.drive | SoftBody V 2 |
|---|---|
| Vehicle = mass nodes + spring/damper beams (`beamSpring` ~4.3 MN/m, `beamDamp` ~580) | 3 × 7 × 3 cage: 63 nodes, 238 beams, 144 volume tetrahedra; handling mass distributed, engine block at the front |
| A beam deforms past `beamDeform` and breaks past `beamStrength` | Force-limited XPBD plasticity with strain hardening, so plastic work equals yield force × flow; signed-volume floor per tetrahedron |
| Node collisions | GTA keeps collisions; a compliant virtual wall crushes the cage, its footprint probed by async rays (wall, pole, offset, other car), its impulse capped by the chassis Δv actually measured in GTA |
| Flexbody mesh follows nodes | Part bones weighted on the 6 nearest cage nodes; sheet metal dented by `SET_VEHICLE_DAMAGE` in a closed loop up to the cage depth |
| Detaching parts, glass | Latch release (bonnet, boot or door flapping), hinge break (part detached), smashed windows |

**Calibration.** Campbell's crush law: no residual crush below ~8 km/h, ~55 cm at 56 km/h into a rigid wall (NCAP-like). Cabin intrusion is 7–10 cm at 50–56 km/h. The cage also handles four other cases:
- offset crashes;
- poles (the front wraps around);
- side impacts at door height;
- rollovers (roof contact when the car is not upright).

## Measured

**Offline** ([tests/SoftBodyTests.cs](tests/SoftBodyTests.cs), 67 checks):
- **Port of the lab's Python soft-body bench.** It reproduces bit for bit the energy retained (0.146 / 0.361 / 0.596), the −26.43 mm plastic set and the mount rupture.
- **Rigid-wall crush.** 0.05 / 0.17 / 0.50 / 0.86 m at 15 / 30 / 50 / 80 km/h.
- **40% offset crash.** Left 0.93 m, right 0.00 m.
- **Pole crash.** 0.72 m at the centre, 0.03 m at the side.
- **Cost.** The virtual crash costs 0.36 ms per frame.

**In game** (lab bench, Blista into a frozen container, December 5, 2026):

| Crash | Cage front crush | Front bumper (bone) | Sheet metal (max read) | Breakage |
|---|---|---|---|---|
| 15 km/h | 1.8 cm | 0.5 cm | 3.9 cm | none |
| 30 km/h | 21 cm | 12 cm | up to 57 cm at the worst point | none |
| 50 km/h | 41 cm | 31 cm | 45 cm (GTA alone: 8–11 cm) | windscreen, bonnet latch |

Mod cost: median ~0.09 ms per frame. The p95 is 0.66–0.91 ms during the second of denting after a crash, and the worst frame is 2.4 ms.

## Coexisting with other crash mods

While its cage dents the sheet metal, SoftBody V publishes `SoftBody.DentAuthority = true` in the shared AppDomain (`AppDomain.CurrentDomain.SetData`). A crash mod that also calls `SET_VEHICLE_DAMAGE` should skip its own dents while that flag is set, otherwise both mods push the same panels. Measured at 50 km/h with RealCrashV: 69 cm at one corner without the rule, 46 cm with it (SoftBody alone: 41–45 cm). Switching SoftBody off with Ctrl+Alt+S clears the flag.

## Limits

- One cage template (saloon profile) is stretched to each model's bounding box.
- Two-wheelers, boats and aircraft are ignored.
- Sheet metal only moves inward, up to 27 cm per point.
- Dents finish forming about one second after the crash, because of the per-frame budget.
- A 30 km/h rear-end between two cars (about 13 km/h wall-equivalent for each) leaves almost no trace.

## Build

Windows .NET Framework 4.x C# compiler, C# 5, zero warnings:

```powershell
.\BUILD_AND_TEST.ps1 -GameDir 'D:\Games\Grand Theft Auto V'
```

It compiles `SoftBody.dll` against the game's `ScriptHookVDotNet3.dll`, then builds and runs the 67-check bench.
