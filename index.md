---
layout: default
title: RAGE-LiDAR-Lab — simulate a LiDAR in GTA V
description: A reproducible research lab for synthetic LiDAR, deformable vehicle physics and collision measurement inside GTA V and the Rockstar Advanced Game Engine (RAGE). MIT licensed.
---

# RAGE-LiDAR-Lab

**RAGE-LiDAR-Lab is a research lab that simulates LiDAR sensors and vehicle physics inside Grand Theft Auto V, using the game's own RAGE engine and collision world.** It exists for one reason: a game engine renders a convincing picture, but rendering is not measuring. This project turns GTA V into a bench where a synthetic LiDAR sweep, a deforming chassis and a collision are produced, written to disk and checked against fixtures you can re-run.

If you searched for how to simulate a LiDAR in GTA V, export a point cloud from the game, or get reproducible numbers out of the RAGE engine, this page is the entry point.

## What you can run

- **Synthetic LiDAR on moving triangle meshes** — a sweep is cast against the game's collision geometry, including targets that move between shots.
- **Deformable vehicle physics** — a chassis that bends and crumples, instead of a rigid box sliding on a plane.
- **Continuous collision detection** — the moment of contact is resolved between frames, not at the next frame boundary.
- **Hybrid coupling** — the lab drives a simulated physics host, so the same scene can run with or without the game attached.

- **Measured inside GTA V** — on December 5, 2026 an automated bench ran the experiments in the live game: shape-test admission, pose timing, impulse units, streamed collision range, bone poses and native deformation.
- **NodeBeam, a BeamNG-style soft-body car you can measure** — written from BeamNG's public documentation, 21 reproducible crash, suspension and driving scenarios, with an honest gap report.
- **SoftBody V 2, a playable BeamNG-style crash mod** — a node-beam cage per car, calibrated on real crash data, that crushes the bodywork, dents the sheet metal and breaks glass, latches and hinges.

The offline checks run on Windows x64, from source, with the fixtures shipped in the repository. The in-game bench and the mod need GTA V Legacy in story mode with ScriptHookVDotNet 3.

## Why it is different

Most GTA V sensor projects ship a dataset or a plugin. This lab ships the measurement: each claim in the documentation is tied to a fixture, a test and a data file, so a number can be re-derived rather than trusted. The code and the fixtures are MIT licensed.

## Start here

- [Repository and source code](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab)
- [Download the complete lab (ZIP)](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/archive/refs/heads/main.zip)
- [SoftBody V 2: BeamNG-style crashes for GTA V (download and guide)](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/blob/main/softbody-v/README.md)
- [NodeBeam soft-body prototype and gap report, December 6, 2026](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/blob/main/nodebeam/README.md)
- [In-game validation results, December 5, 2026](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/blob/main/in-game/README.md)
- [Versioned offline campaign (release)](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/releases/tag/offline-missions-01-15)
- [Playable counterpart: GTA-LIDAR](https://github.com/martzloffeyden-hub/GTA-LIDAR) — the in-game mod that puts seven industrial LiDAR sensors in the story mode and exports PCD, PLY and TUM files.

## Related work

- **PreSIL** (Hurl et al., 2019) — a synthetic image and LiDAR dataset captured in GTA V for autonomous-driving perception.
- **LiDAR-GTA-V** — a plugin that exports a labelled point cloud from the game world.
- **A-virtual-LiDAR-for-DeepGTAV** — an early virtual LiDAR for the DeepGTAV driving platform, since deprecated.

The point is not to replace them. It is to publish the numbers behind a claim in a form that can be re-run.

## Licence and scope

MIT. Independent research project, not affiliated with Rockstar Games or Take-Two Interactive. No game assets are redistributed: the `.yft` and `.ytyp` files under the campaign fixtures are synthetic and produced by this lab.

*Projet de recherche indépendant sur GTA V et le moteur RAGE : LiDAR synthétique, physique de véhicule déformable et mesure des collisions, avec des résultats reproductibles hors ligne.*
