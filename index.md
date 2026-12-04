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

Everything runs offline on Windows x64, from source, with the fixtures shipped in the repository.

## Why it is different

Most GTA V sensor projects ship a dataset or a plugin. This lab ships the measurement: each claim in the documentation is tied to a fixture, a test and a data file, so a number can be re-derived rather than trusted. The code and the fixtures are MIT licensed.

## Start here

- [Repository and source code](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab)
- [Download the complete lab (ZIP)](https://github.com/martzloffeyden-hub/RAGE-LiDAR-Lab/archive/refs/heads/main.zip)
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
