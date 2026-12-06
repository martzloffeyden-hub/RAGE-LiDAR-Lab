# BeamNG capture kit (untested)

[capture_beamng.py](capture_beamng.py) replays the NodeBeam scenarios inside BeamNG with BeamNG's own Ibishu Covet. It writes one JSON per scenario into `../reference/beamng_captures/`, using the prototype's metric names. [tools/run_all.py](../tools/run_all.py) reads that folder and adds a "BeamNG capture" row per shared metric to the gap table.

**Status: never run.** No BeamNG installation was available to the lab. The ingestion path in `run_all.py` was exercised with an in-memory record. The capture script compiles but has not been executed. Expect to adjust it to the installed BeamNGpy version (sensor names, `set_velocity`, IMU polling).

## Requirements

- BeamNG.tech (free research licence on application) or a BeamNG.drive build that accepts BeamNGpy connections.
- `pip install beamngpy` matching the BeamNG version.
- The part-config path of the Covet 1.5 DXi manual configuration in that BeamNG version.

## Use

```powershell
python nodebeam/beamng-capture/capture_beamng.py --home "<BeamNG folder>" --config vehicles/covet/<config>.pc
python -B nodebeam/tools/run_all.py
```

## Protocol

| Scenario | BeamNG setup | Metrics written |
|---|---|---|
| `wall_15kmh` … `wall_80kmh` | Covet on `smallgrid`, a static procedural cube 20 m ahead, initial velocity set, 3 s at 2 kHz then brakes | `crush_residual_m` (bounding-box shortening), `restitution` (rebound velocity / impact velocity), unfiltered IMU peak |
| `accel` | Full throttle from rest, automatic shifting by BeamNG | `t_0_100kmh_s`, `v_max_kmh` |

**Known weak point.** BeamNG's bounding box measures the whole body, while NodeBeam measures bumper face to B-pillar. Before treating the comparison as exact, check both on one crash, for example with BeamNG's node positions.
