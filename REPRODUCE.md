# Offline reproduction and evidence

The final offline campaign adds replayable collision and impulse captures, an exact-interface component build, paired timings and a real SHVDN pilot build. [Missions 11–15 commands and evidence](continuation/campaign-11-15/README.md#reproduce)

Run from the repository root on Windows x64 with MinGW-w64 and Python on PATH. The baseline C# checks use the .NET Framework x64 compiler. Choose fresh output paths. The original snapshots preserve CRLF where those bytes form part of the evidence fingerprints.

## Run the research kit

```powershell
.\Run-Research.cmd
```

The entry point builds the reference LiDAR kernel and runs the Mission 07 synthetic seam and close-layer probes, the exact collision-window solver, the burst replay and the synthetic geometry audit. Outputs include `lidar/reference/rays.csv`, `lidar/summary.json`, `collision-windows/oracle.json` and `rage-bursts.json`. Pass a fresh output directory as the first argument to choose its location. The individual bench commands below rebuild the experimental variants.

## Main package

```powershell
.\Verify.cmd
```

This exercises the independent optical and deformation controls, C ABI, suspension, simulated host, atomic scan and observation qualification. The runtime checklist is separate. [Deferred GTA V validation](GTA_VALIDATION.md)

Check the manifest with Python. Each entry covers exact file bytes and paths relative to the repository root.

```powershell
python -B -c "import hashlib; from pathlib import Path; rows=[line.split('  ',1) for line in Path('SHA256SUMS.txt').read_text(encoding='utf-8').splitlines()]; bad=[p for h,p in rows if hashlib.sha256(Path(p).read_bytes()).hexdigest()!=h]; assert not bad,bad; print(f'{len(rows)} hashes match')"
```

## Replays from retained inputs

```powershell
$h = 'continuation/missions-01-05'
python -B "$h/time/collision_runs.py" build/replay-04
python -B "$h/time/robustesse.py" build/replay-05
python -B "$h/time/probe_schedule.py" build/schedule-03.json
python -B "$h/claude/rage/solver_fuzz.py"
python -B "$h/claude/rage/rage_audit.py" "$h/time/fixtures.json" build/claude-rage-audit.json
python -B "$h/lidar/kernel05/analyse.py" "$h/lidar/kernel05/evidence" build/lidar05-summary.json
python -B "$h/claude/bvh/latency_audit.py" "$h/lidar/bvh04" build/claude-latency-audit.json
Copy-Item "$h/claude/lidar/audit2" build/claude-order -Recurse
python -B "$h/claude/lidar/summarize_audit.py" build/claude-order
python -B continuation/mission-06/time/burst_guard.py build/burst-results.json
```

The temporal replays consume only the discrete qualified observations and rejection reasons. The raw source batches and export-specific pose data were removed. The Mission 05 result includes fingerprints of its public inputs, which differ from the fingerprints in the original lab. The optical and latency analysis scripts recompute statistics from recorded samples. Claude's original edge script can be run with NumPy installed separately. [Historical evidence and qualifications](continuation/missions-01-05/README.md) · [Independent audit](continuation/missions-01-05/CLAUDE_AUDIT.md)

## Native research candidates

Follow the Mission 06 seam and cadence recipes, plus the Mission 07 seam study. The seam runner builds the C ABI libraries in isolated directories. The latency sweep offers `--smoke` for structural validation. Absolute timing comparisons require the recorded workload and a controlled environment. [Mission 06](continuation/mission-06/README.md) · [Mission 07](continuation/mission-07/README.md)

The historical known-catalog fixture can be rebuilt against the Mission 05 snapshot after the Mission 06 seam command in its report. This runs the structural catalog and rollback controls on that snapshot. Its wall times are a new replay, and the historical timings are available separately.

```powershell
$h = 'continuation/missions-01-05'
$s = (Resolve-Path 'continuation/mission-06/source-m05').Path
$c = (Resolve-Path "$h/lidar/catalog_pressure.cpp").Path
Push-Location build/m06-seams/reference
g++ -std=c++20 -O3 -ffp-contract=off "-I$s" "-I$s/continuation/scan" -include "$s/profile.h" $c "$s/continuation/scan/profiled_scan.cpp" "$s/hybrid/geometry/profiled_geometry.cpp" liblidar_lab.dll.a -o catalog_pressure.exe
.\catalog_pressure.exe catalog-samples.csv first.csv
Pop-Location
```

## Regenerate the figures

The point cloud uses the native synthetic urban benchmark. The charts read versioned CSV-derived JSON for rebuild latency and the rational two-interface sweep. The figure renderer uses Matplotlib.

```powershell
.\lidar\build-and-test.cmd --bench
python -B figures/render.py lidar/build/dense-motion.ply build/figures
```

## Missions 08-10 and the December revision

Use Python 3.12, MinGW-w64 and, for the exact geometry programs, NumPy and SciPy. These commands start from the repository root and use fresh output directories. The managed checks use the Windows x64 .NET Framework compiler.

~~~powershell
$r = 'continuation/revision-2026-12-03'
python -B continuation/mission-08/bench.py build/mission-08
python -B continuation/mission-09/run.py build/mission-09-check --self-check
python -B continuation/mission-10/study.py build/mission-10-check --controls-only
python -B "$r/build_kernel.py" build/certified
python -B "$r/check_kernel.py" build/certified
python -B "$r/dense_replay.py" build/certified build/certified-dense
python -B "$r/junctions.py" build/junctions-check --self-check
python -B "$r/qualify_shape_log.py" build/window-qualification.json
python -B "$r/verify_managed.py" build/managed
~~~

Mission 08 builds the released variants with the same staging helper used by Mission 07. The archived baseline evidence still identifies its original generator and compiler. The checks use 48 paired timing blocks by default. **--blocks 4** verifies the workload and oracle in a shorter run. Keep other local builds and processes quiet during wall-time measurements.

The managed verification defaults to the firing, recorder and physics controls. **--legacy-rules** accepts the original LiDAR rules source for the historical comparison. **--native-abi** accepts the retained LiDAR Core binary for the compiled stub check. **--shvdn3** builds the RAGE telemetry and runs its clock-state checks. **--shvdn3**, **--shvdn2** and **--lemon-ui** together request the full mod build. Pass the corresponding separately held DLL paths. The original managed receipt records the isolated tests and the compilation scope. [Latest report](continuation/revision-2026-12-03/README.md)

## Private corpus replays

The corpus-level run requires the privately retained OBJ and manifest directory as **build/private/exports**, the Mission 05 index as **build/private/mesh-audit.json**, and the retained Mission 07 per-export folders as **build/private/mission-07/evidence-near** and **build/private/mission-07/evidence-triage**. Those folders contain the original CSV and JSON records alongside their aggregates. Use copies from the same historical run. The public release provides the corpus aggregates, analytic fixtures and code.

~~~powershell
python -B continuation/mission-09/run.py build/mission-09
python -B continuation/mission-09/check.py build/mission-09 --library build/mission-09/symmetric.dll
python -B continuation/mission-10/study.py build/mission-10
python -B continuation/revision-2026-12-03/junctions.py build/junctions
~~~

Use the public Mission 08 build before the native portion of Mission 10. The audit verifies the prior index and source signatures before using the corpus. [Public analytic and exact-control results](continuation/mission-09/README.md)

## Static exported geometry

The audit programs and aggregate outputs are public. The articulated range comparison and the full exact and near-coplanar geometry runs require the corresponding separately held input exports. The exact-geometry synthetic self-check runs without those inputs.

```powershell
python -B continuation/mission-06/rage/mesh_junctions.py
```

See the report for the sequence of the near-coplanar audit, independent rays, exclusion triage and geometry identity. The pair-order counterexample bounds the reported recall. [Exact audit](continuation/mission-06/rage/GEOMETRY.md) · [Near-coplanar audit](continuation/mission-07/rage/GEOMETRY.md)

## Missions 16 and 17

The NodeBeam run needs only MinGW-w64 g++ and Python. It rebuilds, runs the 29 checks and the 21 scenarios, and checks determinism. It also rewrites `nodebeam/results/` and `nodebeam/figures/`. On the reference machine (GCC 16.2.0, i7-1255U) the outputs match `nodebeam/results/SHA256SUMS.txt`.

```powershell
python -B nodebeam/tools/run_all.py
python -B nodebeam/tools/calibrate_crash.py nodebeam/bin/nodebeam.exe nodebeam/results/calibration
```

The Mission 16 census reads a local copy of the game, nothing is executed. See [Mission 16](continuation/mission-16/README.md#reproduce) for the control binaries and the optional data-layer probe.

```powershell
python -B rage/static_surface.py build/static-surface.json "<GTA V folder>\GTA5.exe" --control "<GTA V folder>\GFSDK_ShadowLib.win64.dll" --control C:\Windows\System32\kernel32.dll
```
