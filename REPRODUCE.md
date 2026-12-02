# Offline reproduction and evidence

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

## Static exported geometry

The audit programs and aggregate outputs are public. The articulated range comparison and the full exact and near-coplanar geometry runs require the corresponding separately held input exports. The exact-geometry synthetic self-check runs without those inputs.

```powershell
python -B continuation/mission-06/rage/mesh_junctions.py
```

See the report for the sequence of the near-coplanar audit, independent rays, exclusion triage and geometry identity. The pair-order counterexample bounds the reported recall. [Exact audit](continuation/mission-06/rage/GEOMETRY.md) · [Near-coplanar audit](continuation/mission-07/rage/GEOMETRY.md)
