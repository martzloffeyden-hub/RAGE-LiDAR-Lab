# LiDAR BVH rebuild-rate sweep

The Mission 05 dense scene has 526 instances, with 32 geometry windows in each 20 ms scan. This study varies the share of scans with new catalog identities while holding the scene geometry, sensor path, materials, surface identifiers and firing sequence constant. At a selected scan, each window re-registers an identical copy of the 288-triangle optical panel. The geometry exchange also registers the 32-triangle deforming mesh for the new catalog, accounting for 64 mesh registrations in that scan. The instance tree can also change construction/refit path when the catalog changes. A scan without revisions retains the most recent catalog. Close agreement in this test qualifies a single controlled geometry, and the Mission 05 experiments cover shape-changing local revisions separately.

The four cadences select 0%, 25%, 50% or 100% of scans for a rebuild in all 32 windows. Five warmup scans precede 20 measured scans at each cadence. The five firing phases each occur four times in the measured sequence and receive the same number of revised scans within a cadence. This controls the large difference in work between phases and makes the revision-specific contrasts meaningful. It models bursts of rebuild work, and its results are conditional on this scan schedule.

Each of 24 blocks runs the three Mission 05 corrected kernels: median splitting, SAH on mesh trees, and SAH on mesh and instance trees. The six kernel orders are crossed with four balanced cadence orders. A block matches the same run index, cadence and firing phase across kernels. The runner checks order, mesh registration counts, scan identifiers, output counts, and 64-bit signatures. The signatures cover timestamps, firing instructions, flags, and returned echoes including distance, normal, signal and identity. Some firing phases include flagged results, and one phase has no returns. The kernel work counters are compiled out of the timings.

The local smoke output reproduces all 12 available Mission 05 fixed-catalog signatures and flagged-shot counts from the median kernel. The timing host runs Windows 11 build 26300 on an Intel Core i7-1255U with 10 cores and 12 logical processors. No affinity changes or clock locking were used.

The measurements distinguish input preparation, submission, mesh registration, the geometry stage, native tracing and input-plus-submission elapsed time. Mesh registration is part of the geometry stage. The 20 ms deadline refers to submission. The primary contrast is the median of paired SAH-minus-median submission times. The p95 contrast is the difference of the two marginal p95 values. The interaction estimates the median paired change in the submission contrast relative to the 0% cadence. Percentile intervals use 2,000 resamples of complete blocks within kernel-order strata, preserving every matched row and both treatments. These intervals describe repeatability on one run and host. Phase and revision strata are descriptive comparisons, with no adjustment for multiple comparisons.

## Results

![SAH latency differences and their intervals across four rebuild rates](../../../figures/bvh-cadence.png)

The 24 blocks yielded 7,200 scans, including 5,760 measured scans and 480 measured scans per kernel and cadence. All 25 scan signatures matched for every kernel, cadence and block. The 48 process observations all reported GTA V absent.

| Scans with revisions | Mesh SAH submission, ms [95% interval] | Two-level SAH submission, ms [95% interval] | Two-level SAH p95 submission, ms [95% interval] |
|---|---:|---:|---:|
| 0% | +0.33 [+0.12, +0.69] | −0.41 [−0.87, −0.02] | −1.34 [−6.09, +4.11] |
| 25% | +0.01 [−0.32, +0.41] | −0.65 [−1.04, −0.04] | −3.36 [−6.65, +0.58] |
| 50% | +0.00 [−0.22, +0.30] | +0.12 [−0.31, +0.73] | +0.47 [−4.90, +4.98] |
| 100% | +1.24 [+0.75, +1.94] | +2.47 [+1.94, +2.80] | −0.03 [−5.41, +4.01] |

Two-level SAH reduced median paired submission at 0% and 25%, with a median penalty at 100%. The 50% cadence separates both effects within one schedule. Scans reusing a catalog favored two-level SAH by −0.63 ms [−1.04, −0.24]. Scans revising a catalog favored median splitting by +2.06 ms [+1.55, +2.81] in the same SAH-minus-median subtraction. At 100%, two-level SAH added +0.72 ms [+0.65, +0.78] in paired median mesh registration and saved −0.28 ms [−0.43, −0.20] in native tracing. The paired medians are calculated independently for each timer, so their sum need not equal the median submission contrast.

All four two-level SAH p95 intervals span zero. At 100%, 277 of 480 two-level SAH submissions met 20 ms, compared with 287 for the median. The same schedule changed the two-level submission contrast against the fixed cadence by +2.98 ms [+2.33, +3.70] in the paired interaction. Results support keeping median as the reference while measuring the cost of catalog-change and instance-tree rebuilding on other workloads. They leave the crossover cadence and any general runtime switching rule unresolved.

A separate local audit ran on one thread during the beginning of collection and was suspended as block 2 ended. Recomputing the paired medians from block 3 onward gave −0.48, −0.53, +0.23 and +2.54 ms for two-level SAH at the four cadences. The primary results keep all 24 preplanned blocks and the sensitivity check retains 21.

## Reproduction

Use Windows, Python 3 and MinGW-w64 `g++` on PATH. The runner compiles the three kernels from the frozen source, materializes a modified copy of the Mission 05 timing driver, records compiler inputs and hashes, and checks for GTA V processes on both sides of each block. Supply a new destination. `--smoke` runs one block and checks signatures and instrumentation. `--analyse` uses an existing `samples.csv` and regenerates `summary.json`.

```powershell
python -B rebuild_rate.py NEW_EVIDENCE --source ../source-m05 --sah ../source-m05/sah_partition.inc
python -B rebuild_rate.py NEW_EVIDENCE --analyse
```

`../source-m05` contains the exact files listed under `FILES` in the runner and the frozen `sah_partition.inc`. In the research workspace, omit `--source` and `--sah` to use the original layout. The evidence includes `samples.csv`, `summary.json`, `environment.json`, the build logs, and the before/after process checks. Absolute latency depends on the processor, load, compiler and measurement setup. Collision availability and optical calibration in GTA V require separate tests in the game.
