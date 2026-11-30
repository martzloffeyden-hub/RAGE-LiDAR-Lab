# Atomic LiDAR scan batches

The C++20 scanner consumes a block of committed physics geometry windows and exposes one immutable scan. It keeps the two native geometry slots warm across good batches. The slots stay private while the scanner works through the windows. Readers hold the completed shots, results and slice index without holding a geometry slot.

## Contract

1. Create one `ScanTimeline` per sensor epoch. Submit sequence 1 first and increment by one after each successful submission. Every later batch starts exactly at the previous committed end. All sensor poses and geometry vertices use the same simulation clock and world frame.
2. Supply the complete half-open interval and an ordered `ScanWindow` for each consecutive pair of committed physics endpoints. A window includes the existing `GeometryFrame`, its catalog and the sensor's endpoint poses. Keep the borrowed spans and their values stable until `submit` returns. Slice endpoints can change topology or pose abruptly. Supply the correct state on each side when that is intentional.
3. Pass finite-beam receiver parameters and an admission budget. A single schedule defines shot times and IDs for the full interval. A shot exactly at the boundary goes in the later slice. A slice with zero shots is retained and its geometry and pose are validated. The scanner preserves contact and echo limit flags from the receiver.
4. Call `latest()` to acquire the last committed result. The method is safe alongside a writer, and each held result remains immutable. If a native geometry or ray failure happens mid-batch, the previous result stays visible. On failure after staging starts, the private geometry cache is discarded so the exact next sequence and interval can be retried. Allocation failure is returned as the native out-of-memory code. Budget and coverage failures occur before touching the warm cache.

`SCAN_COVERAGE` indicates a gap, duplicate interior slice or missing sequence. `SCAN_STALE` indicates an already committed sequence or a start time behind the last commit. `SCAN_BUDGET` reports the maximum accepted windows, shots, instance samples and motion vertex samples. The fourth limit includes one unit per motion record in addition to the supplied start and end vertices. `SCAN_INVALID_RAY` aborts on an invalid ray or a ray outside the native snapshot. Geometry and optical validation statuses keep their native values.

## Run on Windows x64

Build the surrounding offline LiDAR and mobile world components first. Run `Build-Scan.cmd` in this directory with MinGW-w64 GCC and `ar` on the path. It builds the scanner into `build/libscan_batch.a`, links and exercises `build/ScanBench.exe`, and writes the two CSVs under `build`. The benchmark runs entirely offline.

The benchmark checks exact ownership at 2,304 ns, gaps and overlaps, a late failure after three slices, exact finite-beam replay, a zero-firing interval, the high end of the unsigned clock and 96 batches with four concurrent readers. The moving-world fixture contains 20 SoftBody triangles and ten distinct impacts. It emits 5,792 shots over 11 windows. An independent analytic trajectory and ray/triangle test agrees on all hit states and 1,561 returns. The largest range error is 32.4 nm. This measures a synthetic scene with known geometry. [Deterministic controls](evidence/scan-controls.csv)

The scale fixture uses 18,440 unique triangles and 56 instances, eight of which deform. The finite beam traces one 20 ms schedule per batch on a single tracing lane. The warm path reuses both private slots across batches. The cold control creates a new scanner per batch and already reuses its slots within that batch. The code alternates test order and compares all return identities, distances and strengths on both paths.

| Geometry windows per batch | Warm p95 | Cold p95 |
| ---: | ---: | ---: |
| 4 | 11.84 ms | 23.61 ms |
| 12 | 13.99 ms | 28.05 ms |
| 32 | 12.96 ms | 29.54 ms |

The timings cover 24 measured batches after four warm-ups per case. Warm publication required no native mesh rebuilds. The cold control built 432 mesh entries per case. A second build reproduced the control CSV byte for byte. Across both timing runs, all warm p95 values were within 15.73 ms, while all cold p95 values exceeded the 20 ms scan window. A retry following a late failure incurs cold construction. Capacity is workload-specific and excludes game work. [Timing data](evidence/scan-capacity.csv)

The limits bound admitted batch sizes. The caller checks catalog sizes against memory and cold-compilation budgets. Consumer queues manage retention of scan generations. Motion between physics samples still depends on the producer's geometry envelope. Native RAGE colliders and timing require a separate runtime test.
