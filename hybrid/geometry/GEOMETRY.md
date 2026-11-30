# Geometry snapshot exchange

The C++20 exchange publishes optical and collision scenes under one generation and one time window. A consumer tracing one layer can inspect the other layer through the same view. Both layers use the existing LiDAR C ABI for geometry, refit and ray intersection. The collision view represents the external proxy geometry and its ray distances.

## Build and reproduce

Build the native LiDAR and SoftBody DLLs first. Then run the following commands from this directory on a Windows x64 system with MinGW-w64 and Python on PATH.

```powershell
.\build-and-test.cmd
.\build-and-test.cmd --bench
python .\validate_geometry_bench.py .\build\geometry-bench.csv
```

The local build produces `build/libgeometry_exchange.a` and `build/geometry_checks.exe`. The library links against LiDAR. The executable links against both native cores to verify the endpoint mapping. The build used GCC 16.2.0 and checks warnings as errors. [Raw windows](evidence/geometry-bench.csv) · [Run transcript](evidence/geometry-bench.txt) · [Independent CSV validation](evidence/geometry-validation.json)

## Producer and consumer contract

1. Build an immutable `GeometryCatalog` and keep its identity stable across windows. Each `GeometryMesh` belongs to the optical or collision layer. A catalog entry sets topology and triangle materials for one mesh. Instances reference its zero-based index as `LvInstance.mesh_id`. Use separate entries for independently deforming bodies. Rigid objects can share entries.
2. Choose one monotonic nanosecond epoch. Submit two mesh-local vertex arrays per referenced deforming mesh over the full `GeometryFrame` interval. Get the arrays from committed solver states and keep their vertices in catalog order. The endpoints are borrowed during `publish` and copied into the native scenes. `LvInstance` holds world poses. For an object appearing in both layers, derive both poses from the same authoritative body clock and transform. Per-layer offsets belong in mesh-local geometry unless the layer intentionally uses a different proxy transform.
3. A successful publication advances the sequence by one. A different catalog identity advances the topology number. A new window may start at the previous end or after it. An overlapping window returns `GE_STALE`. The scanner should schedule half-open shot windows to keep one owner for a boundary firing. Native trace accepts both endpoints for interpolation and diagnostic rays.
4. Acquire a view once per batch with `read()`. The view can be copied or moved across worker threads and can outlive the exchange. Use separate output buffers for concurrent traces. Release all batches using an older view before its slot must be reused. The two slots bound scene retention. `GE_BUSY` leaves the old generation active and permits a retry of the same window or a deliberate gap. Readers continue to use their own windows. The exchange retains only the current view for new readers.
5. Build a replacement catalog for changed connectivity or changed materials. Pre-register usual LOD variants and change which mesh index an instance references at a publication boundary. An inactive deforming LOD needs no endpoint upload.

```cpp
GeometryExchange exchange;
const auto catalog = std::make_shared<const GeometryCatalog>(std::move(meshes));
int status = exchange.publish(catalog, {begin_ns, end_ns, instances, motions});
if (status == LV_OK) {
    const auto view = exchange.read();
    const GeometryStamp stamp = view.stamp();
    // Share this view across consumers that need the same sequence.
}
```

The producer uses a single writer lock. A short view lock chooses the visible slot. Traces hold a view for their full work and run independently of the writer lock. The reader counter retires each view with release semantics, and the producer reads that counter with acquire semantics before modifying a slot. A shared pointer handles lifetime, including views surviving the owner. [C++ draft on atomic ordering](https://eel.is/c++draft/atomics.order) · [Shared pointer observers](https://eel.is/c++draft/util.smartptr.shared.obs)

If staging one mesh, pose, or topology fails, the active scenes and sequence are preserved. A retry supplies the entire next frame. Both individual native layers are private until publication succeeds. Geometry rollback covers the exchange only. A host must coordinate its own solver and observations before committing a frame.

## Measurements

The benchmark generates a terrain tile in each layer, rigid instances and independent deforming grids. The large case has 1,024 rigid and 48 deforming bodies, 370,784 optical triangles and 46,112 collision triangles counted across instances before the LOD switch. There are 120 measured windows per workload after ten warm-up windows. Each workload traces 578,704 scheduled optical rays across four lanes and 15,360 vertical rays through the collision proxies. Total wall time covers synthetic endpoint generation, publication, ray scheduling and both sets of queries.

Each slot builds its catalog once and then reuses all mesh BVHs. With a stable instance layout and few updates, its pose BVH stays in refit mode. In dense layers the automatic mode empties the inactive layer's old instance layout before refitting each changing mesh. It then performs one pose BVH build for the new frame. This avoids the existing LiDAR call's full pose refit per deforming mesh. The current heuristic uses at least 16 mesh updates and at least 256 prior instances. A changed layout with pending deformations can also consolidate the pose build.

| Rigid + deforming | Pose policy | Publication p95 | Query stage p95 | Total p95 |
| --- | --- | ---: | ---: | ---: |
| 333 + 0 | Automatic | 0.142 ms | 1.321 ms | 1.487 ms |
| 333 + 8 | Automatic | 0.887 ms | 1.536 ms | 2.344 ms |
| 1,024 + 48 | Automatic | 6.165 ms | 3.147 ms | 8.871 ms |
| 1,024 + 48 | Preserve tree | 7.481 ms | 2.271 ms | 9.517 ms |

The two dense policies had identical per-window signatures over ray flags, return counts, distance, signal, normals and IDs. The 120-window automatic workload recorded zero mesh BVH builds and 240 pose BVH builds. The cold slots took 84.57 and 99.51 ms to build on that workload. The LOD swap in the same catalog cost 2.64 and 2.72 ms when each slot first adopted it. Keep cold topology preparation outside the tight host deadline. Wall-clock percentiles vary with workload and machine load. [Validation with raw stage timings](evidence/geometry-validation.json)

The controls cover a malformed endpoint after two valid mesh updates, a malformed collision pose after an optical update, dense rollback, invalid topology, stable LOD replacement, stale timestamps, a gap, copy and move lifetime, four pinned readers and 512 generations of concurrent recycling. The SoftBody fixture uses separate visual and collision bindings. The two ray distances at the endpoint were 4.020 m and 3.965 m in both the solver and the published views. The native test compares those distances to 1e-10 m.

The geometry exchange validates external collision proxies through rays. In-game submission, broad-phase refresh, render upload and physical response need future validation. Linear interpolation leaves discontinuities to the caller. Partition an interval at an impact or a topology change when its true motion is piecewise. Native slot reuse keeps two complete sets of BVHs, and changing the catalog can briefly allocate a third set while the candidate is prepared.
