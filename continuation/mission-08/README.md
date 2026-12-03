# Mission 08 · Dense LiDAR contact collection

Each sheet contains 8,192 triangles in 12.5 cm cells. The workload fires 4,096 rays per lot on five static scenes, using both the ray and pinhole pulse APIs. An opaque screen measures transmission through the front contacts. The test compares four matched variants over 48 paired blocks per scene and API.

For twelve fine layers, the tolerant hybrid costs **+5.83 ms per lot** relative to the Mission 05 reference in ray mode. The binary32 hybrid reports one interface instead of twelve throughout the 3.9 mm stack and throughout the two-sheet fine case. The compatible reference, world-plane and binary64 hybrid variants preserve the oracle's attenuation in these scenes. The dataset includes **163,840 oracle observations** in aggregate.

[Timing samples](evidence/samples.csv) · [Paired latency and sensitivity](evidence/latency.json) · [Oracle and witnesses](evidence/oracle.json) · [Measurement provenance](evidence/environment.json)

~~~powershell
python -B continuation/mission-08/bench.py build/mission-08
~~~

This command stages and builds the Mission 07 variants from the published sources. The default uses 48 blocks. Use four blocks for a shorter check of the executable and oracle. The [December revision](../revision-2026-12-03/README.md) runs its additional collector against the same dense workload.
