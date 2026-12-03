# Mission 10 · Exact contacts and rigid identity

Of **2,245 pairs** from the earlier unexplained ray sample, **2,217** have disjoint support in 3D, **4** touch at a point and **24** share a segment. A projected overlap describes the sampling criterion and can exist between separated surfaces.

The exact oriented-mesh fingerprint confirms **17 distinct geometries among 18 export contents**. Its rigid controls cover translation, rotation, vertex and face reordering, and a symmetric fixture. Approximate agreement after coordinate rounding and changes to tessellation require separate treatment.

In the native optical controls, two planes crossing at **7.13 degrees** return an equal binary64 range. All four earlier collectors lose one interface before angle-based grouping. The [revised collector](../revision-2026-12-03/README.md) preserves both in this case.

[Exact-contact aggregate](evidence/contacts.json) · [Rigid identities](evidence/identities.json) · [Synthetic optical results](evidence/native-layers.csv) · [Controls and provenance](evidence/summary.json)

~~~powershell
python -B continuation/mission-10/study.py build/mission-10-check --controls-only
~~~

Build the Mission 08 kernels first. The exact corpus replay uses the [private corpus layout](../../REPRODUCE.md#private-corpus-replays).
