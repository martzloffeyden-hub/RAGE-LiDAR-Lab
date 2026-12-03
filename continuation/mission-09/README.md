# Mission 09 · Symmetric near-coplanar audit

The predicate aligns the face normals and projects both triangles onto the plane perpendicular to their bisector. It measures the overlap width and maximum plane separation in that frame. The thresholds are 2 degrees, 16 binary32 spacings and 5 cm. The orthogonal construction changes the metric used by Mission 07.

The new audit evaluates **10,475,096 pairs** in both orders with equal verdicts and measurements. It retains **579,234 overlap pairs** across 18 export contents, or **356,748** after deduplication. The rational checker agrees on all 1,633 stratified cases. The public analytic self-check has 1,029 exercises.

[Counts and provenance](evidence/summary.json) · [Independent check](evidence/rational-check.json)

~~~powershell
python -B continuation/mission-09/run.py build/mission-09-check --self-check
~~~

The synthetic check requires NumPy and SciPy. The full audit and stratified check require the separately held export, index and previous audit files under the [private corpus layout](../../REPRODUCE.md#private-corpus-replays).
