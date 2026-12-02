# Near-coplanar overlaps in the RAGE exports

Mission 06 audited the exported meshes exactly on their decimal coordinates and counted coplanar overlaps over 18 byte contents, 9 collision and 9 optical. Mission 07 asks three questions. Are those decimals binary32 values? Do overlaps hide just outside exact coplanarity? Does an independent method find overlaps that the audit misses? It also checks whether the 18 contents are 18 distinct geometries.

## Binary32 provenance and the exact audit

| | collision | optical |
|---|---:|---:|
| coordinate tokens | 187,044 | 2,747,385 |
| distinct values | 118,221 | 1,206,722 |
| equal to the .NET round-trip "R" text of a binary32 | 118,221 | 1,206,722 |
| equal to the shortest binary32 decimal | 49,069 | 551,129 |
| positive-area coplanar pairs, decimal (Mission 06) | 314 | 550 |
| positive-area coplanar pairs, binary32 | 315 | 552 |
| coplanar opposite-side vertices, decimal / binary32 | 0 / 0 | 22 / 22 |

Every distinct value is the round-trip text of a binary32, with at most 9 significant digits and no double-rounding correction. It is not always the shortest such text. Evaluated on the binary32 values, the exact audit keeps every Mission 06 pair and adds 1 collision and 2 optical pairs.

## Near-coplanar window

The near audit pairs faces whose unit normals lie within 2° and whose projections overlap with positive penetration. It drops overlaps narrower than 16 binary32 spacings U of the largest coordinate (slivers). It keeps a pair when the largest gap between the two planes over the overlap is at most 5 cm. A pair that was coplanar before rounding to binary32 has a gap of at most √3 U.

| | collision | optical |
|---|---:|---:|
| near overlaps | 50,886 | 488,332 |
| exact (zero gap) | 274 | 552 |
| gap ≤ √3 U, including exact | 2,738 | 932 |
| gap > √3 U | 48,148 | 487,400 |
| planes crossing inside the overlap | 3,919 | 1,691 |
| opposite-facing | 22,382 | 192,295 |
| slivers excluded | 10,785 | 5,852 |

Binary32 rounding explains only a small share of the window. Most near overlaps are distinct layers offset by more than √3 U and at most 5 cm, mainly between 0.1 mm and 1 cm. The full distributions are in the [near aggregate](evidence-near/aggregate.json).

## Independent ray recall

A brute-force caster (`shot_caster.cpp`) fires 16,384 random rays at every content and intersects all triangles. A detection is one ray that hits two different faces whose normals lie within 2°, with the hits at most 5 cm apart along the face normal. Each detected pair is classified against the near audit:

| | collision | optical |
|---|---:|---:|
| rays | 147,456 | 147,456 |
| detections | 37,182 | 30,104 |
| distinct pairs | 4,063 | 15,269 |
| recorded by the audit | 3,826 | 12,733 |
| duplicate faces | 28 | 257 |
| recorded through a duplicate's representative | 59 | 184 |
| unexplained | 150 | 2,095 |

## Triage of unexplained pairs

`shot_triage.py` replays the audit's filters on each unexplained pair and records the first filter that rejects it:

| Stage | collision | optical |
|---|---:|---:|
| projections only touch or are separated | 53 | 2,048 |
| axis-aligned box farther than 5 cm | 0 | 4 |
| one triangle entirely beyond 5 cm of the other's plane (slab) | 0 | 2 |
| overlap narrower than 16 U (sliver) | 19 | 21 |
| largest gap over the overlap exceeds 5 cm | 78 | 20 |
| reaches the end of the audit (missed) | **0** | **0** |

A ray samples one point, while the audit judges the whole overlap. Every unexplained pair therefore fails a documented criterion of the audit rather than revealing a miss. Most stop at the first test: their projections touch or are separated, so a ray can meet both faces only near a common boundary. This reading is not checked pair by pair. [Triage aggregate](evidence-triage/aggregate.json)

## Self-checks

`triage_selfcheck.py` tests the triage itself:

- **Positive control.** All 539,218 recorded near overlaps (50,886 collision, 488,332 optical) replay to the end of the audit. The triage therefore reaches "missed" whenever the audit would keep a pair.
- **Pair order.** The audit takes its projection axis and gap normal from the first face. It evaluates each pair as (lower, higher) representative ordinal. In that order, none of the 2,245 unexplained pairs reaches the end (0 collision, 0 optical). In the reversed order, 5 optical pairs would be kept: 4 that only touch and 1 beyond 5 cm in the audit's order. Conversely, 2,872 recorded overlaps would be rejected in the reversed order: 38 collision and 2,834 optical, of which 2,786 only touch, 85 exceed 5 cm and 1 is a sliver.
- **Gap symmetry.** Each of the 2,245 stored ray gaps matches the gap along one of the two face normals. The two normals differ by at most a factor of 1.29.
- **Relaxed filters.** With the box inflated by √3 and no slab test, the 4 box pairs stop as touching. Of the 2 slab pairs, 1 stops as touching and 1 exceeds 5 cm. The result is the same in both orders.

The replay reproduces the audit decisions in the recorded order. The floating-point predicate changes its verdict for 0.53% of recorded pairs when the order is reversed. [Self-check aggregate](evidence-selfcheck/aggregate.json)

## Distinct geometries and corrected Mission 06 counts

`geometry_identity.py` hashes each content twice. One hash covers the vertex and face arrays as written. The other covers the sorted multiset of triangles, each as binary32 coordinate triples rotated to start at its smallest corner. The 18 byte contents give 18 ordered hashes but only **17 canonical geometries**: two optical contents carry the same triangles in a different vertex or face order. Counting each canonical geometry once:

| | all contents | one per geometry |
|---|---:|---:|
| Mission 06 positive-area pairs | 864 | **589** |
| Mission 06 T candidates | 294 | **270** |
| Mission 06 opposite-side vertices | 22 | **19** |
| binary32 positive-area pairs | 867 | 591 |
| near overlaps, optical | 488,332 | 282,352 |
| ray-unexplained pairs, optical | 2,095 | 1,346 |

Collision counts are unchanged. Each "all contents" total is asserted equal to the independently written aggregates, and the Mission 06 totals to their published values. [Geometry aggregate](evidence-geometry/aggregate.json)

## Limitations

- Rays sample each content. The recall check covers only the pairs it detects and does not prove the audit complete.
- The two copies of the shared geometry were sampled with different seeds, giving 719 and 749 unexplained pairs. The one-per-geometry ray counts keep the first sample, so they carry about 4% sampling noise.
- The canonical hash ignores unreferenced vertices, does not detect translated or rotated copies, and does not test for NaN.
- The audit's projection axis and gap normal come from the first face of each pair. The self-checks quantify this order dependence but do not remove it.
- The results describe static exported geometry. Behaviour in the running engine remains open.

## Reproduce

Reproduction needs the locally held exports and the private per-export outputs that each stage writes beside the scripts. Neither is redistributed. Run the stages in order: `near_audit.py`, then `shot_caster.cpp` compiled as in the [build log](evidence-shots/build.log), then `shot_recall.py`, `shot_triage.py`, `triage_selfcheck.py` and `geometry_identity.py`. `near_audit.py` imports the Mission 06 `mesh_junctions.py` unchanged. Each published aggregate records the SHA-256 of the script that wrote it, and the release check verifies those hashes. [Shot aggregate](evidence-shots/aggregate.json) · [Self-check aggregate](evidence-selfcheck/aggregate.json)
