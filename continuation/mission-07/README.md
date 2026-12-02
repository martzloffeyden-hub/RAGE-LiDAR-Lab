# Mission 07 offline research

| Study | Finding |
| --- | --- |
| [Tolerant interface collection](seams/SEAMS.md) | A collector that merges interfaces within a range budget and 2° of normal corrected all eight same-plane fixtures, including mixed world-plane eligibility and rotated instances. With a binary32 term it also corrected a binary32-rounded overlap. The T seam still needs subdivision. The tolerance merges genuinely distinct layers, and an exact sweep predicts those merges. |
| [Near-coplanar overlaps in the RAGE exports](rage/GEOMETRY.md) | A floating-point audit with a 2° and 5 cm window, brute-force rays and stage-by-stage replay explain every detected overlap that the audit did not record. Two optical exports carry the same triangles, so 17 distinct geometries underlie the 18 byte contents. The Mission 06 counts correct to 589 positive-area pairs, 270 T candidates and 19 opposite-side vertices. |

## Continuity

Mission 06 established the T-junction, overlap and translation controls, the eligible world-plane candidate and its off-lattice counterexample. It also reported exact decimal geometry counts over 18 export contents. Mission 07 tests the open mixed-eligibility and rotation cases with a lattice-free collector, and quantifies its false-merge cost. It also extends the exact audit to a near-coplanar window and validates that window with independent rays. It corrects the duplicate geometry that inflated the Mission 06 headline counts. The Mission 06 data retain the original counts with a link to this correction. [Mission 06](../mission-06/README.md)

## Scope and provenance

The seam study reuses the Mission 06 source snapshot read-only and adds only its own probe and kernel patches. The RAGE scripts are project-authored. Their aggregate evidence comes from locally held exports, which are not redistributed, nor are per-export witnesses, rays, names or paths. The results cover offline simulation and static exported geometry. Behaviour in the running engine remains open. [AI contribution record](../../AI_CONTRIBUTIONS.md)
