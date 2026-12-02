# Exact overlaps and T vertices in exported RAGE geometry

The study extends the mission 05 OBJ audit to positive-area intersections on any supporting plane, edge and corner contact, and vertices where collinear edges overlap with incompatible subdivision. It operates offline on geometry already exported from RAGE assets.

> **Geometry correction in Mission 07.** These tables report the original audit by byte content. The geometry-deduplicated exact-decimal totals are 589 positive-area pairs, 270 candidate T vertices and 19 opposite-side vertices. [Method and corrected counts](../../mission-07/rage/GEOMETRY.md#distinct-geometries-and-corrected-mission-06-counts)

## Results

The corpus has 21 verified OBJ paths and 18 distinct OBJ byte hashes. It contains 1,237,074 source faces after excluding byte-identical copies. Deduplication removes 2,187 triangles. Every remaining face has three distinct noncollinear positions.

| Exact metric | Collision | Optical |
|---|---:|---:|
| Unique OBJ contents | 9 | 9 |
| Faces after deduplication | 66,682 | 1,168,205 |
| Coplanar pairs with boundary-only contact | 26,804 | 40,005 |
| Coplanar pairs with positive area | 314 | 550 |
| Of those, neither triangle contains the other | 306 | 540 |
| Of those with positive area, oblique plane | 40 | 16 |
| Long edge and collinear interior vertex | 222 | 72 |
| Of those, with coplanar opposite-side faces | 0 | 22 |
| Of those, with opposing support in both directions | 0 | 0 |

Across all files, 846 of the 864 positive-area pairs are partial overlaps and 56 lie on oblique planes. The opposite-side criterion keeps 22 of 294 broadly supported collinear candidates. Those 22 have opposing support in exactly one direction under the study convention. The counts describe relationships between exported triangles. They do not measure the relative area of overlap or how frequently a ray encounters it.

### Collision pilot

The two SM16 collision exports contain 63,318 source faces and 302 excess duplicates. Among the surviving triangles the audit finds 269 positive-area pairs, including 261 partial overlaps and 26 oblique pairs. It also finds 8,304 coplanar boundary-only contacts. The 202 long-edge and interior-vertex pairs have collinear supporting edges. None passes the coplanar opposite-side condition. The three SM16 and two SM16 high edges with incidence above two are distinct from the 129 long edges flagged by this detector. These counts show that collinear candidates, nonmanifold edges and actual coplanar subdivision witnesses measure different structures.

## Input and witness conventions

The original OBJ and export manifest byte hashes are checked against the frozen mission 05 index. All paths and per-input fingerprints stay with the local evidence. Identical OBJ contents are analyzed once. The scan covers triangulated files from the same export pipeline and checks the vertex and face counts against the verified manifest records.

OBJ positions are read as decimal numbers and scaled to one exact integer lattice per file. Identical positions are merged. Each unordered triangle is represented by its first OBJ face ordinal. Repeated corners and collinear triangles are excluded after counting them. Coplanarity uses the canonical primitive integer normal and its plane offset, with no tolerance. The classifier drops the dominant normal axis, sweeps intersecting projected bounding boxes in each plane, and then applies separating axes to classify disjoint triangles, boundary contacts and positive-area overlap. Positive-area pairs are subdivided into containment, including shared boundary, and partial overlap where neither triangle contains the other. The reported oblique subset has plane normals with at least two nonzero components.

The T-vertex calculation groups all unique edges of surviving triangles by primitive direction and the cross product of an edge point with that direction. This is an exact supporting-line key. Endpoints on each line are sorted once. A broad candidate requires a vertex strictly inside another edge and incident to a distinct collinear edge. A coplanar opposite-side witness also requires incident triangles on a common plane on opposite sides of the supporting line. Two-way subdivision requires opposing edges extending in both directions from the vertex within the same plane and face side. The unit is a long-edge and interior-vertex pair. Several pairs can share a vertex or face.

The private compressed CSV for each unique OBJ gives original one-based face ordinals for overlaps and original one-based vertex indices for the long edge and interior vertex for junctions. For a welded vertex the index is that of its first occurrence. The evidence records degeneracies, candidate counts and overlap classification separately from the input fingerprints.

## Validation and reproduction

The script compares its separating-axis predicate with an independent rational polygon-clipping oracle on all 3,160 pairs of 80 nondegenerate seeded grid triangles. Axial and oblique analytic fixtures exercise a containment, two partial overlaps, boundary contacts, a duplicated face, a strictly offset layer, and a complete coplanar split. Direct point and segment pair checks independently verify the broad T witnesses on the fixtures.

Python 3.12 standard library is sufficient to replay the generated fixtures from this directory. The test must run with assertions enabled.

```powershell
python -B mesh_junctions.py
```

In the lab, the private corpus run starts at the lab root. Use a fresh output directory. Add `--pilot` to select the two SM16 collision exports; it still verifies the full input inventory.

```powershell
$maturation = 'recherche-2026-11-29/phase-avancee/maturation'
$study = "$maturation/continuation/mission-06-2026-12-02/rage"
$mission5 = "$maturation/continuation/mission-05-2026-12-01/rage"
python -B "$study/mesh_junctions.py" --root 'recherche-2026-11-29/phase-avancee/rage/geometrie' `
  --prior "$mission5/evidence-mesh/mesh-audit.json" --output NEW_GEOMETRY_EVIDENCE
python -B "$study/check_evidence.py" 'recherche-2026-11-29/phase-avancee/rage/geometrie' NEW_GEOMETRY_EVIDENCE
```

The witness checker reconciled each raw CSV with its JSON counts and independently checked 160 positive-area witnesses and 151 junction witnesses against the original triangles. The junction checks include all 22 opposite-side witnesses. Only the author-written scripts, their generated fixtures and aggregate statistics are intended for redistribution. Reproducing the corpus aggregates requires separately available private exports and their frozen index.

## Limits

Exact predicates apply to the decimal coordinates written in the OBJ exports. Export rounding can create or remove coplanarity or contact from the original geometry. A vertex at the end of a skew edge, an endpoint without a collinear supporting edge, a near match, a gap between nearly coplanar surfaces, and noncoplanar intersections fall outside the respective detectors. The index covers individual OBJ files, so the results omit interactions across files, meshes at different LODs, or placements in a running world. An opposite-side witness expresses geometry and adjacency in export space. It cannot establish a crack, a LiDAR return, or engine collision behavior. The SM16 export omissions include capsules, cylinders and spheres. GTA V stayed closed for these offline operations.
