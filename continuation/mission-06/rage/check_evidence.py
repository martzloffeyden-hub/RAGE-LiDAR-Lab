"""Reconcile raw witness counts and check a deterministic sample against source triangles."""

import argparse
from collections import Counter, defaultdict
import csv
import gzip
import json
from pathlib import Path
from random import Random

from mesh_junctions import clip, cross, dot, integerize, orient, parse, sub


def signed(area):
    return (area > 0) - (area < 0)


def check_mesh(root, evidence, report):
    with gzip.open(evidence / f"{report['id']:02d}-witnesses.csv.gz", "rt",
                   encoding="ascii", newline="") as stream:
        rows = list(csv.DictReader(stream))
    signatures = {tuple(row.values()) for row in rows}
    assert len(signatures) == len(rows)
    overlaps = [row for row in rows if row["kind"] == "overlap"]
    junctions = [row for row in rows if row["kind"] == "junction"]
    assert len(overlaps) + len(junctions) == len(rows)
    assert len(overlaps) == report["positive_area_pairs"]
    assert sum(int(row["contained"]) for row in overlaps) == report["containment_pairs"]
    assert len(overlaps) - report["containment_pairs"] == report["partial_overlap_pairs"]
    assert sum(int(row["oblique"]) for row in overlaps) == report["oblique_positive_area_pairs"]
    assert len(junctions) == report["collinear_supported_interior_vertices"]
    assert sum(int(row["covered_directions"]) > 0 for row in junctions) == report["coplanar_opposite_side_vertices"]
    assert sum(int(row["covered_directions"]) == 2 for row in junctions) == report["coplanar_two_sided_split_vertices"]
    sample = Random(260602)
    selected_pairs = sample.sample(overlaps, min(32, len(overlaps)))
    selected_vertices = [row for row in junctions if row["covered_directions"] != "0"]
    broad = [row for row in junctions if row["covered_directions"] == "0"]
    selected_vertices.extend(sample.sample(broad, min(32, len(broad))))
    if not selected_pairs and not selected_vertices:
        return 0, 0

    positions, indices = parse((root / report["inputs"][0]["obj"]).read_bytes())
    points, _ = integerize(positions)
    for row in selected_pairs:
        face_a, face_b = (indices[int(row[k]) - 1] for k in ("index_a", "index_b"))
        a, b = ([points[i] for i in face] for face in (face_a, face_b))
        normal = cross(sub(a[1], a[0]), sub(a[2], a[0]))
        assert any(normal) and all(dot(sub(p, a[0]), normal) == 0 for p in b)
        drop = next(k for k in range(3) if normal[k])
        projection = [[tuple(x for k, x in enumerate(p) if k != drop) for p in tri]
                      for tri in (a, b)]
        for tri in projection:
            if orient(*tri) < 0:
                tri.reverse()
        assert clip(*projection) == 2

    selected = [tuple(points[int(row[k]) - 1] for k in ("index_a", "index_b", "interior_vertex"))
                for row in selected_vertices]
    incident = {p: [] for event in selected for p in event}
    if incident:
        for face in indices:
            vertices = tuple(points[i] for i in face)
            for corner in vertices:
                if corner in incident:
                    incident[corner].append(vertices)
    for (a, b, v), row in zip(selected, selected_vertices):
        direction = sub(b, a)
        assert not any(cross(direction, sub(v, a)))
        assert 0 < dot(direction, sub(v, a)) < dot(direction, direction)
        long_faces = [tri for tri in incident[a] if b in tri]
        assert long_faces
        neighbors = defaultdict(set)
        for tri in incident[v]:
            for n in tri:
                others = set(tri) - {v, n}
                if n != v and len(others) == 1 and not any(cross(direction, sub(n, v))):
                    c, = others
                    if any(cross(direction, sub(c, v))):
                        neighbors[n].add(c)
        assert neighbors
        checked = 0
        for tri in long_faces:
            others = set(tri) - {a, b}
            if len(others) != 1:
                continue
            c, = others
            normal = cross(direction, sub(c, a))
            if not any(normal):
                continue
            directions = {signed(dot(direction, sub(n, v))) for n, support in neighbors.items()
                          if any(dot(normal, sub(d, a)) == 0 and
                                 dot(normal, cross(direction, sub(d, a))) < 0 for d in support)}
            checked = max(checked, len(directions))
        assert checked == int(row["covered_directions"])
    return len(selected_pairs), len(selected_vertices)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("geometry_root", type=Path)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    if not __debug__:
        parser.error("Enable Python assertions for the checks")
    counts = Counter()
    for report in json.loads((args.evidence / "private-results.json").read_bytes()):
        overlap, junction = check_mesh(args.geometry_root, args.evidence, report)
        counts.update(exports=1, overlaps_checked=overlap, junctions_checked=junction)
    print(json.dumps(counts, sort_keys=True))
