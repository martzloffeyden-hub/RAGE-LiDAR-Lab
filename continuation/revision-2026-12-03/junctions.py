import argparse
import csv
import gzip
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

from build_kernel import HERE, sha

sys.path.insert(0, str(HERE.parent / "mission-09"))
import run as audit
from exact_projection import cross, dot, sub


def edge_key(a, b):
    return (a, b) if a < b else (b, a)


def edges(face):
    a, b, c = face
    return ((a, b, c), (b, c, a), (c, a, b))


def split_face(points, face, splitpoints):
    """Split original edges iteratively without moving any vertex."""
    pieces = [face]
    operations = 0
    for a, b, _ in edges(face):
        residents = splitpoints.get(edge_key(a, b), ())
        if not residents:
            continue
        direction = sub(points[b], points[a])
        length = dot(direction, direction)
        locations = [(dot(direction, sub(points[v], points[a])), v) for v in residents]
        start = a
        for projection, v in sorted(locations):
            assert 0 < projection < length and not any(cross(direction, sub(points[v], points[a])))
            matches = [(index, c) for index, piece in enumerate(pieces)
                       for x, y, c in edges(piece) if (x, y) == (start, b)]
            assert len(matches) == 1, (face, start, b, matches)
            index, c = matches[0]
            pieces[index:index+1] = [(start, v, c), (v, b, c)]
            start = v
            operations += 1
        boundary = {edge_key(x, y) for part in pieces for x, y, _ in edges(part)}
        chain = [a, *(v for _, v in sorted(locations)), b]
        assert all(edge_key(x, y) in boundary for x, y in zip(chain, chain[1:]))
        assert edge_key(a, b) not in boundary
    assert len(pieces) == 1 + operations
    if operations:
        normal = cross(sub(points[face[1]], points[face[0]]), sub(points[face[2]], points[face[0]]))
        total = [0, 0, 0]
        for a, b, c in pieces:
            piece_normal = cross(sub(points[b], points[a]), sub(points[c], points[a]))
            assert dot(piece_normal, normal) > 0 and not any(cross(piece_normal, normal))
            for axis, value in enumerate(piece_normal):
                total[axis] += value
        assert tuple(total) == normal
    return pieces


def self_test():
    points = [(0,0,0), (12,0,0), (0,12,0), (2,0,0), (7,0,0), (0,3,0), (6,6,0)]
    changes = {(0,1): {3,4}, (0,2): {5}, (1,2): {6}}
    for face in ((0,1,2), (0,2,1), (2,0,1)):
        atlas = split_face(points, face, changes)
        assert len(atlas) == 5
    return {"windings_and_orders": 3, "splits_per_control": 4}


def probe(output, root):
    checks = self_test()
    totals = Counter()
    rows = []
    with gzip.open(output / "refined-faces.csv.gz", "xt", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["export", "original_face", "sub_face", "a", "b", "c"])
        for export, source in audit.inventory(root):
            i = export["id"]
            with gzip.open(audit.NEAR / f"{i:02d}-dyadic-witnesses.csv.gz", "rt",
                           encoding="ascii", newline="") as witnesses:
                supported = [row for row in csv.DictReader(witnesses)
                             if row["kind"] == "junction" and int(row["covered_directions"]) > 0]
            assert len(supported) == export["dyadic"]["coplanar_opposite_side_vertices"]
            if not supported:
                continue
            vertices, faces = audit.parse_obj(root / source["obj"])
            points, exponent = audit.near.dyadic_integerize(vertices)
            first = {}
            indices = [first.setdefault(point, j) for j, point in enumerate(points)]
            splitpoints = defaultdict(set)
            for w in supported:
                a, b, v = (indices[int(w[k])-1] for k in ("index_a", "index_b", "interior_vertex"))
                splitpoints[edge_key(a, b)].add(v)
            affected = new_faces = 0
            replaced_edges = set()
            for face_id, face in enumerate(faces, 1):
                welded = tuple(indices[v] for v in face)
                affected_edges = {edge_key(a, b) for a, b, _ in edges(welded)} & splitpoints.keys()
                if not affected_edges or len(set(welded)) != 3:
                    continue
                a,b,c = (points[v] for v in welded)
                if not any(cross(sub(b,a), sub(c,a))):
                    continue
                pieces = split_face(points, welded, splitpoints)
                affected += 1
                new_faces += len(pieces)
                replaced_edges.update(affected_edges)
                for part, triangle in enumerate(pieces, 1):
                    writer.writerow([i, face_id, part, *(v+1 for v in triangle)])
            assert replaced_edges == set(splitpoints)
            report = {"export": i, "witnesses": len(supported), "long_edges": len(splitpoints),
                      "source_faces": affected, "output_faces": new_faces}
            totals.update({k:v for k,v in report.items() if k != "export"})
            rows.append(report)
    audit.write(output / "junctions.json", {"controls": checks, "totals": totals, "exports": rows,
                                            "source_sha256": sha(Path(__file__)),
                                            "index_sha256": sha(audit.INDEX)})
    print(dict(totals))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Exact constrained subdivision of certified T-junction edges.")
    parser.add_argument("output", type=Path)
    parser.add_argument("--root", type=Path, default=audit.ROOT)
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()
    args.output.mkdir()
    if args.self_check:
        result = self_test()
        audit.write(args.output / "controls.json", result)
        print(result)
    else:
        probe(args.output, args.root)
