"""Audit coplanar overlap and supported T vertices in triangulated OBJ exports."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from decimal import Decimal
from fractions import Fraction
import gzip
from hashlib import sha256
from itertools import combinations
import json
from math import gcd
from pathlib import Path
from time import perf_counter


def parse(raw):
    """Read the restricted triangulated export dialect used in mission 05."""
    points, faces = [], []
    for row in raw.splitlines():
        fields = row.partition(b"#")[0].split()
        if not fields or fields[0] == b"g":
            continue
        kind, *values = fields
        if kind == b"v":
            position = tuple(Decimal(item.decode("ascii")) for item in values)
            if len(position) != 3 or not all(item.is_finite() for item in position):
                raise ValueError(f"Invalid vertex: {row!r}")
            points.append(position)
        elif kind == b"f":
            indices = [int(item.split(b"/", 1)[0]) for item in values]
            face = tuple(i - 1 if i > 0 else len(points) + i for i in indices)
            if len(indices) != 3 or 0 in indices or not all(0 <= i < len(points) for i in face):
                raise ValueError(f"Invalid triangle: {row!r}")
            faces.append(face)
        else:
            raise ValueError(f"Unsupported OBJ record: {kind!r}")
    return points, faces


def integerize(points):
    decimals = [tuple(item.as_tuple() for item in p) for p in points]
    exponent = min((item.exponent for p in decimals for item in p if any(item.digits)), default=0)

    def integer(item):
        if not any(item.digits):
            return 0
        magnitude = int("".join(map(str, item.digits))) * 10 ** (item.exponent - exponent)
        return -magnitude if item.sign else magnitude

    return [tuple(map(integer, p)) for p in decimals], exponent


def sub(a, b):
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def cross(a, b):
    return a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]


def dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def primitive(v):
    divisor = gcd(*v)
    if next(component for component in v if component) < 0:
        divisor = -divisor
    return tuple(component // divisor for component in v)


def orient(a, b, p):
    return (b[0] - a[0])*(p[1] - a[1]) - (b[1] - a[1])*(p[0] - a[0])


def intersection(a, b):
    """0 disjoint, 1 boundary only, 2 positive area, for CCW triangles."""
    result = 2
    for triangle, other in ((a, b), (b, a)):
        for i in range(3):
            maximum = max(orient(triangle[i - 1], triangle[i], p) for p in other)
            if maximum < 0:
                return 0
            if maximum == 0:
                result = 1
    return result


def contains(a, b):
    return all(orient(a[i - 1], a[i], p) >= 0 for i in range(3) for p in b)


def overlaps(points, planes, emit, stats):
    for plane, faces in planes.items():
        if len(faces) < 2:
            continue
        drop = max(range(3), key=lambda k: abs(plane[k]))
        u, v = [k for k in range(3) if k != drop]
        oblique = bool(plane[u] or plane[v])
        boxes = []
        for face, face_id in faces:
            tri = [(points[i][u], points[i][v]) for i in face]
            if orient(*tri) < 0:
                tri[1], tri[2] = tri[2], tri[1]
            xs, ys = zip(*tri)
            boxes.append((min(xs), min(ys), max(xs), max(ys), face_id, tri))
        # Sweep the axis with lower total span relative to the extent of the group.
        extent_x = max(b[2] for b in boxes) - min(b[0] for b in boxes)
        extent_y = max(b[3] for b in boxes) - min(b[1] for b in boxes)
        coverage_x = sum(b[2] - b[0] for b in boxes)
        coverage_y = sum(b[3] - b[1] for b in boxes)
        axis = int(coverage_y * extent_x < coverage_x * extent_y)
        other = 1 - axis
        boxes.sort(key=lambda box: box[axis])
        active = []
        for box in boxes:
            active = [p for p in active if p[axis + 2] >= box[axis]]
            for p in active:
                if p[other + 2] < box[other] or box[other + 2] < p[other]:
                    continue
                stats["coplanar_box_candidates"] += 1
                relation = intersection(box[5], p[5])
                if relation == 2:
                    contained = contains(box[5], p[5]) or contains(p[5], box[5])
                    stats["positive_area_pairs"] += 1
                    stats["oblique_positive_area_pairs"] += oblique
                    stats["containment_pairs" if contained else "partial_overlap_pairs"] += 1
                    emit("overlap", *sorted((box[4], p[4])), "", "", int(contained), int(oblique))
                elif relation == 1:
                    stats["boundary_contact_pairs"] += 1
            active.append(box)


def junctions(points, planes, source_ids, emit, stats):
    edges = defaultdict(list)
    for plane, faces in planes.items():
        for (i, j, k), _ in faces:
            for a, b, c in ((i, j, k), (i, k, j), (j, k, i)):
                edges[a, b].append((plane, c))
    lines = defaultdict(list)
    for a, b in edges:
        direction = primitive(sub(points[b], points[a]))
        lines[direction, cross(points[a], direction)].append((a, b))
    for (direction, _), segments in lines.items():
        if len(segments) < 2:
            continue
        axis = next(k for k in range(3) if direction[k])
        incident = defaultdict(list)
        sides = {}
        for a, b in segments:
            incident[a].append(b)
            incident[b].append(a)
            sides[a, b] = {
                (plane, dot(cross(direction, sub(points[c], points[a])), plane) > 0)
                for plane, c in edges[a, b]
            }
        vertices = sorted(incident, key=lambda a: points[a][axis])
        coords = [points[a][axis] for a in vertices]
        for a, b in segments:
            lo, hi = sorted((points[a][axis], points[b][axis]))
            for vertex in vertices[bisect_right(coords, lo):bisect_left(coords, hi)]:
                stats["collinear_supported_interior_vertices"] += 1
                opposing = {(plane, not side) for plane, side in sides[a, b]}
                directions = defaultdict(set)
                for n in incident[vertex]:
                    for support in sides[tuple(sorted((vertex, n)))] & opposing:
                        directions[support].add(points[n][axis] < points[vertex][axis])
                coverage = max(map(len, directions.values()), default=0)
                if coverage:
                    stats["coplanar_opposite_side_vertices"] += 1
                if coverage == 2:
                    stats["coplanar_two_sided_split_vertices"] += 1
                emit("junction", source_ids[a], source_ids[b], source_ids[vertex], coverage)


def audit(points, faces, emit):
    points, exponent = integerize(points)
    source_ids = {}
    for i, p in enumerate(points):
        source_ids.setdefault(p, i + 1)
    unique = list(source_ids)
    first = list(source_ids.values())
    position = {p: i for i, p in enumerate(unique)}
    welding = [position[p] for p in points]
    del position, source_ids, points
    planes, seen = defaultdict(list), set()
    stats = Counter(dict.fromkeys(("repeated_corner_faces", "duplicate_faces", "collinear_faces",
        "nondegenerate_faces", "coplanar_box_candidates", "boundary_contact_pairs",
        "positive_area_pairs", "oblique_positive_area_pairs", "containment_pairs", "partial_overlap_pairs",
        "collinear_supported_interior_vertices",
        "coplanar_opposite_side_vertices", "coplanar_two_sided_split_vertices"), 0))
    for ordinal, raw in enumerate(faces, 1):
        i, j, k = face = tuple(sorted(welding[v] for v in raw))
        if i == j or j == k:
            stats["repeated_corner_faces"] += 1
            continue
        if face in seen:
            stats["duplicate_faces"] += 1
            continue
        seen.add(face)
        a, b, c = unique[i], unique[j], unique[k]
        normal = cross(sub(b, a), sub(c, a))
        if not any(normal):
            stats["collinear_faces"] += 1
            continue
        normal = primitive(normal)
        plane = (*normal, dot(normal, a))
        planes[plane].append((face, ordinal))
        stats["nondegenerate_faces"] += 1
    del seen
    if sum(stats[field] for field in ("repeated_corner_faces", "duplicate_faces",
                                    "collinear_faces", "nondegenerate_faces")) != len(faces):
        raise RuntimeError("Triangle conservation check failed")
    overlaps(unique, planes, emit, stats)
    junctions(unique, planes, first, emit, stats)
    return dict(stats, decimal_exponent=exponent, exact_planes=len(planes),
                nontrivial_planes=sum(len(group) > 1 for group in planes.values()))


def clip(a, b):
    """Independent rational polygon clipping oracle used only by the self-test."""
    polygon = list(a)
    for c, d in zip(b, b[1:] + b[:1]):
        kept = []
        for u, v in zip(polygon, polygon[1:] + polygon[:1]):
            du, dv = orient(c, d, u), orient(c, d, v)
            if (du < 0) != (dv < 0):
                t = Fraction(du, du - dv)
                kept.append(tuple(x + t*(y - x) for x, y in zip(u, v)))
            if dv >= 0:
                kept.append(v)
        polygon = kept
    if not polygon:
        return 0
    doubled = sum(x*y_next - y*x_next for (x, y), (x_next, y_next)
                  in zip(polygon, polygon[1:] + polygon[:1]))
    return 2 if doubled else 1


def brute_interior_vertices(points, faces):
    """Compare every edge-vertex pair directly, without line keys or a sweep."""
    edges = {tuple(sorted(pair)) for face in faces for pair in combinations(face, 2)}
    events = set()
    for a, b in edges:
        for start, end in edges:
            for v, n in ((start, end), (end, start)):
                coordinate = next(k for k in range(3) if points[a][k] != points[b][k])
                lo, hi = sorted((points[a][coordinate], points[b][coordinate]))
                if not lo < points[v][coordinate] < hi:
                    continue
                av, ab = sub(points[v], points[a]), sub(points[b], points[a])
                an = sub(points[n], points[a])
                if not any(cross(av, ab)) and not any(cross(an, ab)):
                    events.add((a + 1, b + 1, v + 1))
    return events


def self_test():
    from random import Random
    rng = Random(260602)
    triangles = []
    while len(triangles) < 80:
        tri = [(rng.randrange(-5, 6), rng.randrange(-5, 6)) for _ in range(3)]
        if orient(*tri):
            triangles.append(tri if orient(*tri) > 0 else tri[::-1])
    for a, b in combinations(triangles, 2):
        assert intersection(a, b) == clip(a, b), (a, b)

    points = [(0, 0), (4, 0), (0, 4), (2, 0), (2, -2), (1, 1), (3, 1),
              (1, 3), (0, -2), (4, -2), (8, 0), (8, 1), (9, 0)]
    faces = [(0, 1, 2), (0, 3, 4), (3, 1, 4), (5, 6, 7), (0, 8, 9),
             (10, 11, 12), (2, 0, 1)]
    for oblique in (False, True):
        xyz = [tuple(map(Decimal, (x, y, 2*x + 3*y if oblique else 0))) for x, y in points]
        xyz += [(x, y, z + Decimal("0.00000000001")) for x, y, z in xyz[:3]]
        found = []
        def capture(*event):
            found.append(event)
        stats = audit(xyz, faces + [(13, 14, 15)], capture)
        assert {event[1:3] for event in found if event[0] == "overlap"} == {(1, 4), (2, 5), (3, 5)}
        assert ("junction", 1, 2, 4, 2) in found
        integer_points, _ = integerize(xyz)
        assert {event[1:4] for event in found if event[0] == "junction"} == brute_interior_vertices(
            integer_points, faces + [(13, 14, 15)])
        assert stats["containment_pairs"] == 1 and stats["partial_overlap_pairs"] == 2
        assert stats["oblique_positive_area_pairs"] == (3 if oblique else 0)
        assert stats["boundary_contact_pairs"] > 0
        assert stats["duplicate_faces"] == 1 and stats["exact_planes"] == 2
    print("Synthetic self-test passed: 3160 rational clipping comparisons; axial and oblique fixtures.")


def corpus(root, prior, output, pilot):
    expected = json.loads(prior.read_bytes())["objects"]
    actual = {p.relative_to(root).as_posix() for p in root.rglob("*.obj")}
    if actual != {row["obj"] for row in expected}:
        raise ValueError("OBJ inventory differs from mission 05")
    datasets = defaultdict(list)
    for row in expected:
        raw = (root / row["obj"]).read_bytes()
        manifest = (root / row["manifest"]).read_bytes()
        if sha256(raw).hexdigest() != row["obj_sha256"] or sha256(manifest).hexdigest() != row["manifest_sha256"]:
            raise ValueError(f"OBJ or export manifest changed: {row['obj']}")
        datasets[row["obj_sha256"]].append(row)
    del raw, manifest
    output.mkdir(parents=True, exist_ok=False)
    results = []
    for sequence, (digest, rows) in enumerate(datasets.items(), 1):
        info = rows[0]
        if pilot and info["obj"] not in {"sm16/collision.obj", "sm16_hi/collision.obj"}:
            continue
        start = perf_counter()
        raw = (root / info["obj"]).read_bytes()
        if sha256(raw).hexdigest() != digest:
            raise ValueError(f"OBJ changed during analysis: {info['obj']}")
        points, faces = parse(raw)
        del raw
        if len(points) != info["manifest_vertices"] or len(faces) != info["manifest_faces"]:
            raise ValueError(f"OBJ counts differ from export manifest: {info['obj']}")
        with gzip.open(output / f"{sequence:02d}-witnesses.csv.gz", "wt", encoding="ascii", newline="") as file:
            file.write("kind,index_a,index_b,interior_vertex,covered_directions,contained,oblique\n")
            def emit(kind, a, b, vertex="", directions="", contained="", oblique=""):
                file.write(f"{kind},{a},{b},{vertex},{directions},{contained},{oblique}\n")
            stats = audit(points, faces, emit)
        del points, faces
        result = dict(id=sequence, kind="collision" if Path(info["obj"]).stem == "collision" else "optical",
                      inputs=[{k: row[k] for k in ("obj", "obj_sha256", "manifest", "manifest_sha256",
                            "source_sha256_reported", "exporter_omissions")} for row in rows],
                      input_faces=info["manifest_faces"], seconds=round(perf_counter() - start, 3), **stats)
        results.append(result)
        (output / "private-results.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
        print(sequence, result["kind"], result["input_faces"], result["positive_area_pairs"],
              result["coplanar_opposite_side_vertices"], result["seconds"], flush=True)
    summary = {}
    fields = ("input_faces", "repeated_corner_faces", "duplicate_faces", "collinear_faces",
              "nondegenerate_faces", "nontrivial_planes", "coplanar_box_candidates",
              "boundary_contact_pairs", "positive_area_pairs", "oblique_positive_area_pairs",
              "containment_pairs", "partial_overlap_pairs", "collinear_supported_interior_vertices",
              "coplanar_opposite_side_vertices", "coplanar_two_sided_split_vertices")
    for kind in ("collision", "optical"):
        matching = [row for row in results if row["kind"] == kind]
        summary[kind] = dict(unique_exports=len(matching), **{
            field: sum(row[field] for row in matching) for field in fields
        })
    public = {"schema": 1, "covered_exports": sum(len(row["inputs"]) for row in results),
              "pilot": pilot, "algorithm_sha256": sha256(Path(__file__).read_bytes()).hexdigest(),
              "aggregate": summary}
    (output / "aggregate.json").write_text(json.dumps(public, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path)
    parser.add_argument("--prior", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--pilot", action="store_true")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Enable Python assertions for the synthetic oracle")
    if (args.root or args.prior or args.output or args.pilot) and not (args.root and args.prior and args.output):
        parser.error("Provide --root, --prior and --output together, or no arguments for the synthetic oracle")
    self_test()
    if args.root:
        corpus(args.root, args.prior, args.output, args.pilot)


if __name__ == "__main__":
    main()
