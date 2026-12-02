"""Audit existing triangulated RageAsset OBJ files without editing them."""

import argparse
from collections import Counter, defaultdict
from decimal import Decimal, localcontext
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path


THRESHOLD_EXPONENT = -6


def parse_obj(raw):
    points, faces = [], []
    group = ()
    for line in raw.splitlines():
        fields = line.partition(b"#")[0].split()
        if not fields:
            continue
        kind, *values = fields
        if kind == b"v":
            xyz = tuple(Decimal(value.decode("ascii")) for value in values)
            if len(xyz) != 3 or not all(value.is_finite() for value in xyz):
                raise ValueError(f"Invalid vertex: {line!r}")
            points.append(xyz)
        elif kind == b"g":
            group = tuple(sorted(set(values)))
        elif kind == b"f":
            ids = [int(value.split(b"/", 1)[0]) for value in values]
            indices = tuple(i - 1 if i > 0 else len(points) + i for i in ids)
            if len(ids) != 3 or 0 in ids or not all(0 <= i < len(points) for i in indices):
                raise ValueError(f"Invalid triangle: {line!r}")
            faces.append((indices, group))
        else:
            raise ValueError(f"Unexpected record in RageAsset OBJ: {kind!r}")
    return points, faces


def edge_summary(edges):
    histogram = Counter(edges.values())
    return {
        "distinct_edges": len(edges),
        "incidence_1": histogram[1],
        "incidence_2": histogram[2],
        "incidence_above_2": sum(n for k, n in histogram.items() if k > 2),
        "incidence_histogram": dict(sorted(histogram.items())),
    }


def topology(faces, welding):
    by_triangle = {}
    collapsed = 0
    for ids, group in faces:
        a, b, c = ids if welding is None else tuple(welding[i] for i in ids)
        key = tuple(sorted((a, b, c)))
        if key[0] == key[1] or key[1] == key[2]:
            collapsed += 1
            continue
        reversed_winding = ((a > b) + (a > c) + (b > c)) % 2
        pair = (group, reversed_winding)
        if key not in by_triangle:
            by_triangle[key] = pair
        else:
            prior = by_triangle[key]
            if isinstance(prior, tuple):
                prior = Counter((prior,))
                by_triangle[key] = prior
            prior[pair] += 1

    edges = Counter()
    unique_edges = Counter()
    duplicates = Counter()
    for key, entries in by_triangle.items():
        count = 1
        if isinstance(entries, Counter):
            by_group, by_winding = Counter(), Counter()
            for (group, winding), n in entries.items():
                by_group[group] += n
                by_winding[winding] += n
            count = entries.total()
            pairs = count * (count - 1) // 2
            same_group = sum(n * (n - 1) // 2 for n in by_group.values())
            opposite = by_winding[0] * by_winding[1]
            duplicates.update({
                "families": 1, "faces_in_families": count, "excess_faces": count - 1,
                "same_winding_pairs": pairs - opposite, "opposite_winding_pairs": opposite,
                "same_group_pairs": same_group, "different_group_pairs": pairs - same_group,
            })
        for edge in combinations(key, 2):
            edges[edge] += count
            unique_edges[edge] += 1

    return {
        "faces_with_repeated_vertex_excluded": collapsed,
        "distinct_triangles": len(by_triangle),
        "duplicate_faces": {k: duplicates[k] for k in (
            "families", "faces_in_families", "excess_faces", "same_winding_pairs",
            "opposite_winding_pairs", "same_group_pairs", "different_group_pairs",
        )},
        "edges": edge_summary(edges),
        "edges_after_deduplication": edge_summary(unique_edges),
    }


def parallel(points, faces):
    # Scale finite decimal coordinates to a common exact integer lattice.
    exponent = min(THRESHOLD_EXPONENT, min(
        (v.as_tuple().exponent for point in points for v in point), default=0,
    ))
    largest = max((v.adjusted() for point in points for v in point), default=0)
    with localcontext() as context:
        context.prec = max(1, largest - exponent + 1)
        integer_points = [tuple(int(v.scaleb(-exponent)) for v in point) for point in points]
    threshold = 10 ** (THRESHOLD_EXPONENT - exponent)
    stats = []
    for axis, name in enumerate("xyz"):
        u, v = (k for k in range(3) if k != axis)
        # shortcut: only identical projections of axis-aligned triangles, extend if general overlaps are needed.
        projections = defaultdict(set)
        eligible = 0
        for (ia, ib, ic), _ in faces:
            a, b, c = integer_points[ia], integer_points[ib], integer_points[ic]
            if a[axis] != b[axis] or a[axis] != c[axis]:
                continue
            if (b[u] - a[u]) * (c[v] - a[v]) == (b[v] - a[v]) * (c[u] - a[u]):
                continue
            eligible += 1
            key = tuple(sorted(((a[u], a[v]), (b[u], b[v]), (c[u], c[v]))))
            projections[key].add(a[axis])

        multiple = all_pairs = close_pairs = 0
        for heights in projections.values():
            if len(heights) < 2:
                continue
            multiple += 1
            all_pairs += len(heights) * (len(heights) - 1) // 2
            heights = sorted(heights)
            left = 0
            for right, height in enumerate(heights):
                while height - heights[left] > threshold:
                    left += 1
                close_pairs += right - left
        stats.append({
            "normal_axis": name, "eligible_faces": eligible,
            "distinct_projection_plane_combinations": sum(map(len, projections.values())),
            "projections_at_distinct_heights": multiple,
            "distinct_plane_pairs_with_identical_projection": all_pairs,
            "positive_gap_pairs_at_most_threshold": close_pairs,
        })
    return stats


def audit(raw):
    points, faces = parse_obj(raw)
    vertex_ids = {}
    welding = [vertex_ids.setdefault(point, len(vertex_ids)) for point in points]
    return {
        "vertices": len(points), "faces": len(faces),
        "face_group_sets": len({group for _, group in faces}),
        "distinct_vertex_positions": len(vertex_ids),
        "positions_with_multiple_indices": sum(n > 1 for n in Counter(welding).values()),
        "index_topology": topology(faces, None),
        "exact_coordinate_topology": topology(faces, welding),
        "parallel_projection": parallel(points, faces),
    }


def self_check():
    raw = b"""v 0 0 0
v 1 0 0
v 0 1 0
v 1 1 0
v -0.0 0e-8 0
v 0 0 .000001
v 1 0 .000001
v 0 1 .000001
v 0 0 .000002000001
v 1 0 .000002000001
v 0 1 .000002000001
g A
f 1 2 3
f 2 3 1
f 3 2 4
f 6 7 8
f -3 -2 -1
g B
f 5 3 2
f 1 5 2
"""
    report = audit(raw)
    i = report["index_topology"]
    w = report["exact_coordinate_topology"]
    assert report["positions_with_multiple_indices"] == 1
    assert i["faces_with_repeated_vertex_excluded"] == 0
    assert i["edges"]["incidence_histogram"] == {1: 10, 2: 2, 3: 1, 4: 1}
    assert w["faces_with_repeated_vertex_excluded"] == 1
    assert w["duplicate_faces"] == {
        "families": 1, "faces_in_families": 3, "excess_faces": 2,
        "same_winding_pairs": 1, "opposite_winding_pairs": 2,
        "same_group_pairs": 1, "different_group_pairs": 2,
    }
    assert w["edges"]["incidence_histogram"] == {1: 8, 3: 2, 4: 1}
    assert w["edges_after_deduplication"]["incidence_histogram"] == {1: 10, 2: 1}
    assert report["parallel_projection"][2] == {
        "normal_axis": "z", "eligible_faces": 6,
        "distinct_projection_plane_combinations": 4,
        "projections_at_distinct_heights": 1,
        "distinct_plane_pairs_with_identical_projection": 3,
        "positive_gap_pairs_at_most_threshold": 1,
    }


def build_report(root):
    self_check()
    files = sorted(root.rglob("*.obj"))
    if not files:
        raise ValueError(f"No OBJ files in {root}")
    cached, provenance, outputs = {}, {}, []
    for path in files:
        manifest_path = path.with_name("manifest.json")
        if manifest_path not in provenance:
            raw_manifest = manifest_path.read_bytes()
            provenance[manifest_path] = (sha256(raw_manifest).hexdigest(), json.loads(raw_manifest))
        manifest_digest, manifest = provenance[manifest_path]
        section = manifest["collision"] if path.stem == "collision" else next(
            item for item in manifest["optical"] if item["lod"] == path.stem
        )
        raw = path.read_bytes()
        digest = sha256(raw).hexdigest()
        if digest not in cached:
            cached[digest] = audit(raw)
        metrics = cached[digest]
        for field in ("vertices", "triangles"):
            observed = metrics["faces" if field == "triangles" else field]
            if section[field] != observed:
                raise ValueError(f"Manifest mismatch for {path.name} {field}: {section[field]} != {observed}")
        outputs.append({
            "obj": path.relative_to(root).as_posix(), "obj_sha256": digest, "obj_bytes": len(raw),
            "manifest": manifest_path.relative_to(root).as_posix(), "manifest_sha256": manifest_digest,
            "source_name_reported": manifest["source"], "source_sha256_reported": manifest["sha256"],
            "reader_reported": manifest["reader"], "rsc_version_reported": manifest["rsc_version"],
            "manifest_vertices": section["vertices"], "manifest_faces": section["triangles"],
            "exporter_degenerate_faces_skipped": section["degenerate_faces_skipped"],
            "exporter_omissions": section.get("omitted", {}),
            **metrics,
        })
    return {
        "schema_version": 1, "script_sha256": sha256(Path(__file__).read_bytes()).hexdigest(),
        "synthetic_self_check": "pass", "files": len(outputs), "distinct_obj_sha256": len(cached),
        "parallel_gap_threshold_native_units": f"1e{THRESHOLD_EXPONENT}", "objects": outputs,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("geometry_root", type=Path)
    parser.add_argument("output_json", type=Path)
    args = parser.parse_args()
    if args.output_json.suffix.lower() != ".json" or args.output_json.resolve().is_relative_to(
        args.geometry_root.resolve()
    ):
        parser.error("Provide a .json output outside the geometry directory.")
    report = build_report(args.geometry_root)
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"{report['files']} OBJ, {report['distinct_obj_sha256']} contents, self-check passed")
