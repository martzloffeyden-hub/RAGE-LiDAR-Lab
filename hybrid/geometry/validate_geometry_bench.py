"""Verify workload counts, BVH work, timing closure, and equivalent ray outputs."""

import argparse
from collections import defaultdict
import csv
import json
from math import ceil, isfinite
from pathlib import Path


def verify(path):
    groups = defaultdict(list)
    with path.open(newline="", encoding="ascii") as file:
        for row in csv.DictReader(file):
            key = (row["policy"], int(row["rigid_bodies"]), int(row["deforming_bodies"]))
            groups[key].append(row)

    expected = {("automatic", 333, 0), ("automatic", 333, 8),
                ("automatic", 1024, 48), ("preserve_tree", 1024, 48)}
    assert set(groups) == expected, "missing workload"
    summary = {}
    for (policy, rigid, dynamic), rows in groups.items():
        assert [int(row["window"]) for row in rows] == list(range(120))
        assert sum(int(row["shots"]) for row in rows) == 578704
        assert all(int(row["mesh_builds"]) == 0 and int(row["vertex_updates"]) == 2 * dynamic for row in rows)
        for row in rows:
            published, traced, total = (float(row[key]) for key in ("publish_ms", "trace_and_schedule_ms", "total_ms"))
            assert all(isfinite(t) and t >= 0 for t in (published, traced, total))
            assert abs(published + traced - total) <= 2e-6
            assert int(row["pose_rebuilds"]) + int(row["pose_refits"]) == 2
            assert 0 < int(row["optical_hits"]) <= int(row["shots"])
            assert 0 <= int(row["ray_digest"], 16) < 2**64
        case = f"{policy}_{rigid}_{dynamic}"
        summary[case] = {
            "windows": len(rows),
            "shots": sum(int(row["shots"]) for row in rows),
            "optical_hits": sum(int(row["optical_hits"]) for row in rows),
            "pose_tree_rebuilds": sum(int(row["pose_rebuilds"]) for row in rows),
            "consolidated_layers": sum(int(row["consolidated_layers"]) for row in rows),
            "p95_ms": {
                name: sorted(float(row[name]) for row in rows)[ceil(.95 * len(rows)) - 1]
                for name in ("publish_ms", "trace_and_schedule_ms", "total_ms")
            },
        }
    left, right = groups["automatic", 1024, 48], groups["preserve_tree", 1024, 48]
    assert [(row["optical_hits"], row["ray_digest"]) for row in left] == [
        (row["optical_hits"], row["ray_digest"]) for row in right
    ], "layers returned different rays under the two pose strategies"
    assert summary["automatic_1024_48"]["pose_tree_rebuilds"] == 240
    assert summary["preserve_tree_1024_48"]["pose_tree_rebuilds"] == 2
    return {"equivalent_dense_windows": len(left), "scenarios": summary}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    options = parser.parse_args()
    print(json.dumps(verify(options.csv), indent=2))
