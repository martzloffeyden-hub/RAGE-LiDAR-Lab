"""Verify the synthetic benchmark outputs and record their counts and hashes."""

from collections import defaultdict
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import Struct


BUILD = Path(__file__).resolve().parent / "build"
RECORD = Struct("<ffffIIBB")


def verify_maturation():
    with (BUILD / "maturation.csv").open(newline="", encoding="ascii") as stream:
        frames = list(csv.DictReader(stream))
    shots = [int(row["shots"]) for row in frames]
    assert [int(row["frame"]) for row in frames] == list(range(120))
    assert 4810 <= min(shots) <= max(shots) <= 4830
    assert sum(shots) == 578704
    timing = {}
    for column in frames[0]:
        if column.endswith("_ms"):
            values = sorted(float(row[column]) for row in frames)
            assert all(math.isfinite(value) and value > 0 for value in values)
            timing[column] = {
                "p50": values[len(values) // 2],
                "p95": values[math.ceil(len(values) * 0.95) - 1],
                "p99": values[math.ceil(len(values) * 0.99) - 1],
            }
    detectors = {}
    for mode in ("legacy", "pinhole", "beam"):
        detected = [int(row[f"{mode}_detected"]) for row in frames]
        assert all(0 <= count <= total for count, total in zip(detected, shots))
        assert sum(detected) > 0
        detectors[mode] = sum(detected)
        for row in frames:
            elapsed = sum(float(row[column]) for column in (
                "input_vertices_ms", "mesh_refit_ms", "pose_refit_ms", "sensor_ms", f"{mode}_ms"
            ))
            assert math.isclose(elapsed, float(row[f"{mode}_total_ms"]), rel_tol=0, abs_tol=0.000004)
    return {
        "frames": len(frames),
        "scheduled_shots_per_mode": sum(shots),
        "shots_per_frame": [min(shots), max(shots)],
        "detected_shots_per_mode": detectors,
        "percentiles_ms": timing,
    }


def main():
    rows = defaultdict(list)
    with (BUILD / "benchmark.csv").open(newline="", encoding="ascii") as stream:
        for row in csv.DictReader(stream):
            assert all(math.isfinite(float(value)) and float(value) > 0 for key, value in row.items() if key.endswith("_ms"))
            counts = tuple(int(row[key]) for key in ("rays", "echoes", "mobile_echoes"))
            assert 0 <= counts[2] <= counts[1] <= counts[0]
            rows[row["mode"]].append(counts)
    assert set(rows) == {"static-1", "motion-1", "motion-4", "motion-4-60hz"}
    assert all(len(samples) == 32 for samples in rows.values())
    assert len(set(rows["motion-1"] + rows["motion-4"])) == 1
    exact = rows["motion-4"][0]
    assert exact[0] == 28939 and exact[2] > 100
    assert all(pair[2] == 0 for pair in rows["static-1"])
    tick_min = min(item[0] for item in rows["motion-4-60hz"])
    tick_max = max(item[0] for item in rows["motion-4-60hz"])
    assert 4810 <= tick_min <= tick_max <= 4830

    header, marker, payload = (BUILD / "dense-motion.ply").read_bytes().partition(b"end_header\n")
    assert marker and f"element vertex {exact[1]}\n".encode() in header
    assert len(payload) == exact[1] * RECORD.size
    previous = -1
    rings, mobile_points = set(), 0
    for x, y, z, signal, t, instance, ring, echo in RECORD.iter_unpack(payload):
        assert all(math.isfinite(v) for v in (x, y, z, signal)) and signal > 0
        assert previous <= t < 100000000 and 0 <= ring < 16 and echo == 0
        previous = t
        rings.add(ring)
        mobile_points += instance != 1
    assert len(rings) == 16 and mobile_points == exact[2]

    targets = ("lidar_lab.dll", "lidar_bench.exe", "lidar_maturation.exe", "exemple_c.exe", "abi-resultat.txt",
               "resultats.txt", "benchmark.csv", "dense-motion.ply", "maturation.csv", "maturation-resultats.txt")
    output = {"rays_per_full_turn": exact[0], "rays_per_window_60_hz": [tick_min, tick_max],
              "ply_points": exact[1], "ply_points_on_moving_instances": exact[2],
              "ply_rings": sorted(rings), "benchmark_samples_per_mode": 32,
              "maturation": verify_maturation(),
              "sha256": {name: sha256((BUILD / name).read_bytes()).hexdigest() for name in targets}}
    (BUILD / "validation.json").write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
