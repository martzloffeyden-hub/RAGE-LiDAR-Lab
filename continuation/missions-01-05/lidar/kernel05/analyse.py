"""Audit matching and calculate phase-stratified, paired timing differences."""

import argparse
import csv
import json
import random
import statistics
from collections import defaultdict
from pathlib import Path

VARIANTS = "legacy", "median", "mesh", "both"
SIGNATURE = "builds", "shots", "echoes", "revision_echoes", "flagged", "signature"
STAGES = "submit_ms", "mesh_build_ns", "geometry_ns", "trace_ns"
REPS = 3000
SEED = 120105


def read(path):
    with path.open(newline="", encoding="ascii") as f:
        return list(csv.DictReader(f))


def quantile(values, q):
    v = sorted(values)
    index = (len(v) - 1) * q
    j = int(index)
    return v[j] + (index - j) * (v[min(j + 1, len(v) - 1)] - v[j])


def interval(values):
    return [quantile(values, .025), quantile(values, .975)]


def milliseconds(record, field):
    value = float(record[field])
    return value / 1e6 if field.endswith("_ns") else value


def compare(records, reference, candidate, samples):
    """Keep the original scan, phase and execution block paired in every resample."""
    med, p95 = statistics.median, lambda row: quantile(row, .95)
    result = {}
    for field in STAGES:
        ref, test = ([milliseconds(record[name], field) for record in records]
                     for name in (reference, candidate))
        deltas = [b - a for a, b in zip(ref, test, strict=True)]
        if not any(deltas) and not any(ref):
            result[field] = dict(reference_p50_ms=0, candidate_p50_ms=0, reference_p95_ms=0,
                                 candidate_p95_ms=0, paired_p50_delta_ms=0, paired_p50_ci95_ms=[0, 0],
                                 p95_delta_ms=0, p95_ci95_ms=[0, 0], candidate_faster=0, nonzero=False)
            continue
        boot_median = [med([deltas[j] for j in indices]) for indices in samples]
        boot_p95 = [p95([test[j] for j in indices]) - p95([ref[j] for j in indices]) for indices in samples]
        result[field] = dict(reference_p50_ms=med(ref), candidate_p50_ms=med(test),
                             reference_p95_ms=p95(ref), candidate_p95_ms=p95(test),
                             paired_p50_delta_ms=med(deltas), paired_p50_ci95_ms=interval(boot_median),
                             p95_delta_ms=p95(test) - p95(ref), p95_ci95_ms=interval(boot_p95),
                             candidate_faster=sum(x < 0 for x in deltas), nonzero=True)
    result["within_20_ms"] = {name: sum(milliseconds(pair[name], "submit_ms") <= 20 for pair in records)
                              for name in (reference, candidate)}
    return result


def run(folder):
    orders = json.loads((folder / "environment.json").read_text(encoding="utf-8"))["benchmark_orders"]
    matched, signatures = defaultdict(dict), {}
    for row in read(folder / "samples.csv"):
        block, position, scan, phase = (int(row[k]) for k in ("block", "position", "run", "phase"))
        scene, mode = row["case"], row["variant"]
        assert orders[block % len(orders)][position] == mode and phase == scan % 5
        assert row["warmup"] == str(int(scan < 2)) and 0 <= scan < 12
        key = (scene, scan, mode)
        signature = tuple(row[k] for k in SIGNATURE)
        assert signatures.setdefault(key, signature) == signature, key
        assert mode not in matched[scene, scan, block], (scene, scan, block, mode)
        matched[scene, scan, block][mode] = row
        assert all(milliseconds(row, stage) >= 0 for stage in STAGES)
        assert float(row["mesh_build_ns"]) <= float(row["geometry_ns"]), row
        assert float(row["geometry_ns"]) + float(row["trace_ns"]) <= float(row["submit_ms"]) * 1e6 + 1, row
    blocks = 1 + max(k[2] for k in matched)
    assert blocks >= 4 and blocks % len(orders) == 0
    scenes = sorted({key[0] for key in matched})
    assert len(matched) == len(scenes) * 12 * blocks
    for pair in matched.values():
        assert set(pair) == set(VARIANTS)
    changed = []
    for scene in scenes:
        for scan in range(12):
            ref = signatures[scene, scan, "median"]
            for name in ("mesh", "both"):
                assert ref == signatures[scene, scan, name], (scene, scan, name)
            base = signatures[scene, scan, "legacy"]
            if base != ref:
                changed.append(dict(scene=scene, scan=scan, difference={key: [a, b]
                                    for key, a, b in zip(SIGNATURE, base, ref, strict=True) if a != b}))

    r = random.Random(SEED)
    # Each bootstrap sample resamples full blocks, within the four balanced orders.
    classes = [list(range(i, blocks, len(orders))) for i in range(len(orders))]
    draws = [[r.choice(c) for c in classes for _ in c] for _ in range(REPS)]
    groups = {}
    for scene in scenes:
        for phase in ["all", "0", "1", "2", "3", "4"]:
            scans = [i for i in range(2, 12) if phase == "all" or i % 5 == int(phase)]
            paired = [matched[scene, i, b] for b in range(blocks) for i in scans]
            stride = len(scans)
            samples = [[b * stride + i for b in draw for i in range(stride)] for draw in draws]
            groups[f"{scene}/{phase}"] = dict(pairs=len(paired), comparisons={
                "median-minus-legacy": compare(paired, "legacy", "median", samples),
                "mesh-minus-median": compare(paired, "median", "mesh", samples),
                "both-minus-median": compare(paired, "median", "both", samples),
            })

    return dict(blocks=blocks, interval_draws=REPS, seed=SEED, shots_matching_between_corrected_bvhs=True,
                unique_dense_signatures=len(scenes)*12, historical_changes=changed, timings=groups)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("evidence", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if not __debug__:
        p.error("assertions are required")
    result = run(args.evidence)
    with args.output.open("x", encoding="utf-8", newline="\n") as f:
        json.dump(result, f, indent=2)
        f.write("\n")
    print("blocks", result["blocks"], "dense signatures per kernel", result["unique_dense_signatures"],
          "changed versus legacy", len(result["historical_changes"]))
    for name in ("fixed-512/all", "local-512/all", "local-512/0", "local-512/4"):
        report = result["timings"][name]
        print(name, "scans", report["pairs"])
        for contrast, stages in report["comparisons"].items():
            end_to_end = stages["submit_ms"]
            print(contrast, "paired p50 delta / p95 delta / build p50 delta / trace p50 delta (ms)",
                  *(round(value, 3) for value in (end_to_end["paired_p50_delta_ms"], end_to_end["p95_delta_ms"],
                  stages["mesh_build_ns"]["paired_p50_delta_ms"], stages["trace_ns"]["paired_p50_delta_ms"])))


if __name__ == "__main__":
    main()
