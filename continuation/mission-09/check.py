import argparse
import csv
import gzip
import json
import random
from collections import Counter
from pathlib import Path

import numpy as np

from exact_projection import Q, measure, rational
from run import NEAR, ROOT, STAGES, Predicate, inventory, load_mesh, mesh_pairs, pairs_from, sha, write


def check(directory, library, root):
    report = json.loads((directory / "summary.json").read_bytes())
    assert report["binary_sha256"] == sha(library)
    predicate = Predicate(library)
    generator = random.Random(9017)
    counts, decisions, stages = Counter(), [], Counter()
    errors = {"area": 0., "width": 0., "gap": 0.}
    with gzip.open(directory / "rational-sample.csv.gz", "xt", encoding="ascii", newline="") as stream:
        detail = csv.writer(stream)
        detail.writerow(["export", "a", "b", "stratum", "native", "exact", "area_delta", "width_delta", "gap_delta"])
        for export, source in inventory(root):
            n = export["id"]
            if n not in {r["id"] for r in report["exports"]}:
                continue
            old = pairs_from(NEAR / f"{n:02d}-near-witnesses.csv.gz", "ordinal_a", "ordinal_b")
            new = pairs_from(directory / f"{n:02d}-overlaps.csv.gz", "a", "b")
            groups = {"gained": sorted(new-old), "kept": sorted(old & new)}
            with gzip.open(directory / f"{n:02d}-changes.csv.gz", "rt", encoding="ascii") as changes:
                for row in csv.DictReader(changes):
                    if row["change"] == "lost":
                        groups.setdefault("lost/" + row["stage"], []).append((int(row["a"]), int(row["b"])))
            sampled = [(group, pair) for group, ids in groups.items()
                       for pair in generator.sample(ids, min(len(ids), 64))]
            if not sampled:
                continue
            tris, ids = load_mesh(root, source)
            geometry = mesh_pairs(tris, ids, [pair for _, pair in sampled])
            status, values = predicate.classify(geometry)
            for (group, pair), (a, b), code, v in zip(sampled, geometry, status, values, strict=True):
                counts[group] += 1
                native = STAGES[code]
                ulp = np.spacing(np.float32(max(np.abs(a).max(), np.abs(b).max())))
                exact, area, width, gap = measure(rational(a), rational(b),
                                                  tuple(Q(float(d)) for d in v[6:9]),
                                                  Q(float(ulp)), Q(.05))
                deltas = (v[0]-area, v[1]-width, v[3]-gap)
                detail.writerow([n, *pair, group, native, exact, *map(float, deltas)])
                if native != exact:
                    stages[f"{native}/{exact}"] += 1
                if (native == "overlap") != (exact == "overlap"):
                    decisions.append([n, *pair, group, native, exact])
                if native in ("overlap", "gap") and exact in ("overlap", "gap"):
                    for kind, delta in zip(errors, deltas, strict=True):
                        errors[kind] = max(errors[kind], abs(float(delta)))
    result = {"sampled": sum(counts.values()), "strata": counts, "stage_disagreements": stages,
              "decision_disagreements": decisions, "max_metric_deltas": errors,
              "oracle_sha256": sha(Path(__file__).with_name("exact_projection.py")),
              "checker_sha256": sha(Path(__file__))}
    write(directory / "rational-check.json", result)
    print(result)
    assert not decisions, decisions


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Exact independent polygon check on a stratified audit sample.")
    parser.add_argument("directory", type=Path)
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--root", type=Path, default=ROOT)
    args = parser.parse_args()
    check(args.directory, args.library, args.root)
