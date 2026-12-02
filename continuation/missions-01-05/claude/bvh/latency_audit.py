"""Independent re-analysis of Codex mission-04 BVH latency samples (read-only on evidence).

Questions:
  1. Is the latency distribution dominated by scan phase rather than by the split variant?
  2. How uncertain is a p95 estimated from 40 samples (bootstrap CI)?
  3. Paired comparison median vs SAH on identical (block, run) scans.
  4. Do the two series agree within their own uncertainty?
"""
import csv
import json
import random
import statistics
import sys
from collections import defaultdict
from pathlib import Path

EVID = Path(sys.argv[1])  # mission-04 lidar dir
OUT = Path(sys.argv[2])
SERIES = {"serie1": EVID / "evidence/samples.csv", "serie2": EVID / "evidence-confirmed/samples.csv"}


def pct(values, q):
    # Same definition as Codex percentile? we use nearest-rank on sorted list (linear interp below).
    s = sorted(values)
    k = (len(s) - 1) * q
    f = int(k)
    c = min(f + 1, len(s) - 1)
    return s[f] + (s[c] - s[f]) * (k - f)


def boot_ci(values, stat, n=20000, seed=1):
    rng = random.Random(seed)
    vals = [stat([rng.choice(values) for _ in values]) for _ in range(n)]
    vals.sort()
    return vals[int(.025 * n)], vals[int(.975 * n)]


report = {}
for name, path in SERIES.items():
    rows = [r for r in csv.DictReader(path.open()) if r["mode"] == "speed" and r["warmup"] == "0"]
    by = defaultdict(list)
    phase = defaultdict(list)
    paired = defaultdict(dict)
    for r in rows:
        t = float(r["submit_ms"])
        by[(r["case"], r["variant"])].append(t)
        phase[(r["case"], r["variant"], r["phase"])].append(t)
        paired[(r["case"], r["block"], r["run"])][r["variant"]] = t
    res = {}
    for (case, var), ts in sorted(by.items()):
        lo, hi = boot_ci(ts, lambda v: pct(v, .95))
        res[f"{case}/{var}"] = {"n": len(ts), "p50": statistics.median(ts), "p95_interp": pct(ts, .95),
                                "p95_boot95ci": [lo, hi], "le20": sum(t <= 20 for t in ts),
                                "by_phase_median": {p: statistics.median(phase[(case, var, p)])
                                                    for p in sorted({k[2] for k in phase if k[:2] == (case, var)})},
                                "by_phase_n": {p: len(phase[(case, var, p)])
                                               for p in sorted({k[2] for k in phase if k[:2] == (case, var)})}}
    # paired median vs both
    for case in ("fixed-512", "local-512"):
        diffs = [v["both"] - v["median"] for k, v in paired.items() if k[0] == case and "both" in v and "median" in v]
        wins = sum(d < 0 for d in diffs)
        lo, hi = boot_ci(diffs, statistics.median)
        res[f"{case}/paired_both_minus_median"] = {"n": len(diffs), "median_diff_ms": statistics.median(diffs),
                                                   "median_diff_boot95ci": [lo, hi], "both_faster": wins}
    report[name] = res

OUT.write_text(json.dumps(report, indent=1), encoding="utf-8")
for name, res in report.items():
    print("==", name)
    for k, v in res.items():
        if "paired" in k:
            print(f"  {k}: n={v['n']} median_diff={v['median_diff_ms']:.2f} CI={v['median_diff_boot95ci'][0]:.2f}..{v['median_diff_boot95ci'][1]:.2f} both_faster={v['both_faster']}")
        else:
            ph = " ".join(f"p{p}:{m:.1f}" for p, m in v["by_phase_median"].items())
            print(f"  {k}: p50={v['p50']:.2f} p95={v['p95_interp']:.2f} CI95=[{v['p95_boot95ci'][0]:.2f},{v['p95_boot95ci'][1]:.2f}] le20={v['le20']} | {ph}")
