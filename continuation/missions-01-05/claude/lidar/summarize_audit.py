"""Summarize order_audit CSVs: order dependence per kernel / experiment / regime / API, and
agreement between the canonical kernel and the original kernel's front-to-back output."""
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

AUDIT = Path(sys.argv[1])
KERNELS = ("median", "mesh", "canon_median", "canon_mesh")
data = {k: list(csv.DictReader((AUDIT / f"order-{k}.csv").open())) for k in KERNELS}
summary = {}
for k, rows in data.items():
    agg = defaultdict(lambda: {"scenes": 0, "order_dependent": 0, "echo_count_dependent": 0, "orders": 0,
                               "orders_differing": 0})
    for r in rows:
        a = agg[f"{r['experiment']}/{r['regime']}/{r['api']}"]
        a["scenes"] += 1
        a["orders"] += int(r["orders"])
        a["orders_differing"] += int(r["orders_differing_from_front_to_back"])
        a["order_dependent"] += int(r["distinct_outputs"]) > 1
        a["echo_count_dependent"] += r["min_echoes"] != r["max_echoes"]
    summary[k] = dict(agg)

# canonical vs original front-to-back (same geometry, same tree)
agree = {}
for orig, canon in (("median", "canon_median"), ("mesh", "canon_mesh")):
    c = defaultdict(lambda: [0, 0])
    examples = []
    for a, b in zip(data[orig], data[canon], strict=True):
        assert (a["experiment"], a["seed"], a["api"]) == (b["experiment"], b["seed"], b["api"])
        key = f"{a['experiment']}/{a['regime']}/{a['api']}"
        same = a["front_to_back_output"] == b["front_to_back_output"]
        c[key][0] += same
        c[key][1] += 1
        if not same and len(examples) < 6:
            examples.append({"key": key, "seed": a["seed"], "original_front_to_back": a["front_to_back_output"],
                             "canonical": b["front_to_back_output"]})
    agree[f"{canon}_vs_{orig}_front_to_back"] = {"by_group": {k: f"{v[0]}/{v[1]}" for k, v in c.items()},
                                                 "examples_of_disagreement": examples}

out = {"order_dependence": summary, "canonical_agreement": agree}
(AUDIT / "summary.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
for k, groups in summary.items():
    print("==", k)
    for g, a in sorted(groups.items()):
        print(f"  {g:55s} scenes={a['scenes']:4d} order-dep={a['order_dependent']:4d} "
              f"count-dep={a['echo_count_dependent']:4d} orders_diff={a['orders_differing']}/{a['orders']}")
for k, v in agree.items():
    print("==", k)
    for g, s in sorted(v["by_group"].items()):
        print(f"  {g:55s} {s}")
    for e in v["examples_of_disagreement"]:
        print("   ex:", e)
