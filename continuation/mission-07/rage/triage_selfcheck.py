"""Self-checks of the A4 triage (shot_triage.stage), answering the mission-07 review.

1. Positive control: every pair the near audit recorded must replay to the final stage ('missed' = kept).
   The control is also replayed in the swapped order to measure how often the criterion depends on order.
2. Pair order: stage(A, B) against stage(B, A) on every unexplained pair, and the stage in the order the
   audit used. near_audit keeps faces in ascending ordinal order and sorts each candidate pair by row, so
   it evaluated (min(rep), max(rep)). No unexplained pair may reach 'missed' in that order.
3. Gap symmetry: recompute the shot gap with each triangle's normal from the stored witness ray.
4. Relaxed filters: rerun the box and slab drops in both orders with a sqrt(3)-inflated box and no slab test.
"""
import argparse, csv, gzip, json, math, sys
from collections import Counter
from hashlib import sha256
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import near_audit as na  # noqa: E402
import shot_recall as sr  # noqa: E402
import shot_triage as st  # noqa: E402


def relaxed(A, B):
    """shot_triage.stage with the box inflated by sqrt(3) GAP_MAX and without the slab test."""
    g = na.GAP_MAX
    if not np.all((A.min(0) <= B.max(0) + math.sqrt(3) * g) & (B.min(0) <= A.max(0) + math.sqrt(3) * g)):
        return "box"
    big = 1e300
    saved, na.GAP_MAX = na.GAP_MAX, big
    try:
        # With an unbounded GAP_MAX the box and slab tests pass; the angle test is unchanged.
        result, info = st.stage(A, B)
    finally:
        na.GAP_MAX = saved
    if result == "missed":
        return "beyond_gap_max" if info["gmax"] > g else "missed"
    return result


def unit(T):
    n = np.cross(T[1] - T[0], T[2] - T[0])
    return n / np.linalg.norm(n)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--obj-root", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    a = ap.parse_args()
    if not __debug__:
        ap.error("run with assertions enabled")
    a.output.mkdir(parents=True, exist_ok=False)
    results = json.loads((HERE / "evidence-near" / "private-results.json").read_text())
    control, swapped_control, order, audit, symmetric, relax = (Counter() for _ in range(6))
    per_export = []
    worst_gap_ratio = 0.0
    for res in results:
        i, kind = res["id"], res["kind"]
        verts, faces = sr.parse_obj(a.obj_root / res["obj"])
        tris, ords, rep, _, _ = sr.build_mesh(verts, faces)
        # Rows ascend with the representative ordinal, as in near_audit.faces_of.
        assert all(int(x) < int(y) for x, y in zip(ords, ords[1:])), i
        row = {int(x): n for n, x in enumerate(ords)}
        tri = lambda o: tris[row[rep[o]]].reshape(3, 3)
        local = Counter()
        with gzip.open(HERE / "evidence-near" / f"{i:02d}-near-witnesses.csv.gz", "rt") as fh:
            for r in csv.DictReader(fh):
                p, q = sorted((int(r["ordinal_a"]), int(r["ordinal_b"])))
                # The audit's kept ordinals must also be representatives here for the order argument to hold.
                local["control_rep_mismatch"] += int(rep[p] != p or rep[q] != q)
                s, _ = st.stage(tri(p), tri(q))
                control[(kind, s)] += 1
                local["control_" + s] += 1
                s2, _ = st.stage(tri(q), tri(p))
                swapped_control[(kind, s2)] += 1
                local["control_swapped_" + s2] += 1
        stages = {}
        with gzip.open(HERE / "evidence-triage" / f"{i:02d}-triage.csv.gz", "rt") as fh:
            for r in csv.DictReader(fh):
                stages[(int(r["lo"]), int(r["hi"]))] = r["stage"]
        with gzip.open(HERE / "evidence-shots" / f"{i:02d}-unexplained.csv.gz", "rt") as fh:
            for r in csv.DictReader(fh):
                lo, hi = int(r["lo"]), int(r["hi"])
                A, B = tri(lo), tri(hi)
                s, _ = st.stage(A, B)
                assert s == stages[(lo, hi)], (i, lo, hi)
                swapped, _ = st.stage(B, A)
                order[(kind, s == swapped)] += 1
                if s != swapped:
                    order[(kind, f"{s}->{swapped}")] += 1
                lo_r, hi_r = sorted((rep[lo], rep[hi]))
                raw_is_audit = (rep[lo], rep[hi]) == (lo_r, hi_r)
                s_audit = s if raw_is_audit else swapped
                audit[(kind, "raw_order_is_audit_order", raw_is_audit)] += 1
                audit[(kind, "stage", s_audit)] += 1
                if s != swapped:
                    audit[(kind, "asymmetric_audit_stage", s_audit)] += 1
                o = np.array([st.number(r[f"ray_o{c}"]) for c in "xyz"])
                d = np.array([st.number(r[f"ray_d{c}"]) for c in "xyz"])
                gaps = []
                ts = []
                for T in (A, B):
                    n = unit(T)
                    ts.append(((T[0] - o) @ n) / (d @ n))
                    gaps.append(abs(d @ n))
                dt = abs(ts[1] - ts[0])
                g_lo, g_hi = dt * gaps[0], dt * gaps[1]
                stored = st.number(r["min_gap_m"])
                # The stored gap used one of the two normals; it must match one recomputation.
                match = min(abs(stored - g_lo), abs(stored - g_hi)) <= 1e-9 + 1e-6 * stored
                symmetric[(kind, "stored_gap_matches_one_normal", match)] += 1
                both = max(g_lo, g_hi)
                symmetric[(kind, s, "max_gap_gt_GAP_MAX", both > na.GAP_MAX)] += 1
                if min(g_lo, g_hi) > 0:
                    worst_gap_ratio = max(worst_gap_ratio, both / min(g_lo, g_hi))
                if s in ("box", "slab") or swapped in ("box", "slab"):
                    relax[(kind, s, "raw_order", relaxed(A, B))] += 1
                    relax[(kind, swapped, "swapped_order", relaxed(B, A))] += 1
        per_export.append(dict(id=i, kind=kind, **local))
        print(i, kind, dict(local), flush=True)

    def flat(counter):
        return {"|".join(map(str, key)): value for key, value in sorted(counter.items(), key=str)}
    public = dict(schema=1, algorithm_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                  triage_sha256=sha256((HERE / "shot_triage.py").read_bytes()).hexdigest(),
                  positive_control=flat(control),
                  positive_control_not_kept=sum(v for (k, s), v in control.items() if s != "missed"),
                  positive_control_rep_mismatch=sum(p.get("control_rep_mismatch", 0) for p in per_export),
                  positive_control_swapped=flat(swapped_control),
                  positive_control_swapped_not_kept=sum(v for (k, s), v in swapped_control.items() if s != "missed"),
                  pair_order=flat(order), audit_order=flat(audit),
                  audit_order_missed=sum(v for key, v in audit.items() if key[1] == "stage" and key[2] == "missed"),
                  gap_symmetry=flat(symmetric),
                  worst_normal_gap_ratio=worst_gap_ratio, relaxed_box_slab=flat(relax))
    (a.output / "aggregate.json").write_text(json.dumps(public, indent=2) + "\n")
    (a.output / "private-selfcheck.json").write_text(json.dumps(per_export, indent=2) + "\n")
    print("positive control not kept", public["positive_control_not_kept"],
          "swapped not kept", public["positive_control_swapped_not_kept"],
          "audit order missed", public["audit_order_missed"])
    assert public["positive_control_rep_mismatch"] == 0
    assert public["positive_control_not_kept"] == 0 and public["audit_order_missed"] == 0


if __name__ == "__main__":
    main()
