"""Explain each A4 'unexplained' ray-shot pair by the first near-audit stage that drops it.

A pair the near audit should have recorded but did not is reported as 'missed'.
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

STAGES = ("angle", "box", "slab", "touching_or_separated", "clip_empty", "sliver", "beyond_gap_max", "missed")


def number(text):
    return float(text.removeprefix("np.float64(").removesuffix(")"))


def stage(A, B):
    """Replay near_audit.near_overlaps for one pair of (3,3) triangles in winding order."""
    na_, nb_ = (np.cross(T[1] - T[0], T[2] - T[0]) for T in (A, B))
    na_, nb_ = na_ / np.linalg.norm(na_), nb_ / np.linalg.norm(nb_)
    cosine = float(na_ @ nb_)
    if abs(cosine) < na.COS_MAX:
        return "angle", {}
    g = na.GAP_MAX
    if not np.all((A.min(0) <= B.max(0) + g) & (B.min(0) <= A.max(0) + g)):
        return "box", {}
    for P, Q, n in ((A, B, na_), (B, A, nb_)):
        d = (Q - P[0]) @ n
        if not (np.abs(d).min() <= g or (d.min() < 0 < d.max())):
            return "slab", {}
    k = int(np.abs(na_).argmax())
    a2, b2 = na.project(A[None], k), na.project(B[None], k)
    pen = float(na.penetration(a2, b2)[0])
    if pen <= 0:
        return "touching_or_separated", dict(pen=pen)
    P2, Q2 = a2[0], b2[0]
    if (P2[1, 0] - P2[0, 0]) * (P2[2, 1] - P2[0, 1]) - (P2[1, 1] - P2[0, 1]) * (P2[2, 0] - P2[0, 0]) < 0:
        P2 = P2[[0, 2, 1]]
    poly = na.clip(Q2, P2)
    if not poly:
        return "clip_empty", {}
    area, width = na.area_width(poly)
    ulp = float(np.spacing(np.float32(max(np.abs(A).max(), np.abs(B).max()))))
    if width <= na.WIDTH_U * ulp or area == 0:
        return "sliver", dict(width_U=width / ulp)
    u, v = [m for m in range(3) if m != k]

    def height(T, n, pt):
        return T[0][k] - (n[u] * (pt[0] - T[0][u]) + n[v] * (pt[1] - T[0][v])) / n[k]
    gmax = max(abs((height(B, nb_, pt) - height(A, na_, pt)) * abs(na_[k])) for pt in poly)
    if gmax > g:
        return "beyond_gap_max", dict(gmax=gmax)
    return "missed", dict(gmax=gmax)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--obj-root", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    a = ap.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    results = json.loads((HERE / "evidence-near" / "private-results.json").read_text())
    per_export, totals, gmax_hist = [], {}, {}
    for res in results:
        i, kind = res["id"], res["kind"]
        verts, faces = sr.parse_obj(a.obj_root / res["obj"])
        tris, ords, rep, _, _ = sr.build_mesh(verts, faces)
        row = {int(x): n for n, x in enumerate(ords)}
        tri = lambda o: tris[row[rep[o]]].reshape(3, 3)
        counts, extra = Counter(), []
        with gzip.open(HERE / "evidence-shots" / f"{i:02d}-unexplained.csv.gz", "rt") as fh:
            for r in csv.DictReader(fh):
                lo, hi = int(r["lo"]), int(r["hi"])
                s, info = stage(tri(lo), tri(hi))
                counts[s] += 1
                if s in ("beyond_gap_max", "missed"):
                    gmax_hist.setdefault(kind, Counter())[
                        "<=0.1" if info["gmax"] <= .1 else "<=0.5" if info["gmax"] <= .5 else ">0.5"] += 1
                extra.append([lo, hi, rep[lo], rep[hi], s, number(r["min_gap_m"]), number(r["U_m"]),
                              int(r["detections"]), *(f"{v:.9g}" for v in info.values())])
        with gzip.open(a.output / f"{i:02d}-triage.csv.gz", "wt", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["lo", "hi", "rep_lo", "rep_hi", "stage", "local_gap_m", "U_m", "detections", "detail"])
            w.writerows(extra)
        per_export.append(dict(id=i, kind=kind, unexplained=sum(counts.values()), **counts))
        bucket = totals.setdefault(kind, Counter())
        bucket.update(counts)
        print(i, kind, dict(counts), flush=True)
    public = dict(schema=1, algorithm_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                  stages=STAGES, totals={k: dict(v) for k, v in totals.items()},
                  gmax_of_dropped={k: dict(v) for k, v in gmax_hist.items()},
                  missed=sum(v["missed"] for v in totals.values()))
    (a.output / "aggregate.json").write_text(json.dumps(public, indent=2) + "\n")
    (a.output / "private-triage.json").write_text(json.dumps(per_export, indent=2) + "\n")
    print("missed", public["missed"])


if __name__ == "__main__":
    main()
