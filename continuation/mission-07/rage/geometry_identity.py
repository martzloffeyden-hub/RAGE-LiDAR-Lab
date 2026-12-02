"""Detect exported OBJ contents that differ in bytes but carry the same triangle geometry.

Positions are parsed as binary32 (the exports use a round-trip binary32 format). Two hashes per export:
ordered  - vertex array and face index array as written;
canonical - multiset of triangles as coordinate triples, each rotated to start at its smallest corner
            (winding kept), sorted; independent of vertex and face order.
"""
import argparse, json, sys
from collections import Counter, defaultdict
from hashlib import sha256
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import shot_recall as sr  # noqa: E402


def hashes(verts, faces):
    V = np.asarray(verts, dtype=np.float64)
    F = np.asarray(faces, dtype=np.int64)
    ordered = sha256(V.tobytes() + b"|" + F.tobytes()).hexdigest()
    T = V[F]  # (n, 3, 3)
    keys = [tuple(map(tuple, t)) for t in T]
    canon = []
    for k in keys:
        i = min(range(3), key=lambda j: k[j])
        canon.append(k[i:] + k[:i])
    canon.sort()
    canonical = sha256(np.asarray(canon, dtype=np.float64).tobytes()).hexdigest()
    return ordered, canonical, len(V), len(F)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--obj-root", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    a = ap.parse_args()
    if not __debug__:
        ap.error("run with assertions enabled")
    a.output.mkdir(parents=True, exist_ok=False)
    results = json.loads((HERE / "evidence-near" / "private-results.json").read_text())
    private = []
    for res in results:
        verts, faces = sr.parse_obj(a.obj_root / res["obj"])
        ordered, canonical, nv, nf = hashes(verts, faces)
        private.append(dict(id=res["id"], kind=res["kind"], vertices=nv, faces=nf, ordered=ordered, canonical=canonical))
        print(res["id"], res["kind"], nv, nf, ordered[:12], canonical[:12], flush=True)
    groups = defaultdict(list)
    for p in private:
        groups[(p["kind"], p["canonical"])].append(p["id"])
    public = dict(schema=1, algorithm_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                  unique_byte_contents=len(results),
                  distinct_ordered_geometry=len({p["ordered"] for p in private}),
                  distinct_canonical_geometry=len({p["canonical"] for p in private}),
                  per_kind={k: dict(contents=sum(1 for p in private if p["kind"] == k),
                                    canonical=len({p["canonical"] for p in private if p["kind"] == k}),
                                    group_sizes=sorted((len(v) for (kk, _), v in groups.items() if kk == k), reverse=True))
                            for k in sorted({p["kind"] for p in private})})
    # Totals over all byte contents and over one representative (lowest id) per canonical geometry.
    keep = {min(v) for v in groups.values()}
    near = {r["id"]: r for r in results}
    shots = {r["id"]: r for r in json.loads((HERE / "evidence-shots" / "private-shots.json").read_text())}
    triage = {r["id"]: r for r in json.loads((HERE / "evidence-triage" / "private-triage.json").read_text())}
    def g(d, *keys):
        # Result counters are sparse: an absent key is a zero count.
        for k in keys[:-1]:
            d = d.get(k, {})
        return d.get(keys[-1], 0)
    fields = {
        "m06_positive_area_pairs": lambda i: g(near[i], "decimal_mission_06", "positive_area_pairs"),
        "m06_t_candidates": lambda i: g(near[i], "decimal_mission_06", "collinear_supported_interior_vertices"),
        "m06_opposite_side_vertices": lambda i: g(near[i], "decimal_mission_06", "coplanar_opposite_side_vertices"),
        "dyadic_positive_area_pairs": lambda i: g(near[i], "dyadic", "positive_area_pairs"),
        "near_overlaps": lambda i: g(near[i], "near", "overlaps"),
        "near_exact_overlaps": lambda i: g(near[i], "near", "exact_overlaps"),
        "near_crossing": lambda i: g(near[i], "near", "crossing_overlaps"),
        "near_opposite_facing": lambda i: g(near[i], "near", "overlaps_opposite_facing"),
        "slivers": lambda i: g(near[i], "near", "sliver") + g(near[i], "near", "exact_sliver"),
        "shot_rays": lambda i: g(shots[i], "rays"),
        "shot_detections": lambda i: g(shots[i], "detections"),
        "shot_distinct_pairs": lambda i: g(shots[i], "distinct_pairs"),
        "shot_unexplained_pairs": lambda i: g(shots[i], "classes", "unexplained", "pairs"),
        "triage_unexplained": lambda i: g(triage[i], "unexplained"),
    }
    public["totals"] = {k: {name: dict(all=sum(f(p["id"]) for p in private if p["kind"] == k),
                                       one_per_geometry=sum(f(p["id"]) for p in private if p["kind"] == k and p["id"] in keep))
                            for name, f in fields.items()}
                        for k in sorted({p["kind"] for p in private})}
    # Every "all" total must equal an independently written aggregate, so a misspelt sparse key cannot read as zero.
    near_agg = json.loads((HERE / "evidence-near" / "aggregate.json").read_text())["aggregate"]
    shot_agg = json.loads((HERE / "evidence-shots" / "aggregate.json").read_text())["by_kind"]
    triage_agg = json.loads((HERE / "evidence-triage" / "aggregate.json").read_text())["totals"]
    near_names = dict(m06_positive_area_pairs="decimal_positive_area_pairs",
                      m06_opposite_side_vertices="decimal_opposite_side_vertices",
                      dyadic_positive_area_pairs="dyadic_positive_area_pairs",
                      **{f: f for f in ("near_overlaps", "near_exact_overlaps", "near_crossing",
                                        "near_opposite_facing", "slivers")})
    shot_paths = dict(shot_rays=("rays",), shot_detections=("detections",), shot_distinct_pairs=("distinct_pairs",),
                      shot_unexplained_pairs=("classes", "unexplained", "pairs"))
    for k, tot in public["totals"].items():
        for field, name in near_names.items():
            assert tot[field]["all"] == near_agg[k][name], (k, field)
        for field, path in shot_paths.items():
            assert tot[field]["all"] == g(shot_agg[k], *path) > 0, (k, field)
        assert tot["triage_unexplained"]["all"] == sum(triage_agg[k].values()), (k, "triage")
    # Mission 06 published 864 positive-area pairs, 294 T candidates and 22 opposite-side vertices.
    for field, published in (("m06_positive_area_pairs", 864), ("m06_t_candidates", 294),
                             ("m06_opposite_side_vertices", 22)):
        assert sum(t[field]["all"] for t in public["totals"].values()) == published, field
    (a.output / "aggregate.json").write_text(json.dumps(public, indent=2) + "\n")
    (a.output / "private-geometry.json").write_text(json.dumps(dict(exports=private,
        groups=[v for v in groups.values() if len(v) > 1]), indent=2) + "\n")
    print(json.dumps(public))


if __name__ == "__main__":
    main()
