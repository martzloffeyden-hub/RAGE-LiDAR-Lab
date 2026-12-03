import csv
import gzip
import json
from collections import Counter, defaultdict

import numpy as np


def contact_from_projection(poly, gaps):
    if not poly:
        return "empty"
    zeroes = gaps.count(0)
    crosses = min(gaps) < 0 < max(gaps)
    if zeroes == len(poly):
        return ("point", "segment")[len(poly)-1] if len(poly) < 3 else "area"
    if len(poly) > 2 and (crosses or zeroes > 1):
        return "segment"
    if crosses or zeroes:
        return "point"
    return "empty"


def direct_contact(a, b, exact):
    """Independent 3-D edge/plane intersections, plus a coplanar control."""
    pa, ca = exact.plane(a)
    pb, cb = exact.plane(b)
    if not any(exact.cross(pa, pb)):
        if exact.dot(pa, b[0]) != ca:
            return "empty"
        k = max(range(3), key=lambda i: abs(pa[i]))
        u, v = (i for i in range(3) if i != k)
        return exact.dimension(len(exact.intersection([(p[u], p[v]) for p in a],
                                                      [(p[u], p[v]) for p in b])))

    def inside(p, polygon, normal):
        return all(exact.dot(normal, exact.cross(exact.sub(y, x), exact.sub(p, x))) >= 0
                   for x, y in exact.edges(polygon))

    hits = set()
    for subject, clipper, normal, offset in ((a, b, pb, cb), (b, a, pa, ca)):
        for x, y in exact.edges(subject):
            sx, sy = exact.dot(normal, x)-offset, exact.dot(normal, y)-offset
            if sx == 0 and inside(x, clipper, normal):
                hits.add(x)
            if exact.opposite(sx, sy):
                point = tuple((sx*q-sy*p)/(sx-sy) for p, q in zip(x, y, strict=True))
                if inside(point, clipper, normal):
                    hits.add(point)
    return "empty" if not hits else "point" if len(hits) == 1 else "segment"


def self_test(exact):
    base = np.array([[0,0,0], [2,0,0], [0,2,0]], dtype=float)
    touching_edge = base * [1, -1, 1]
    tilted = base.copy()
    tilted[:, 2] = (tilted[:, 0]-1)/128
    pivot = base.copy()
    pivot[:, 2] = (pivot[:, 0]+pivot[:, 1])/128
    cases = [
        (base, base+[3,0,0], "empty", "empty"),
        (base, base+[2,0,0], "point", "point"),
        (base, touching_edge, "segment", "segment"),
        (base, base[::-1], "area", "area"),
        (base, base+[0,0,2**-38], "area", "empty"),
        (base, tilted, "area", "segment"),
        (base, pivot, "area", "point"),
        (base, touching_edge+[0,0,2**-38], "segment", "empty"),
    ]
    for p, q, projection, contact in cases:
        a, b = exact.rational(p), exact.rational(q)
        for direction in ((0,0,1), (exact.Q(1,17), exact.Q(1,33), 1)):
            poly, gaps, *_ = exact.projected_pair(a, b, direction)
            assert contact_from_projection(poly, gaps) == direct_contact(a, b, exact) == contact
            if direction == (0,0,1):
                assert exact.dimension(len(poly)) == projection
    return len(cases)*2


def analyze(output, previous, symmetric, predicate, root, inventory, audit, exact):
    results = json.loads((symmetric / "summary.json").read_bytes())["exports"]
    assert len(results) == 18
    per_kind = defaultdict(Counter)
    key_stage = defaultdict(Counter)
    confirmations = 0
    with gzip.open(output / "unexplained-contacts.csv.gz", "wt", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["export", "kind", "raw_a", "raw_b", "rep_a", "rep_b", "legacy_stage",
                         "legacy_projection_exact", "symmetric_projection_exact", "contact_3d",
                         "symmetric_stage", "old_ray_gap", "detections"])
        for export, source in inventory:
            i = export["id"]
            with gzip.open(previous / f"{i:02d}-triage.csv.gz", "rt", encoding="ascii") as file:
                # The historical detail field may span several columns. Only its prefix is used.
                records = list(csv.DictReader(file))
            if not records:
                continue
            ids = [(int(r["rep_lo"]), int(r["rep_hi"])) for r in records]
            tris, ordinals = audit.load_mesh(root, source)
            pairs = audit.mesh_pairs(tris, ordinals, ids)
            stages, measures = predicate.classify(pairs)
            audited = audit.pairs_from(symmetric / f"{i:02d}-overlaps.csv.gz", "a", "b")
            bucket = per_kind[export["kind"]]
            for row, pair, (p, q), state, values in zip(records, ids, pairs, stages, measures, strict=True):
                old_stage = row["stage"]
                new_stage = audit.STAGES[state]
                assert (tuple(sorted(pair)) in audited) == (new_stage == "overlap"), (i, pair)
                a, b = exact.rational(p), exact.rational(q)
                normal, _ = exact.plane(a)
                axis = max(range(3), key=lambda k: abs(normal[k]))
                legacy = tuple(exact.Q(int(j == axis)) for j in range(3))
                plane, gaps, *_ = exact.projected_pair(a, b, legacy)
                old_dimension = exact.dimension(len(plane))
                relation = contact_from_projection(plane, gaps)
                assert relation == direct_contact(a, b, exact), (i, pair)
                direction = tuple(exact.Q(float(d)) for d in values[6:9])
                if any(direction):
                    polygon, signed, *_ = exact.projected_pair(a, b, direction)
                    new_dimension = exact.dimension(len(polygon))
                    assert contact_from_projection(polygon, signed) == relation, (i, pair)
                else:
                    new_dimension = "angle_excluded"
                confirmations += 1
                bucket.update({"records": 1, f"legacy/{old_stage}": 1, f"old_projection/{old_dimension}": 1,
                               f"new_projection/{new_dimension}": 1, f"contact/{relation}": 1,
                               f"new/{new_stage}": 1})
                key_stage[old_stage].update({"records": 1, f"contact/{relation}": 1,
                                             f"old_projection/{old_dimension}": 1,
                                             f"new/{new_stage}": 1})
                writer.writerow([i, export["kind"], row["lo"], row["hi"], *pair, old_stage,
                                 old_dimension, new_dimension, relation, new_stage, row["local_gap_m"],
                                 row["detections"]])
    assert confirmations == 2245 and key_stage["touching_or_separated"]["records"] == 2101
    return {"records": confirmations, "independent_contact_disagreements": 0,
            "by_kind": dict(per_kind), "by_legacy_stage": dict(key_stage)}
