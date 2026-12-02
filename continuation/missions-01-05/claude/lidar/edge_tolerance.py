"""How large must the same-surface fusion tolerance be? (Claude counter-expertise)

Replicates the kernel's Moller-Trumbore test (same formulas, same tolerances, IEEE double, evaluation
order of lidar_lab.cpp) on rays aimed exactly at the SHARED EDGE of two triangles of one mesh.
Measures: both triangles hit (double hit, the case the 1 um fusion exists for), exactly one, none
(leak), and |d1 - d2| for double hits, across geometry offset M, range R and incidence angle.
Usage: python -B edge_tolerance.py OUT.json
"""
import json
import sys

import numpy as np

rng = np.random.default_rng(20261201)
N = 200_000


def dot(a, b):
    return a[..., 0] * b[..., 0] + a[..., 1] * b[..., 1] + a[..., 2] * b[..., 2]


def cross(a, b):
    return np.stack([a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1],
                     a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2],
                     a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]], axis=-1)


def mt(o, d, a, b, c):
    e0, e1 = b - a, c - a
    n = cross(e0, e1)
    area = np.sqrt(n[..., 0] ** 2 + n[..., 1] ** 2 + n[..., 2] ** 2)  # hypot-like; only scales epsilon
    eps = area * 1e-14
    p = cross(d, e1)
    det = dot(e0, p)
    ok = np.abs(det) > eps
    inv = 1.0 / np.where(ok, det, 1.0)
    s = o - a
    u = dot(s, p) * inv
    ok &= (u >= -1e-12) & (u <= 1.0 + 1e-12)
    q = cross(s, e0)
    v = dot(d, q) * inv
    ok &= (v >= -1e-12) & (u + v <= 1.0 + 1e-12)
    dist = dot(e1, q) * inv
    ok &= dist >= 1e-8
    return np.where(ok, dist, np.inf)


def unit(v):
    return v / np.sqrt(dot(v, v))[..., None]


results = []
for M in (1.0, 100.0, 1000.0):
    for R in (1.0, 10.0, 100.0, 1000.0):
        # shared edge a-b, random size 0.05..5 m, patch centred M metres from the mesh origin
        centre = unit(rng.normal(size=(N, 3))) * M
        size = 10 ** rng.uniform(np.log10(.05), np.log10(5), size=(N, 1))
        a = centre + unit(rng.normal(size=(N, 3))) * size
        b = centre + unit(rng.normal(size=(N, 3))) * size
        edge = unit(b - a)
        side = unit(cross(edge, rng.normal(size=(N, 3))))
        # fold angle between the two triangles: coplanar (0) to 90 degrees
        fold = rng.uniform(0, np.pi / 2, size=(N, 1)) * (rng.random((N, 1)) < .7)
        normal = cross(edge, side)
        c = (a + b) / 2 + side * size
        dvec = side * -np.cos(fold) + normal * np.sin(fold)
        d_ = (a + b) / 2 + dvec * size
        t = rng.uniform(.05, .95, size=(N, 1))
        target = a + (b - a) * t
        # incidence: angle from the (first) triangle normal, up to 89.9 degrees, signed side
        inc = np.arccos(rng.uniform(np.cos(np.radians(89.9)), 1, size=(N, 1)))
        az = rng.uniform(0, 2 * np.pi, size=(N, 1))
        nrm = unit(normal) * np.where(rng.random((N, 1)) < .5, 1, -1)
        direction_out = unit(nrm * np.cos(inc) + (edge * np.cos(az) + side * np.sin(az)) * np.sin(inc))
        origin = target + direction_out * R
        d = -direction_out
        n2 = dot(d, d)
        d = np.where((np.abs(n2 - 1) <= 1e-12)[..., None], d, d * (1 / np.sqrt(n2))[..., None])
        d1 = mt(origin, d, a, b, c)
        d2 = mt(origin, d, b, a, d_)
        h1, h2 = np.isfinite(d1), np.isfinite(d2)
        both = h1 & h2
        gap = np.abs(d1[both] - d2[both])
        grazing = np.degrees(inc[both, 0]) > 89
        coplanar = fold[:, 0] == 0
        n2u = unit(cross(b - a, d_ - a))
        cos2 = np.abs(dot(n2u, d))
        idx = np.argsort(-np.where(both, np.abs(np.where(both, d1 - d2, 0)), -1))[:5]
        worst = [{"gap_m": float(abs(d1[i] - d2[i])), "fold_deg": float(np.degrees(fold[i, 0])),
                  "incidence_tri1_deg": float(np.degrees(inc[i, 0])),
                  "incidence_tri2_deg": float(np.degrees(np.arccos(min(1.0, cos2[i])))),
                  "edge_size_m": float(size[i, 0])} for i in idx]
        results.append({
            "offset_M_m": M, "range_R_m": R, "rays": N,
            "double_hits": int(both.sum()), "single_hits": int((h1 ^ h2).sum()), "leaks": int((~h1 & ~h2).sum()),
            "max_abs_d1_minus_d2_m": float(gap.max()) if gap.size else None,
            "p999_abs_d1_minus_d2_m": float(np.quantile(gap, .999)) if gap.size else None,
            "max_abs_diff_grazing_gt89deg_m": float(gap[grazing].max()) if grazing.any() else None,
            "double_hits_beyond_1um": int((gap > 1e-6).sum()),
            "max_relative_to_range": float((gap / R).max()) if gap.size else None,
            "coplanar_rays": int(coplanar.sum()), "leaks_coplanar": int((~h1 & ~h2 & coplanar).sum()),
            "leaks_folded": int((~h1 & ~h2 & ~coplanar).sum()),
            "double_hits_beyond_1um_coplanar": int(((np.abs(np.where(both, d1 - d2, 0)) > 1e-6) & coplanar).sum()),
            "worst_double_hits": worst,
        })
        r = results[-1]
        print(f"M={M:6.0f} R={R:6.0f} double={r['double_hits']:6d} single={r['single_hits']:6d} leaks={r['leaks']:4d} "
              f"max|dd|={r['max_abs_d1_minus_d2_m']:.3e} p99.9={r['p999_abs_d1_minus_d2_m']:.3e} >1um={r['double_hits_beyond_1um']} leaks_coplanar={r['leaks_coplanar']}/{r['coplanar_rays']} worst={r['worst_double_hits'][0]}")
with open(sys.argv[1], "w", encoding="utf-8") as f:
    json.dump({"method": __doc__, "seed": 20261201, "results": results}, f, indent=1)
