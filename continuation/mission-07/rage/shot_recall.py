"""Independent ray-shot recall check of the near-coplanar overlap audit (mission 07, A4)."""
import argparse, csv, gzip, hashlib, json, math, subprocess, sys, time
from collections import defaultdict
from fractions import Fraction
from pathlib import Path
import numpy as np

COS2 = math.cos(math.radians(2.0))
NRAYS = 16384
GAPS = [("g_eq_0", 0.0), ("g_le_sqrt3U", None), ("g_le_1e-6", 1e-6), ("g_le_1e-3", 1e-3), ("g_le_0.05", 0.05)]
CLASSES = ["witnessed", "duplicate", "via_representative", "unexplained"]


def parse_obj(path):
    verts, faces = [], []
    with open(path, "r", encoding="utf-8", errors="strict") as fh:
        for line in fh:
            if not line or line[0] == "#":
                continue
            tok = line.split()
            if not tok:
                continue
            if tok[0] == "v":
                verts.append(tuple(float(np.float32(float(x))) for x in tok[1:4]))
            elif tok[0] == "f":
                if len(tok) != 4:
                    raise SystemExit(f"non-triangle face in {path}: {line.strip()}")
                idx = []
                for s in tok[1:]:
                    k = int(s.split("/")[0])
                    idx.append(k - 1 if k > 0 else len(verts) + k)
                faces.append(tuple(idx))
    return verts, faces


def exact_collinear(a, b, c):
    A = [Fraction(x) for x in a]; B = [Fraction(x) for x in b]; C = [Fraction(x) for x in c]
    e1 = [B[i] - A[i] for i in range(3)]; e2 = [C[i] - A[i] for i in range(3)]
    cr = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
    return not any(cr)


def build_mesh(verts, faces):
    """Return tris (n,9), ordinals, rep map {ordinal: kept ordinal}, key per ordinal, stats."""
    first, weld = {}, []
    for p in verts:
        weld.append(first.setdefault(p, len(first)))
    unique = list(first)
    seen, kept, rep, key_of = {}, [], {}, {}
    stats = defaultdict(int)
    for ordinal, raw in enumerate(faces, 1):
        tri = tuple(weld[v] for v in raw)
        key = tuple(sorted(tri))
        if key[0] == key[1] or key[1] == key[2]:
            stats["repeated_corner"] += 1
            continue
        if key in seen:
            stats["duplicate"] += 1
            rep[ordinal] = seen[key]
            key_of[ordinal] = key
            continue
        a, b, c = (unique[i] for i in tri)
        pa, pb, pc = (np.array(x) for x in (a, b, c))
        e1, e2 = pb - pa, pc - pa
        cr = np.cross(e1, e2)
        if np.linalg.norm(cr) <= 1e-9 * np.linalg.norm(e1) * np.linalg.norm(e2):
            if exact_collinear(a, b, c):
                stats["collinear"] += 1
                continue
        seen[key] = ordinal
        rep[ordinal] = ordinal
        key_of[ordinal] = key
        kept.append((ordinal, a, b, c))
    # all nondegenerate faces incl. duplicates go to the caster
    rows = []
    for ordinal, raw in enumerate(faces, 1):
        if ordinal in rep:
            tri = tuple(weld[v] for v in raw)
            rows.append((ordinal, unique[tri[0]], unique[tri[1]], unique[tri[2]]))
    stats["nondegenerate_incl_dup"] = len(rows)
    ords = np.array([r[0] for r in rows], dtype=np.int32)
    tris = np.array([list(r[1]) + list(r[2]) + list(r[3]) for r in rows], dtype=np.float64).reshape(-1, 9)
    return tris, ords, rep, key_of, dict(stats)


def unit_normals(tris):
    e1 = tris[:, 3:6] - tris[:, 0:3]; e2 = tris[:, 6:9] - tris[:, 0:3]
    n = np.cross(e1, e2)
    return n / np.linalg.norm(n, axis=1)[:, None], np.linalg.norm(n, axis=1) / 2


def make_rays(tris, ords, seed, nrays=NRAYS):
    rng = np.random.default_rng(seed)
    nrm, area = unit_normals(tris)
    cdf = np.cumsum(area); cdf /= cdf[-1]
    fi = np.minimum(np.searchsorted(cdf, rng.random(nrays), side="right"), len(tris) - 1)
    r1, r2 = rng.random(nrays), rng.random(nrays)
    s = np.sqrt(r1)
    w0, w1, w2 = 1 - s, s * (1 - r2), s * r2
    T = tris[fi]
    p = w0[:, None] * T[:, 0:3] + w1[:, None] * T[:, 3:6] + w2[:, None] * T[:, 6:9]
    n = nrm[fi]
    half = nrays // 2
    d = np.zeros((nrays, 3))
    # tilted -n
    pol = np.radians(rng.random(half) * 60.0)
    az = rng.random(half) * 2 * np.pi
    nn = n[:half]
    a = np.where(np.abs(nn[:, 0:1]) < 0.9, np.array([[1.0, 0, 0]]), np.array([[0, 1.0, 0]]))
    u = np.cross(nn, a); u /= np.linalg.norm(u, axis=1)[:, None]
    v = np.cross(nn, u)
    d[:half] = (np.cos(pol)[:, None] * -nn + np.sin(pol)[:, None] * (np.cos(az)[:, None] * u + np.sin(az)[:, None] * v))
    # uniform sphere with rejection |d.n|<0.1
    need = nrays - half
    got = np.zeros((0, 3))
    idx = np.arange(half, nrays)
    out = np.zeros((need, 3)); filled = np.zeros(need, bool)
    while not filled.all():
        c = rng.normal(size=(need, 3)); c /= np.linalg.norm(c, axis=1)[:, None]
        ok = (~filled) & (np.abs(np.einsum("ij,ij->i", c, n[half:])) >= 0.1)
        out[ok] = c[ok]; filled |= ok
    d[half:] = out
    d /= np.linalg.norm(d, axis=1)[:, None]
    o = p - 10.0 * d
    return o, d, ords[fi]


def run_caster(exe, tris, ords, o, d, work):
    work.mkdir(parents=True, exist_ok=True)
    tdt = np.dtype([("v", "<f8", 9), ("o", "<i4")], align=False)
    arr = np.zeros(len(tris), dtype=tdt); arr["v"] = tris; arr["o"] = ords
    arr.tofile(work / "tris.bin")
    np.concatenate([o, d], axis=1).astype("<f8").tofile(work / "rays.bin")
    r = subprocess.run([str(exe), str(work / "tris.bin"), str(work / "rays.bin"), str(work / "hits.bin")],
                       capture_output=True, text=True)
    print(r.stdout.strip()); print(r.stderr.strip())
    if r.returncode:
        raise SystemExit(f"caster exit {r.returncode}")
    hdt = np.dtype([("ray", "<i4"), ("ord", "<i4"), ("t", "<f8"), ("dn", "<f8")])
    return np.fromfile(work / "hits.bin", dtype=hdt)


def pair_analysis(hits, tris, ords, rep, key_of, witness, o, d):
    nrm, _ = unit_normals(tris)
    row = {int(x): i for i, x in enumerate(ords)}
    pairs = {}  # (lo,hi) -> [mingap, ndet, ray]
    ndet = 0
    order = np.argsort(hits["ray"], kind="stable")
    h = hits[order]
    bounds = np.flatnonzero(np.diff(h["ray"])) + 1
    for g in np.split(np.arange(len(h)), bounds) if len(h) else []:
        if len(g) < 2:
            continue
        for ii in range(len(g)):
            for jj in range(ii + 1, len(g)):
                a, b = h[g[ii]], h[g[jj]]
                if a["ord"] == b["ord"]:
                    continue
                na, nb = nrm[row[int(a["ord"])]], nrm[row[int(b["ord"])]]
                if abs(float(na @ nb)) < COS2:
                    continue
                gap = abs(a["t"] - b["t"]) * abs(a["dn"])
                if gap > 0.05:
                    continue
                key = (min(int(a["ord"]), int(b["ord"])), max(int(a["ord"]), int(b["ord"])))
                ndet += 1
                e = pairs.get(key)
                if e is None:
                    pairs[key] = [gap, 1, int(a["ray"])]
                else:
                    e[1] += 1
                    if gap < e[0]:
                        e[0] = gap; e[2] = int(a["ray"])
    cls = {}
    for (lo, hi) in pairs:
        if (lo, hi) in witness:
            c = "witnessed"
        elif key_of[lo] == key_of[hi]:
            c = "duplicate"
        else:
            rl, rh = rep[lo], rep[hi]
            m = (min(rl, rh), max(rl, rh))
            c = "via_representative" if (rl == rh or m in witness) else "unexplained"
        cls[(lo, hi)] = c
    return pairs, cls, ndet, row


def ulp_of(tris, row, lo, hi):
    m = max(np.abs(tris[row[lo]]).max(), np.abs(tris[row[hi]]).max())
    return float(np.spacing(np.float32(m)))


def breakdown(pairs, cls, tris, row, which):
    out = {"pairs": 0, "detections": 0}
    for n, _ in GAPS:
        out[n] = 0
    for k, (g, nd, _) in pairs.items():
        if cls[k] != which:
            continue
        out["pairs"] += 1; out["detections"] += nd
        U = ulp_of(tris, row, *k)
        for n, th in GAPS:
            t = math.sqrt(3) * U if th is None else th
            if (g == 0.0) if n == "g_eq_0" else (g <= t):
                out[n] += 1
    return out


def selftest(exe, work):
    A = [(0, 0, 0), (4, 0, 0), (0, 4, 0)]
    B = [(1, 1, 0), (5, 1, 0), (1, 5, 0)]
    C = [(0, 0, 1e-4), (4, 0, 1e-4), (0, 4, 1e-4)]
    D = [(0, 0, 0.1), (4, 0, 0.1), (0, 4, 0.1)]
    E = [A[0], A[2], A[1]]
    verts = [v for t in (A, B, C, D, E) for v in t]
    verts = [tuple(float(np.float32(x)) for x in v) for v in verts]
    faces = [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(5)]
    tris, ords, rep, key_of, st = build_mesh(verts, faces)
    assert st["duplicate"] == 1 and rep[5] == 1, (st, rep)
    witness = {(1, 2), (1, 3), (2, 3)}
    o, d, tgt = make_rays(tris, ords, 12345, 4096)
    hits = run_caster(exe, tris, ords, o, d, work / "selftest")
    pairs, cls, _, row = pair_analysis(hits, tris, ords, rep, key_of, set(), o, d)
    for k in [(1, 2), (1, 3), (2, 3)]:
        assert k in pairs, ("missing", k, sorted(pairs))
    assert all(4 not in k for k in pairs), sorted(pairs)
    assert cls[(1, 5)] == "duplicate", cls
    pairs2, cls2, _, _ = pair_analysis(hits, tris, ords, rep, key_of, witness, o, d)
    assert cls2[(1, 2)] == "witnessed" and cls2[(2, 5)] == "via_representative" and cls2[(3, 5)] == "via_representative", cls2
    assert cls2[(1, 5)] == "duplicate"
    print("selftest PASS pairs=", sorted(pairs), "classes=", {str(k): v for k, v in cls2.items()})


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--R", required=True); ap.add_argument("--obj-root", required=True)
    a = ap.parse_args()
    t0 = time.time()
    R = Path(a.R); root = Path(a.obj_root)
    exe = R / "build-shots" / "shot_caster.exe"
    ev = R / "evidence-shots"
    selftest(exe, R / "build-shots")
    results = json.load(open(R / "evidence-near" / "private-results.json"))
    rows, agg = [], {}
    for res in results:
        i = res["id"]; ts = time.time()
        print(f"== export {i} {res['obj']} ({res['kind']})", flush=True)
        verts, faces = parse_obj(root / res["obj"])
        tris, ords, rep, key_of, st = build_mesh(verts, faces)
        witness = set()
        with gzip.open(R / "evidence-near" / f"{i:02d}-near-witnesses.csv.gz", "rt") as fh:
            for r in csv.DictReader(fh):
                witness.add((int(r["ordinal_a"]), int(r["ordinal_b"])))
        o, d, tgt = make_rays(tris, ords, 70000 + i)
        hits = run_caster(exe, tris, ords, o, d, R / "build-shots" / f"{i:02d}")
        tgt_hit = int(len(set(zip(hits["ray"].tolist(), hits["ord"].tolist())) & set(zip(range(NRAYS), tgt.tolist()))))
        pairs, cls, ndet, row = pair_analysis(hits, tris, ords, rep, key_of, witness, o, d)
        row_out = {"id": i, "obj": res["obj"], "kind": res["kind"], "faces_input": len(faces),
                   "mesh_stats": st, "witness_pairs": len(witness), "rays": NRAYS, "hits": int(len(hits)),
                   "target_face_hit_rays": tgt_hit, "detections": ndet, "distinct_pairs": len(pairs), "classes": {}}
        for c in CLASSES:
            row_out["classes"][c] = breakdown(pairs, cls, tris, row, c)
        # overall gap breakdown across all pairs
        allb = {"pairs": len(pairs)}
        for n, _ in GAPS:
            allb[n] = 0
        for k, (g, nd, _) in pairs.items():
            U = ulp_of(tris, row, *k)
            for n, th in GAPS:
                t = math.sqrt(3) * U if th is None else th
                if (g == 0.0) if n == "g_eq_0" else (g <= t):
                    allb[n] += 1
        row_out["gap_all_pairs"] = allb
        un = [k for k, c in cls.items() if c == "unexplained"]
        row_out["unexplained_pairs"] = len(un)
        with gzip.open(ev / f"{i:02d}-unexplained.csv.gz", "wt", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["lo", "hi", "min_gap_m", "U_m", "detections", "ray_ox", "ray_oy", "ray_oz", "ray_dx", "ray_dy", "ray_dz"])
            for k in sorted(un):
                g, nd, ry = pairs[k]
                w.writerow([k[0], k[1], float(g), float(ulp_of(tris, row, *k)), nd, *map(float, o[ry]), *map(float, d[ry])])
        row_out["seconds"] = round(time.time() - ts, 2)
        rows.append(row_out)
        print(json.dumps({k: v for k, v in row_out.items() if k not in ("obj",)}, default=str), flush=True)
    json.dump(rows, open(ev / "private-shots.json", "w"), indent=1)
    # aggregate by kind
    ag = {}
    for r in rows:
        k = ag.setdefault(r["kind"], {"exports": 0, "rays": 0, "hits": 0, "target_face_hit_rays": 0, "detections": 0,
                                      "distinct_pairs": 0, "classes": {c: {"pairs": 0, "detections": 0, **{n: 0 for n, _ in GAPS}} for c in CLASSES},
                                      "gap_all_pairs": {"pairs": 0, **{n: 0 for n, _ in GAPS}}})
        k["exports"] += 1
        for f in ("rays", "hits", "target_face_hit_rays", "detections", "distinct_pairs"):
            k[f] += r[f]
        for c in CLASSES:
            for f, v in r["classes"][c].items():
                k["classes"][c][f] += v
        for f, v in r["gap_all_pairs"].items():
            k["gap_all_pairs"][f] += v
    agg = {"by_kind": ag, "seeds": {"formula": "70000 + id", "ids": [r["id"] for r in rows]}, "rays_per_export": NRAYS,
           "gap_breakdown_note": "cumulative counts of distinct pairs by minimum local gap",
           "sha256": {"shot_recall.py": sha(R / "shot_recall.py"), "shot_caster.cpp": sha(R / "shot_caster.cpp")},
           "wall_seconds": round(time.time() - t0, 2)}
    json.dump(agg, open(ev / "aggregate.json", "w"), indent=1)
    print("wall_seconds", agg["wall_seconds"])
    print("unexplained per export", {r["id"]: r["unexplained_pairs"] for r in rows})


if __name__ == "__main__":
    main()
