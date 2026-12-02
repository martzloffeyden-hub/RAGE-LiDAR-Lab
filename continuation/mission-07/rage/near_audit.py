"""Float32 provenance, dyadic exact audit and near-coincident overlaps in RAGE OBJ exports.

The exporter prints binary32 coordinates as short decimals. Mission 06 audited the decimal
values exactly. This audit (1) tests whether every token is the shortest decimal of its
binary32 value, (2) repeats the Mission 06 exact audit on the binary32 values and
(3) measures the gap between near-parallel faces whose projections overlap, in units of the
binary32 spacing U of the largest coordinate involved. A face pair that is coplanar before
rounding to binary32 has a gap of at most sqrt(3) U over the overlap.
"""

import argparse
import csv
import gzip
import json
import math
import sys
from collections import Counter, defaultdict
from decimal import ROUND_HALF_UP, Decimal
from fractions import Fraction
from hashlib import sha256
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
for candidate in (HERE.parents[1] / "mission-06-2026-12-02" / "rage", HERE.parents[1] / "mission-06" / "rage"):
    if (candidate / "mesh_junctions.py").is_file():
        sys.path.insert(0, str(candidate))
        break
import mesh_junctions as mj  # noqa: E402  (Mission 06 module, used unchanged)

COS_MAX = math.cos(math.radians(2.0))   # near-parallel faces only
GAP_MAX = 0.05                          # m, upper bound of the recorded gaps
WIDTH_U = 16                            # overlaps narrower than 16 U are contacts or slivers
U_EDGES = (math.sqrt(3), 4, 16, 64, 256, 1024, 2**14, 2**17, 2**20, math.inf)
M_EDGES = (1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2, math.inf)


# ---------------------------------------------------------------- binary32 provenance

def nearest_float32(value):
    """Exactly rounded binary32 value of a Decimal, checked against double rounding."""
    x = float(value)                       # correctly rounded binary64
    f = np.float32(x)
    ulp = float(np.spacing(np.abs(f))) if f != 0 else float(np.spacing(np.float32(0)))
    if abs(x - float(f)) < (0.5 - 1e-6) * ulp:
        return f, False
    exact = Fraction(value)
    options = [f, np.nextafter(f, np.float32(np.inf)), np.nextafter(f, np.float32(-np.inf))]
    best = min(options, key=lambda c: (abs(Fraction(float(c)) - exact),
                                       int(np.array(c).view(np.uint32)) & 1))
    return best, bool(best != f)


def significant(exact, digits):
    """Round half away from zero to a number of significant digits, as .NET formatting does."""
    if exact == 0:
        return exact
    return exact.quantize(Decimal(1).scaleb(exact.adjusted() - digits + 1), rounding=ROUND_HALF_UP)


def dotnet_r(f):
    """Single.ToString("R") of .NET Framework: G7 when it round-trips, otherwise G9."""
    exact = Decimal(float(f))
    short = significant(exact, 7)
    return short if nearest_float32(short)[0] == f else significant(exact, 9)


def provenance(points):
    values = {item for p in points for item in p}
    digits = Counter()
    stats = Counter(tokens=3 * len(points), unique_values=len(values))
    for value in values:
        normal = value.normalize()
        count = len(normal.as_tuple().digits) if normal != 0 else 1
        digits[count] += 1
        f, corrected = nearest_float32(value)
        stats["double_rounding_corrections"] += corrected
        shortest = Decimal(np.format_float_scientific(f, unique=True))
        stats["shortest_binary32"] += shortest == value
        stats["dotnet_r_format"] += dotnet_r(f) == value
        stats["roundtrip_9_digits"] += Decimal("%.9g" % float(f)) == value
        stats["exact_binary32"] += Fraction(float(f)) == Fraction(value)
    stats["max_significant_digits"] = max(digits)
    stats["significant_digits"] = {str(k): digits[k] for k in sorted(digits)}
    return dict(stats)


# ---------------------------------------------------------------- dyadic exact audit

def dyadic_integerize(points):
    ratios = [[item.as_integer_ratio() for item in p] for p in points]
    shift = max(den.bit_length() - 1 for p in ratios for _, den in p)
    return [tuple(num << (shift - (den.bit_length() - 1)) for num, den in p) for p in ratios], -shift


def faces_of(integers, floats, faces):
    """Weld exact binary32 positions and keep nondegenerate distinct faces with their winding."""
    first, weld = {}, []
    for p in integers:
        weld.append(first.setdefault(p, len(first)))
    unique = list(first)
    coords = np.zeros((len(unique), 3))
    for p, i in zip(floats, weld):
        coords[i] = p
    kept, seen, stats = [], {}, Counter()
    for ordinal, raw in enumerate(faces, 1):
        tri = tuple(weld[v] for v in raw)
        key = tuple(sorted(tri))
        if key[0] == key[1] or key[1] == key[2]:
            stats["repeated_corner_faces"] += 1
            continue
        if key in seen:
            stats["duplicate_faces"] += 1
            other = seen[key]
            same = (tri in ((other[0], other[1], other[2]), (other[1], other[2], other[0]),
                            (other[2], other[0], other[1])))
            stats["duplicate_same_winding" if same else "duplicate_opposite_winding"] += 1
            continue
        a, b, c = (unique[i] for i in tri)
        if not any(mj.cross(mj.sub(b, a), mj.sub(c, a))):
            stats["collinear_faces"] += 1
            continue
        seen[key] = tri
        kept.append((ordinal, tri))
    stats["nondegenerate_faces"] = len(kept)
    stats["welded_vertices"] = len(unique)
    return unique, coords, kept, stats


# ---------------------------------------------------------------- near-coincident overlaps

def candidate_pairs(lo, hi, gap):
    """All face pairs whose boxes, inflated by gap, overlap."""
    center, half = (lo + hi) / 2, (hi - lo) / 2
    size = half.max(axis=1)
    level = np.ceil(np.log2(np.maximum(size, 2.0**-30))).astype(int)
    classes = {k: np.flatnonzero(level == k) for k in np.unique(level)}
    trees = {k: cKDTree(center[idx]) for k, idx in classes.items()}
    out = []
    keys = sorted(classes)
    for x, k in enumerate(keys):
        for m in keys[x:]:
            radius = 2.0**k + 2.0**m + gap
            if k == m:
                pairs = trees[k].query_pairs(radius, p=np.inf, output_type="ndarray")
                i, j = classes[k][pairs[:, 0]], classes[k][pairs[:, 1]]
            else:
                sparse = trees[k].sparse_distance_matrix(trees[m], radius, p=np.inf, output_type="ndarray")
                i, j = classes[k][sparse["i"]], classes[m][sparse["j"]]
            keep = np.all((lo[i] <= hi[j] + gap) & (lo[j] <= hi[i] + gap), axis=1)
            out.append(np.stack([i[keep], j[keep]], axis=1))
    pairs = np.concatenate(out) if out else np.zeros((0, 2), int)
    return np.sort(pairs, axis=1)


def project(tri, axis):
    keep = [k for k in range(3) if k != axis]
    return tri[..., keep]


def penetration(a2, b2):
    """Smallest projected overlap over the six edge normals (negative if separated)."""
    best = np.full(len(a2), np.inf)
    for poly in (a2, b2):
        for e in range(3):
            edge = poly[:, (e + 1) % 3] - poly[:, e]
            axis = np.stack([-edge[:, 1], edge[:, 0]], axis=1)
            length = np.linalg.norm(axis, axis=1)
            pa = np.einsum("nkd,nd->nk", a2, axis)
            pb = np.einsum("nkd,nd->nk", b2, axis)
            lap = np.minimum(pa.max(1), pb.max(1)) - np.maximum(pa.min(1), pb.min(1))
            best = np.minimum(best, lap / np.where(length > 0, length, np.inf))
    return best


def clip(subject, clipper):
    poly = list(map(tuple, subject))
    for i in range(3):
        a, b = clipper[i], clipper[(i + 1) % 3]
        def side(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        out = []
        for j, p in enumerate(poly):
            q = poly[(j + 1) % len(poly)]
            sp, sq = side(p), side(q)
            if sp >= 0:
                out.append(p)
            if (sp >= 0) != (sq >= 0):
                t = sp / (sp - sq)
                out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
        poly = out
        if len(poly) < 3:
            return []
    return poly


def area_width(poly):
    n = len(poly)
    area = 0.5 * sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    width = math.inf
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if length == 0:
            continue
        far = max(abs((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])) for p in poly) / length
        width = min(width, far)
    return abs(area), width


def exact_coplanar(unique, ta, tb):
    a0, a1, a2 = (unique[i] for i in ta)
    n = mj.cross(mj.sub(a1, a0), mj.sub(a2, a0))
    return all(mj.dot(n, mj.sub(unique[i], a0)) == 0 for i in tb)


def bin_of(value, edges):
    for k, edge in enumerate(edges):
        if value <= edge:
            return k
    return len(edges)


def near_overlaps(unique, coords, kept, emit, decimal_pairs):
    ordinals = np.array([o for o, _ in kept])
    tris = coords[np.array([t for _, t in kept])]           # (n, 3, 3) in winding order
    lo, hi = tris.min(axis=1), tris.max(axis=1)
    normal = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    stats = Counter()
    start = perf_counter()
    pairs = candidate_pairs(lo, hi, GAP_MAX)
    stats["box_pairs"] = len(pairs)
    i, j = pairs[:, 0], pairs[:, 1]
    cosine = np.einsum("nd,nd->n", normal[i], normal[j])
    keep = np.abs(cosine) >= COS_MAX
    i, j, cosine = i[keep], j[keep], cosine[keep]
    stats["near_parallel_pairs"] = len(i)

    def slab(p, q):  # q vertices relative to plane of p
        d = np.einsum("nkd,nd->nk", tris[q] - tris[p][:, :1], normal[p])
        return (np.abs(d).min(1) <= GAP_MAX) | (d.min(1) < 0) & (d.max(1) > 0)
    keep = slab(i, j) & slab(j, i)
    i, j, cosine = i[keep], j[keep], cosine[keep]
    stats["slab_pairs"] = len(i)
    axis = np.abs(normal[i]).argmax(axis=1)
    a2 = np.empty((len(i), 3, 2))
    b2 = np.empty((len(i), 3, 2))
    for k in range(3):
        sel = axis == k
        a2[sel] = project(tris[i[sel]], k)
        b2[sel] = project(tris[j[sel]], k)
    pen = penetration(a2, b2)
    scale = np.maximum(np.abs(tris[i]).max(axis=(1, 2)), np.abs(tris[j]).max(axis=(1, 2)))
    ulp = np.spacing(scale.astype(np.float32)).astype(float)
    stats["touching_or_separated"] = int((pen <= 0).sum())
    keep = pen > 0
    i, j, cosine, axis, a2, b2, pen, ulp = (x[keep] for x in (i, j, cosine, axis, a2, b2, pen, ulp))
    stats["projected_overlap_pairs"] = len(i)
    histogram_u = Counter()
    histogram_m = Counter()
    exact_any_area = 0
    found_decimal = set()
    for n in range(len(i)):
        p, q, k = int(i[n]), int(j[n]), int(axis[n])
        A, B = a2[n], b2[n]
        if (A[1, 0] - A[0, 0]) * (A[2, 1] - A[0, 1]) - (A[1, 1] - A[0, 1]) * (A[2, 0] - A[0, 0]) < 0:
            A = A[[0, 2, 1]]
        poly = clip(B, A)
        if not poly:
            stats["clip_empty"] += 1
            continue
        area, width = area_width(poly)
        exact = exact_coplanar(unique, kept[p][1], kept[q][1])
        pair = tuple(sorted((int(ordinals[p]), int(ordinals[q]))))
        if exact and area > 0:
            exact_any_area += 1
        if pair in decimal_pairs:
            found_decimal.add(pair)
        if width <= WIDTH_U * ulp[n] or area == 0:
            stats["exact_sliver" if exact else "sliver"] += 1
            continue
        u, v = [m for m in range(3) if m != k]

        def height(tri_index, point):
            nrm, base = normal[tri_index], tris[tri_index][0]
            return base[k] - (nrm[u] * (point[0] - base[u]) + nrm[v] * (point[1] - base[v])) / nrm[k]
        gaps = [(height(q, pt) - height(p, pt)) * abs(normal[p][k]) for pt in poly]
        gmax, gmin = max(map(abs, gaps)), min(map(abs, gaps))
        crossing = bool(min(gaps) < 0 < max(gaps))
        if gmax > GAP_MAX:
            stats["beyond_gap_max"] += 1
            continue
        facing = "same" if cosine[n] > 0 else "opposite"
        stats["overlaps"] += 1
        stats[f"overlaps_{facing}_facing"] += 1
        stats["crossing_overlaps"] += crossing
        if exact:
            stats["exact_overlaps"] += 1
            u_bin, m_bin = "exact", "exact"
        else:
            u_bin = bin_of(gmax / ulp[n], U_EDGES)
            m_bin = bin_of(gmax, M_EDGES)
        histogram_u[u_bin] += 1
        histogram_m[m_bin] += 1
        emit(pair[0], pair[1], int(exact), facing, int(crossing), f"{gmax:.6e}", f"{gmin:.6e}",
             f"{ulp[n]:.6e}", f"{area:.6e}", f"{width:.6e}", f"{math.degrees(math.acos(min(1, abs(cosine[n])))):.6e}")
    stats["exact_positive_area_pairs"] = exact_any_area
    stats["decimal_pairs_seen"] = len(found_decimal)
    stats["seconds"] = round(perf_counter() - start, 3)
    labels_u = ["exact"] + [f"<={e:.6g}U" for e in U_EDGES[:-1]] + [f">{U_EDGES[-2]:.6g}U"]
    labels_m = ["exact"] + [f"<={e:g}m" for e in M_EDGES[:-1]] + [f">{M_EDGES[-2]:g}m"]
    stats["gap_in_U"] = {labels_u[0]: histogram_u["exact"],
                         **{labels_u[b + 1]: histogram_u[b] for b in range(len(U_EDGES))}}
    stats["gap_in_m"] = {labels_m[0]: histogram_m["exact"],
                         **{labels_m[b + 1]: histogram_m[b] for b in range(len(M_EDGES))}}
    return dict(stats)


# ---------------------------------------------------------------- synthetic oracle

def self_test():
    # Two coplanar quads on an oblique plane, one partially overlapping, one 2^-20 m above,
    # one off-lattice copy rounded to binary32, and an edge-adjacent neighbour.
    f32 = lambda v: float(np.float32(v))
    base = np.array([1000.0, -2000.0, 500.0])
    U = np.array([0.25, 0.03125, 0.125]) * 8
    V = np.array([0.03125, 0.25, -0.0625]) * 8
    normal = np.cross(U, V) / np.linalg.norm(np.cross(U, V))
    quads = [(0, 0, 1, 1, 0.0), (0.25, 0.25, 1, 1, 0.0), (1, 0, 1, 1, 0.0),
             (0.2, 0.2, 0.5, 0.5, 2.0**-6), (0.1, 0.6, 0.3, 0.3, None)]
    floats, faces = [], []
    for s, t, w, h, lift in quads:
        corners = [base + U*(s + a*w) + V*(t + b*h) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))]
        if lift is None:   # rounded copy of an oblique plane point set, not exactly coplanar
            corners = [c + np.array([1e-5, -7e-6, 3e-6]) * k for k, c in enumerate(corners)]
        else:
            corners = [c + normal * lift for c in corners]
        k = len(floats)
        floats += [tuple(map(f32, c)) for c in corners]
        faces += [(k, k + 1, k + 2), (k, k + 2, k + 3)]
    integers, _ = dyadic_integerize(floats)
    unique, coords, kept, stats = faces_of(integers, floats, faces)
    rows = []
    result = near_overlaps(unique, coords, kept, lambda *r: rows.append(r), set())
    exact = [r for r in rows if r[2] == 1]
    lifted = [r for r in rows if {r[0], r[1]} & {7, 8}]
    rounded = [r for r in rows if {r[0], r[1]} & {9, 10} and not {r[0], r[1]} & {7, 8}]
    assert len(exact) >= 2, result          # quads 0, 1 and 2 overlap exactly
    assert lifted and all(abs(float(r[5]) - 2.0**-6) <= 4 * float(r[7]) for r in lifted), lifted
    assert rounded and all(r[2] == 0 and 0 < float(r[5]) <= math.sqrt(3) * float(r[7]) for r in rounded), rounded
    assert not any(r[0] in (5, 6) and r[1] in (5, 6) for r in rows)  # the two halves of one quad
    assert all(not (r[0] in (1, 2) and r[1] in (5, 6)) for r in rows)  # edge neighbour, no area
    return dict(faces=len(faces), overlaps=result["overlaps"], exact=len(exact), lifted=len(lifted),
                rounded=len(rounded))


# ---------------------------------------------------------------- corpus

def plain(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value))


def decimal_witnesses(folder, sequence):
    path = folder / f"{sequence:02d}-witnesses.csv.gz"
    pairs = set()
    if path.is_file():
        with gzip.open(path, "rt", encoding="ascii") as src:
            for row in csv.DictReader(src):
                if row["kind"] == "overlap":
                    pairs.add(tuple(sorted((int(row["index_a"]), int(row["index_b"])))))
    return pairs


def corpus(root, prior, decimal, output, only):
    expected = json.loads(prior.read_bytes())["objects"]
    actual = {p.relative_to(root).as_posix() for p in root.rglob("*.obj")}
    if actual != {row["obj"] for row in expected}:
        raise ValueError("OBJ inventory differs from mission 05")
    previous = {row["id"]: row for row in json.loads((decimal / "private-results.json").read_bytes())}
    datasets = defaultdict(list)
    for row in expected:
        raw = (root / row["obj"]).read_bytes()
        manifest = (root / row["manifest"]).read_bytes()
        if sha256(raw).hexdigest() != row["obj_sha256"] or sha256(manifest).hexdigest() != row["manifest_sha256"]:
            raise ValueError(f"OBJ or export manifest changed: {row['obj']}")
        datasets[row["obj_sha256"]].append(row)
    output.mkdir(parents=True, exist_ok=False)
    results = []
    for sequence, (digest, rows) in enumerate(datasets.items(), 1):
        info = rows[0]
        if only and sequence not in only:
            continue
        old = previous[sequence]
        if old["inputs"][0]["obj_sha256"] != digest:
            raise ValueError(f"Mission 06 sequence {sequence} is a different export")
        start = perf_counter()
        raw = (root / info["obj"]).read_bytes()
        if sha256(raw).hexdigest() != digest:
            raise ValueError(f"OBJ changed during analysis: {info['obj']}")
        points, faces = mj.parse(raw)
        del raw
        if len(points) != info["manifest_vertices"] or len(faces) != info["manifest_faces"]:
            raise ValueError(f"OBJ counts differ from export manifest: {info['obj']}")
        result = dict(id=sequence, obj=info["obj"], copies=len(rows),
                      kind="collision" if Path(info["obj"]).stem == "collision" else "optical",
                      input_faces=len(faces))
        result["provenance"] = provenance(points)
        floats = [tuple(float(nearest_float32(x)[0]) for x in p) for p in points]
        del points
        dyadic_pairs = set()
        with gzip.open(output / f"{sequence:02d}-dyadic-witnesses.csv.gz", "wt", encoding="ascii", newline="") as file:
            file.write("kind,index_a,index_b,interior_vertex,covered_directions,contained,oblique\n")

            def emit(kind, a, b, vertex="", directions="", contained="", oblique=""):
                if kind == "overlap":
                    dyadic_pairs.add((a, b))
                file.write(f"{kind},{a},{b},{vertex},{directions},{contained},{oblique}\n")
            original = mj.integerize
            mj.integerize = dyadic_integerize
            try:
                dyadic = mj.audit(floats, faces, emit)
            finally:
                mj.integerize = original
        dyadic["binary_exponent"] = dyadic.pop("decimal_exponent")
        result["dyadic"] = dyadic
        decimal_pairs = decimal_witnesses(decimal, sequence)
        fields = ("nondegenerate_faces", "duplicate_faces", "positive_area_pairs",
                  "oblique_positive_area_pairs", "collinear_supported_interior_vertices",
                  "coplanar_opposite_side_vertices")
        result["decimal_mission_06"] = {f: old[f] for f in fields}
        result["overlap_pair_sets"] = dict(decimal=len(decimal_pairs), dyadic=len(dyadic_pairs),
                                           both=len(decimal_pairs & dyadic_pairs),
                                           decimal_only=len(decimal_pairs - dyadic_pairs),
                                           dyadic_only=len(dyadic_pairs - decimal_pairs))
        integers, _ = dyadic_integerize(floats)
        unique, coords, kept, weld_stats = faces_of(integers, floats, faces)
        del integers, floats, faces
        if weld_stats["nondegenerate_faces"] != dyadic["nondegenerate_faces"]:
            raise RuntimeError("Near audit and dyadic audit keep different faces")
        result["weld"] = dict(weld_stats)
        with gzip.open(output / f"{sequence:02d}-near-witnesses.csv.gz", "wt", encoding="ascii", newline="") as file:
            file.write("ordinal_a,ordinal_b,exact,facing,crossing,gap_max_m,gap_min_m,ulp_m,area_m2,width_m,angle_deg\n")
            result["near"] = near_overlaps(unique, coords, kept,
                                           lambda *r: file.write(",".join(map(str, r)) + "\n"),
                                           decimal_pairs | dyadic_pairs)
        result["seconds"] = round(perf_counter() - start, 3)
        results.append(result)
        (output / "private-results.json").write_text(json.dumps(results, indent=2, default=plain) + "\n", encoding="utf-8")
        near = result["near"]
        print(sequence, info["obj"], len(kept), "dyadic", dyadic["positive_area_pairs"],
              "decimal", old["positive_area_pairs"], "near", near.get("overlaps", 0), "exact", near.get("exact_overlaps", 0),
              "shortest", result["provenance"]["shortest_binary32"], "/", result["provenance"]["unique_values"],
              result["seconds"], flush=True)
    write_aggregate(results, output)


def write_aggregate(results, output):
    summary = {}
    for kind in ("collision", "optical"):
        rows = [r for r in results if r["kind"] == kind]
        def total(get):
            return sum(get(r) for r in rows)
        gaps_u, gaps_m = Counter(), Counter()
        for r in rows:
            gaps_u.update(r["near"]["gap_in_U"])
            gaps_m.update(r["near"]["gap_in_m"])
        summary[kind] = dict(
            unique_exports=len(rows),
            tokens=total(lambda r: r["provenance"]["tokens"]),
            unique_values=total(lambda r: r["provenance"]["unique_values"]),
            shortest_binary32=total(lambda r: r["provenance"]["shortest_binary32"]),
            exact_binary32=total(lambda r: r["provenance"]["exact_binary32"]),
            dotnet_r_format=total(lambda r: r["provenance"]["dotnet_r_format"]),
            double_rounding_corrections=total(lambda r: r["provenance"]["double_rounding_corrections"]),
            max_significant_digits=max((r["provenance"]["max_significant_digits"] for r in rows), default=0),
            decimal_positive_area_pairs=total(lambda r: r["decimal_mission_06"]["positive_area_pairs"]),
            dyadic_positive_area_pairs=total(lambda r: r["dyadic"]["positive_area_pairs"]),
            decimal_only_pairs=total(lambda r: r["overlap_pair_sets"]["decimal_only"]),
            dyadic_only_pairs=total(lambda r: r["overlap_pair_sets"]["dyadic_only"]),
            decimal_opposite_side_vertices=total(lambda r: r["decimal_mission_06"]["coplanar_opposite_side_vertices"]),
            dyadic_opposite_side_vertices=total(lambda r: r["dyadic"]["coplanar_opposite_side_vertices"]),
            near_overlaps=total(lambda r: r["near"].get("overlaps", 0)),
            near_exact_overlaps=total(lambda r: r["near"].get("exact_overlaps", 0)),
            near_crossing=total(lambda r: r["near"].get("crossing_overlaps", 0)),
            near_opposite_facing=total(lambda r: r["near"].get("overlaps_opposite_facing", 0)),
            slivers=total(lambda r: r["near"].get("sliver", 0) + r["near"].get("exact_sliver", 0)),
            gap_in_U=dict(gaps_u), gap_in_m=dict(gaps_m))
    public = {"schema": 1, "covered_exports": sum(r["copies"] for r in results),
              "unique_exports": len(results), "algorithm_sha256": sha256(Path(__file__).read_bytes()).hexdigest(),
              "parameters": dict(max_angle_deg=2.0, gap_max_m=GAP_MAX, min_width_U=WIDTH_U),
              "aggregate": summary}
    (output / "aggregate.json").write_text(json.dumps(public, indent=2, default=plain) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path)
    parser.add_argument("--prior", type=Path)
    parser.add_argument("--decimal", type=Path, help="Mission 06 private evidence folder")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--only", type=int, nargs="*")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Enable Python assertions for the synthetic oracle")
    mj.self_test()
    print("synthetic", self_test(), flush=True)
    if args.root:
        corpus(args.root, args.prior, args.decimal, args.output, set(args.only or ()))


if __name__ == "__main__":
    main()
