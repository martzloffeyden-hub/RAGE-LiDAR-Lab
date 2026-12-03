import argparse
import csv
import ctypes
import gzip
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
CONT = HERE.parent
OLD = CONT / "mission-07/rage"
PRIVATE = CONT.parent / "build/private"
NEAR = PRIVATE / "mission-07/evidence-near"
TRIAGE = PRIVATE / "mission-07/evidence-triage"
ROOT = PRIVATE / "exports"
INDEX = PRIVATE / "mesh-audit.json"
sys.path.insert(0, str(OLD))
import near_audit as near
from shot_recall import parse_obj

STAGES = ("degenerate", "angle", "no_area", "sliver", "gap", "overlap")
FIELDS = ("area", "width", "min_gap", "max_gap", "ulp", "cosine", "nx", "ny", "nz", "crossing")
FLAGS = ["-std=c++20", "-O3", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off",
         "-static-libstdc++", "-static-libgcc", "-shared"]


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


class Predicate:
    def __init__(self, path):
        compiler_bin = Path(shutil.which("g++")).resolve().parent
        with os.add_dll_directory(str(compiler_bin)):
            self.module = ctypes.CDLL(str(path.resolve()))
        array = np.ctypeslib.ndpointer
        self.module.scan.argtypes = [array(np.float64, flags="C_CONTIGUOUS"), ctypes.c_uint32,
                                     array(np.int32, flags="C_CONTIGUOUS"), ctypes.c_double,
                                     ctypes.c_wchar_p, array(np.uint64, flags="C_CONTIGUOUS")]
        self.module.scan.restype = ctypes.c_int
        self.module.classify.argtypes = [array(np.float64, flags="C_CONTIGUOUS"), ctypes.c_uint32,
                                         array(np.int32, flags="C_CONTIGUOUS"),
                                         array(np.float64, flags="C_CONTIGUOUS")]
        self.module.classify.restype = ctypes.c_int

    def scan(self, tris, ordinals, gap, output):
        counts = np.zeros(len(STAGES) + 1, dtype=np.uint64)
        status = self.module.scan(tris, len(tris), ordinals, gap, str(output), counts)
        if status:
            raise RuntimeError(f"Native scan failed ({status}): {output}")
        return dict(zip((*STAGES, "swap_mismatches"), map(int, counts)))

    def classify(self, pairs):
        data = np.ascontiguousarray(pairs, dtype=np.float64).reshape(-1, 2, 3, 3)
        stages = np.zeros(len(data), dtype=np.int32)
        metrics = np.zeros((len(data), len(FIELDS)))
        status = self.module.classify(data, len(data), stages, metrics)
        if status:
            raise RuntimeError(f"Native classification failed ({status})")
        return stages, metrics


def build(output):
    library = output / "symmetric.dll"
    with (output / "build.log").open("w", encoding="utf-8") as log:
        subprocess.run(["g++", *FLAGS, str(HERE / "symmetric.cpp"), "-o", str(library)],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    return library


def inventory(root):
    expected = json.loads(INDEX.read_bytes())["objects"]
    actual = {p.relative_to(root).as_posix() for p in root.rglob("*.obj")}
    assert actual == {r["obj"] for r in expected}
    unique = {}
    for row in expected:
        assert sha(root / row["obj"]) == row["obj_sha256"], row["obj"]
        assert sha(root / row["manifest"]) == row["manifest_sha256"], row["manifest"]
        unique.setdefault(row["obj_sha256"], row)
    previous = json.loads((NEAR / "private-results.json").read_bytes())
    assert len(previous) == len(unique) == 18
    for result, row in zip(previous, unique.values(), strict=True):
        assert row["obj"] == result["obj"]
        yield result, row


def load_mesh(root, row):
    vertices, faces = parse_obj(root / row["obj"])
    assert len(vertices) == row["manifest_vertices"] and len(faces) == row["manifest_faces"]
    assert np.isfinite(vertices).all()
    integers, _ = near.dyadic_integerize(vertices)
    _, points, kept, _ = near.faces_of(integers, vertices, faces)
    ordinals = np.array([o for o, _ in kept], dtype=np.int32)
    tris = np.ascontiguousarray(points[np.array([t for _, t in kept])]) if kept else np.empty((0, 3, 3))
    return tris, ordinals


def pairs_from(path, a, b, where=lambda _: True):
    with gzip.open(path, "rt", encoding="ascii", newline="") as stream:
        pairs = [(int(r[a]), int(r[b])) for r in csv.DictReader(stream) if where(r)]
    assert len(pairs) == len(set(pairs)), path
    return set(pairs)


def mesh_pairs(tris, ordinals, ids):
    ids = np.asarray(ids, dtype=np.int32).reshape(-1, 2)
    offsets = np.searchsorted(ordinals, ids)
    assert (offsets < len(ordinals)).all() and np.array_equal(ordinals[offsets], ids)
    return tris[offsets]


def self_test(predicate, output):
    triangle = np.array(((0., 0., 0.), (2., 0., 0.), (0., 2., 0.)))
    rng = np.random.default_rng(905)
    pairs, expected = [], []
    for _ in range(1024):
        x = int(rng.integers(0, 641)) / 256
        z = int(rng.integers(0, 25)) / 256
        permutation = rng.permutation(3)
        other = triangle + [x, 0, z]
        pairs.append([triangle[:, permutation], other[rng.permutation(3)][:, permutation]])
        stage = "no_area" if x >= 2 else "gap" if z > near.GAP_MAX else "overlap"
        expected.append((stage, max(2-x, 0)**2 / 2, max(2-x, 0)/math.sqrt(2), z))
    for x, z, stage in [(2, 0, "no_area"), (2-2**-20, 0, "sliver"), (0, .05, "overlap"),
                        (0, math.nextafter(.05, math.inf), "gap")]:
        pairs.append([triangle, triangle + [x, 0, z]])
        expected.append((stage, (2-x)**2/2, (2-x)/math.sqrt(2), z))
    tilted = triangle.copy()
    tilted[:, 2] = (tilted[:, 0]-1)/128
    opposite = tilted * [1, 1, -1]
    pairs.append([tilted, opposite[::-1]])
    expected.append(("overlap", 2, math.sqrt(2), 1/64))
    data = np.array(pairs)
    stages, values = predicate.classify(data)
    swapped = predicate.classify(data[:, ::-1])
    assert np.array_equal(stages, swapped[0]) and np.array_equal(values, swapped[1])
    for stage, actual, (label, area, width, gap) in zip(stages, values, expected, strict=True):
        assert STAGES[stage] == label, (label, STAGES[stage], actual)
        if label != "no_area":
            np.testing.assert_allclose(actual[:2], [area, width], rtol=2e-10, atol=1e-14)
        if label in ("gap", "overlap"):
            assert math.isclose(actual[3], gap, rel_tol=1e-13)
    assert values[-1, 2] == 0 and values[-1, -1] == 1

    # Independent exhaustive enumeration includes both BVH leaves and cross-tree pairs.
    tris = np.concatenate(data[::24])
    ids = np.arange(1, len(tris)+1, dtype=np.int32)
    lo, hi = tris.min(axis=1), tris.max(axis=1)
    i, j = np.triu_indices(len(tris), k=1)
    within = ((lo[i] <= hi[j]+.05) & (lo[j] <= hi[i]+.05)).all(axis=1)
    i, j = i[within], j[within]
    stages, _ = predicate.classify(tris[np.stack([i, j], axis=1)])
    control = set(zip(ids[i[stages == 5]], ids[j[stages == 5]]))
    path = output / "broadphase-control.csv"
    scan = predicate.scan(tris, ids, .05, path)
    with path.open() as stream:
        actual = [(int(r["a"]), int(r["b"])) for r in csv.DictReader(stream)]
    assert len(actual) == len(set(actual)) and set(actual) == control
    assert sum(scan[s] for s in STAGES) == len(i) and scan["swap_mismatches"] == 0
    return {"analytic_pairs": len(data), "broadphase_box_pairs": len(i), "broadphase_overlaps": len(actual)}


def compare(predicate, output, export, row, root):
    n = export["id"]
    counts = export["near"]
    old = pairs_from(NEAR / f"{n:02d}-near-witnesses.csv.gz", "ordinal_a", "ordinal_b")
    exact = pairs_from(NEAR / f"{n:02d}-dyadic-witnesses.csv.gz", "index_a", "index_b",
                       lambda r: r["kind"] == "overlap")
    assert len(old) == counts.get("overlaps", 0) and len(exact) == export["dyadic"]["positive_area_pairs"]
    tris, ids = load_mesh(root, row)
    assert len(ids) == export["weld"]["nondegenerate_faces"]
    raw = output / f"{n:02d}-overlaps.csv"
    margin = 8 * np.spacing(np.abs(tris).max()) if len(tris) else 0
    scan = predicate.scan(tris, ids, near.GAP_MAX+margin, raw)
    new = set()
    near_rounding = 0
    crossing, opposite = 0, 0
    with raw.open(newline="") as stream:
        for geometry in csv.DictReader(stream):
            pair = int(geometry["a"]), int(geometry["b"])
            assert pair[0] < pair[1] and pair not in new
            new.add(pair)
            gap, ulp = float(geometry["max_gap"]), float(geometry["ulp"])
            assert math.isfinite(gap) and gap <= near.GAP_MAX
            near_rounding += gap <= math.sqrt(3)*ulp
            crossing += bool(float(geometry["crossing"]))
            opposite += float(geometry["cosine"]) < 0
    boxes = sum(scan[s] for s in STAGES)
    assert len(new) == scan["overlap"] and scan["swap_mismatches"] == 0 and scan["degenerate"] == 0
    assert boxes >= counts.get("box_pairs", 0), (n, boxes, counts.get("box_pairs"))
    lost, gained = sorted(old-new), sorted(new-old)
    changed = lost + gained
    stages, measurements = predicate.classify(mesh_pairs(tris, ids, changed))
    assert np.all(stages[:len(lost)] != 5) and np.all(stages[len(lost):] == 5)
    with gzip.open(output / f"{n:02d}-changes.csv.gz", "wt", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["a", "b", "change", "stage", "exact", *FIELDS])
        for i, (pair, stage, info) in enumerate(zip(changed, stages, measurements, strict=True)):
            writer.writerow([*pair, "lost" if i < len(lost) else "gained", STAGES[stage],
                             int(pair in exact), *info])
    with raw.open("rb") as stream, gzip.open(raw.with_suffix(".csv.gz"), "wb") as saved:
        shutil.copyfileobj(stream, saved)
    raw.unlink()
    return {
        "id": n, "kind": export["kind"], "box_pairs": boxes,
        "old_box_pairs": counts.get("box_pairs", 0),
        "swap_checked": boxes-scan["angle"], **scan,
        "old": len(old), "kept": len(old & new), "lost": len(lost), "gained": len(gained),
        "new_exact": len(exact & new), "old_exact": len(exact & old), "crossing": crossing,
        "opposite": opposite, "gap_le_sqrt3_ulp": near_rounding,
        "lost_stages": dict(Counter(STAGES[s] for s in stages[:len(lost)])),
        "obj_sha256": row["obj_sha256"],
    }


def main():
    parser = argparse.ArgumentParser(description="Symmetric near-coplanar corpus audit.")
    parser.add_argument("output", type=Path)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--only", type=int, nargs="+")
    parser.add_argument("--self-check", action="store_true", help="Test the predicate with public analytic fixtures.")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir()
    library = args.library or build(output)
    predicate = Predicate(library)
    control = self_test(predicate, output)
    print("controls", control, flush=True)
    if args.self_check:
        write(output / "controls.json", control)
        return
    results = []
    for export, row in inventory(args.root):
        if args.only and export["id"] not in args.only:
            continue
        res = compare(predicate, output, export, row, args.root)
        results.append(res)
        print(res["id"], res["kind"], "boxes", res["box_pairs"], "new", res["overlap"],
              "lost", res["lost"], "gained", res["gained"], flush=True)
    assert len(results) == (len(set(args.only)) if args.only else 18)
    totals = {}
    for kind in sorted({r["kind"] for r in results}):
        bucket, lost = Counter(), Counter()
        for r in results:
            if r["kind"] == kind:
                bucket.update({k: v for k, v in r.items() if isinstance(v, int) and k != "id"})
                lost.update(r["lost_stages"])
        totals[kind] = dict(bucket) | {"lost_stages": dict(lost)}
    if not args.only:
        assert sum(t["old"] for t in totals.values()) == 539218
        assert all(t["old"] == t["kept"] + t["lost"] for t in totals.values())
        assert all(t["overlap"] == t["kept"] + t["gained"] for t in totals.values())
    write(output / "summary.json", {
        "native_sha256": sha(HERE / "symmetric.cpp"), "runner_sha256": sha(Path(__file__)),
        "binary_sha256": sha(library), "index_sha256": sha(INDEX), "build_flags": FLAGS,
        "compiler": subprocess.check_output(["g++", "--version"], text=True).splitlines()[0],
        "numpy": np.__version__, "controls": control, "totals": totals, "exports": results,
    })


if __name__ == "__main__":
    main()
