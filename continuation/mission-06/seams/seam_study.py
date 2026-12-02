"""Build and compare offline LiDAR seam probes using the existing C ABI."""

import argparse
import csv
import hashlib
import json
import math
import shutil
import subprocess
from collections import Counter, defaultdict
from fractions import Fraction
from functools import lru_cache
from pathlib import Path


HERE = Path(__file__).resolve().parent
FILES = ("lidar/lidar_lab.cpp", "lidar/lidar_lab.h", "lidar/contacts.inc",
         "lidar/watertight.inc", "lab_counts.h", "sah_partition.inc")
FLAGS = ("-std=c++20", "-O3", "-Wall", "-Wextra", "-ffp-contract=off")
RAY_FIELDS = ("ox", "oy", "oz", "dx", "dy", "dz")
MEASURES = ("flags", "front_count", "front_range", "last_front_range", "screen_range", "screen_power")


def command(args, folder, logfile):
    with logfile.open("w", encoding="utf-8") as log:
        subprocess.run(args, cwd=folder, stdout=log, stderr=subprocess.STDOUT, check=True)


def replace(source, replacements):
    for before, after in replacements.items():
        assert source.count(before) == 1, before
        source = source.replace(before, after)
    return source


def canonicalize(source, world):
    plane = "WorldPlane" if world else "GridPlane"
    variant = "world_plane.inc" if world else "plane.inc"
    call = "shift ? plane.range(world, *shift) : Infinity" if world else "plane.range(ray.ray)"
    replacements = {
        "struct Triangle {": f'#include "{variant}"\n\nstruct Triangle {{',
        "    double area;": f"    double area;\n    {plane} plane;",
        "        return distance >= RayStart": (
            f"        const double canonical = {call};\n"
            "        if (std::isfinite(canonical)) distance = canonical;\n"
            "        return distance >= RayStart"),
        "Vec{}, area};": f"Vec{{}}, area, {plane}::from(a, b, c)}};",
    }
    if world:
        replacements["double far) const {"] = (
            "double far, const Ray& world, const WorldPlane::Lattice* shift) const {")
    return replace(source, replacements)


def build(source, run, variant):
    folder = run / variant
    for file in FILES:
        dest = folder / file
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / file, dest)
    if variant != "reference":
        world = variant == "world"
        path = "world_plane.inc" if world else "plane.inc"
        shutil.copyfile(HERE / path, folder / "lidar" / path)
        triangles = folder / "lidar/watertight.inc"
        triangles.write_text(canonicalize(triangles.read_text(encoding="utf-8"), world), encoding="utf-8")
        if world:
            kernel = folder / "lidar/lidar_lab.cpp"
            kernel.write_text(replace(kernel.read_text(encoding="utf-8"), {
                "        bool deformed = !mesh.frames.empty();": (
                    "        bool deformed = !mesh.frames.empty();\n"
                    "        WorldPlane::Lattice translation{};\n"
                    "        const bool eligible = !deformed && obj.pose.identity && "
                    "WorldPlane::lattice(pose.position, translation);"),
                "triangle->intersect(projected, contacts.far)": (
                    "triangle->intersect(projected, contacts.far, world, eligible ? &translation : nullptr)"),
            }), encoding="utf-8")
    compile_flags = [*FLAGS, "-Werror", "-static-libstdc++", "-static-libgcc"]
    command(["g++", *compile_flags, "-DM04_COUNT=0", "-DM04_MESH_SAH=0",
             "-DM04_INSTANCE_SAH=0", "-DLIDAR_LAB_BUILD", "-shared", "-I.",
             "lidar/lidar_lab.cpp", "-Wl,--out-implib,liblidar_lab.dll.a", "-o", "lidar_lab.dll"],
            folder, folder / "build-dll.log")
    command(["g++", *compile_flags, "-Ilidar", str(HERE / "seam_probe.cpp"),
             "liblidar_lab.dll.a", "-o", "probe.exe"], folder, folder / "build-probe.log")
    command([str(folder / "probe.exe"), str(folder / "rays.csv")], folder, folder / "probe.log")


@lru_cache(maxsize=24000)
def oracle(offset, ray, layer):
    assert abs(math.fsum(x*x for x in ray[3:]) - 1) <= 1e-12
    origin = tuple(map(Fraction.from_float, ray[:3]))
    d = tuple(map(Fraction.from_float, ray[3:]))
    c = (Fraction(offset) + layer, -Fraction(offset), Fraction(offset) / 2)
    # U = (8,1,4)/32, V = (1,8,-2)/32. Their cross product is (-34,20,63)/1024.
    n = (-34, 20, 63)
    t = sum((p - o) * a for p, o, a in zip(c, origin, n)) / sum(a*b for a, b in zip(d, n))
    x, y = (origin[i] + t*d[i] - c[i] for i in range(2))
    u, v = (8*x - y)*32/63, (8*y - x)*32/63
    assert 0 < t < 2e6 and abs(u) < 1 and abs(v) < 1, (offset, ray, u, v)
    if layer == 0:
        assert abs(u) < Fraction(3, 4) and abs(v) < Fraction(1, 2), (offset, ray, u, v)
    return t, (Fraction(offset) + 2 - origin[0]) / d[0]


def analyze(raw, witness):
    counts = defaultdict(Counter)
    ordered = {}
    with raw.open(encoding="ascii", newline="") as src:
        for row in csv.DictReader(src):
            fixture, mode = row["fixture"], int(row["mode"])
            ray = tuple(float(row[k]) for k in RAY_FIELDS)
            t, screen = oracle(int(row["offset"]), ray, 0)
            interfaces = [t]
            ratio = .25
            if fixture == "near":
                second, _ = oracle(int(row["offset"]), ray, Fraction(1, 2**22))
                interfaces.append(second)
                interfaces.sort()
                ratio = .0625
                assert second > t and second < screen
                if mode == 1 and second - t <= Fraction(1, 10**6):
                    interfaces.pop()
            local = counts[(fixture, mode)]
            local["rays"] += 1
            if fixture == "near" and len(interfaces) == 1:
                local["expected_single_front_echo"] += 1
            power = float(row["screen_power"])
            seen = float(row["screen_range"])
            actual_ratio = power * seen**2 / (.5 * ray[3])
            front = int(row["front_count"])
            error = max(abs(float(row[field]) - float(expected)) for field, expected in
                        zip(("front_range", "last_front_range"), (interfaces[0], interfaces[-1])))
            issue = []
            if row["flags"] != "0":
                issue.append("flagged")
            if front == 0:
                issue.append("missing_front")
            if front != len(interfaces):
                issue.append("front_count_error")
            if front > len(interfaces):
                issue.append("extra_front")
            if not math.isclose(actual_ratio, ratio, rel_tol=2e-7):
                issue.append("attenuation_error")
                if math.isclose(actual_ratio, ratio / 4, rel_tol=2e-7):
                    issue.append("one_extra_interface")
            if abs(seen - float(screen)) > 2e-7:
                issue.append("screen_range_error")
            if front:
                local["max_front_range_error_m"] = max(local["max_front_range_error_m"], error)
                if error > 2e-6:
                    issue.append("front_range_error")
            key = (fixture, mode, row["offset"], row["nominal"], row["index"])
            measurements = tuple(row[name] for name in MEASURES)
            if row["order"] == "0":
                ordered[key] = measurements
            elif ordered.pop(key) != measurements:
                issue.append("order_or_winding_difference")
            for name in issue:
                local[name] += 1
                if local[name] == 1:
                    witness.append(dict(issue=name, expected_count=len(interfaces),
                                        expected_ranges=[float(val) for val in interfaces],
                                        actual_t_squared=actual_ratio, **row))
    assert not ordered
    return {f"{fixture}/{('pulse' if mode else 'ray')}": dict(cnt)
            for (fixture, mode), cnt in sorted(counts.items())}


def validate(report):
    for mode in ("ray", "pulse"):
        def result(variant, fixture):
            return report[variant][f"{fixture}/{mode}"]

        assert result("reference", "tee")["missing_front"] > 0
        assert result("reference", "overlap")["one_extra_interface"] > 0
        if "world" in report:
            assert result("world", "tee")["missing_front"] > 0
            assert result("world", "offgrid_rebase")["one_extra_interface"] > 0
        tested = [("reference", "split"), ("reference", "near")]
        if "world" in report:
            tested += [("plane", "overlap"), ("world", "split"), ("world", "near"),
                       ("world", "overlap"), ("world", "rebased")]
        for variant, fixture in tested:
            stats = result(variant, fixture)
            for failed in ("flagged", "front_count_error", "attenuation_error", "screen_range_error",
                           "front_range_error", "order_or_winding_difference"):
                assert failed not in stats, (variant, fixture, mode, failed, stats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=HERE.parent / "source-m05")
    parser.add_argument("--reference-only", action="store_true")
    args = parser.parse_args()
    if not __debug__:
        parser.error("run with assertions enabled")
    source, output = args.source.resolve(), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    metadata = dict(compiler=subprocess.check_output(["g++", "--version"], text=True).splitlines()[0],
                    flags=list(FLAGS), source={file: digest(source / file) for file in FILES},
                    probe={file: digest(HERE / file) for file in
                           ("seam_probe.cpp", "seam_study.py", "plane.inc", "world_plane.inc")})
    (output / "environment.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="ascii")
    variants = ["reference"] if args.reference_only else ["reference", "plane", "world"]
    for variant in variants:
        build(source, output, variant)
    report, examples = {}, {}
    for variant in variants:
        records = []
        report[variant] = analyze(output / variant / "rays.csv", records)
        expected = 2048 * 3 * 2 * 2
        assert len(report[variant]) == 12 and all(x["rays"] == expected for x in report[variant].values())
        examples[variant] = records
    for name, result in [("summary", report), ("witnesses", examples)]:
        (output / f"{name}.json").write_text(json.dumps(result, indent=2) + "\n", encoding="ascii")
    validate(report)
    print(f"analyzed {expected * 12 * len(variants):,} observations in {len(variants)} variant(s)")


if __name__ == "__main__":
    main()
