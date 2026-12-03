"""Build and compare offline LiDAR seam probes using the existing C ABI."""

import argparse
import csv
import gzip
import hashlib
import json
import math
import shutil
import struct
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
VARIANTS = ("reference", "plane", "world", "hybrid", "hybrid_f32")
MAIN_FIXTURES = ("tee", "split", "overlap", "near", "rebased", "offgrid_rebase",
                 "mixed", "rotated", "rotated180", "f32_overlap")
# Fixtures whose front patches are copies of one exact world plane.
SAME_PLANE = ("overlap", "rebased", "offgrid_rebase", "mixed", "rotated", "rotated180")
HYBRID_PASS = ("split", "near", "overlap", "rebased", "offgrid_rebase", "mixed", "rotated", "rotated180")
SWEEP_KS = tuple(range(3, 45))
SWEEP_RAYS = 256
NORMAL = (-34, 20, 63)
NORM = math.sqrt(5525)
AMBIGUOUS = 16

# Experiment B: a contact collector that merges coincident interfaces within an explicit budget.
CONTACT = "struct Contact {\n    LvEcho echo;\n    double diffuse;\n    double transmission;\n};"
TOLERANT_CONTACT = r"""#ifndef LV_TOL_K
#define LV_TOL_K 16
#endif
#ifndef LV_GRID
#define LV_GRID 0
#endif

struct Contact {
    LvEcho echo;
    double diffuse;
    double transmission;
    double slope, tolerance, grid;
};

double lv_maxabs(Vec v) { return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)}); }

// Half-diagonal of a float32 cell at the largest coordinate, or 0 if a vertex is not float32-exact.
double lv_grid(Vec a, Vec b, Vec c) {
    double largest = 0;
    for (double x : {a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z}) {
        if (!(std::abs(x) <= 0x1p100) || static_cast<double>(static_cast<float>(x)) != x) return 0.0;
        largest = std::max(largest, std::abs(x));
    }
    const float f = static_cast<float>(largest);
    return 0.8660254037844386 * (static_cast<double>(std::nextafter(f, std::numeric_limits<float>::infinity())) - f);
}"""
INSERT = "            contacts.insert({{range, 0.0, normal, obj.id, t.surface_id}, diffuse, t.transmission});"
TOLERANT_INSERT = r"""            const double slope = std::abs(dot(triangle->normal, local.direction));
            const double scale = std::max({lv_maxabs(world.origin), lv_maxabs(local.origin), lv_maxabs(triangle->a),
                                           lv_maxabs(triangle->b), lv_maxabs(triangle->c)});
            const double tolerance = LV_TOL_K * 0x1p-53 * (scale + range);
            const double grid = LV_GRID ? lv_grid(triangle->a, triangle->b, triangle->c) : 0.0;
            contacts.insert({{range, 0.0, normal, obj.id, t.surface_id}, diffuse, t.transmission, slope, tolerance, grid});"""
RAY_FLAG = "        contacts.finalize(false);\n        if (contacts.limited) result.flags |= LV_RESULT_CONTACT_LIMIT;"
PULSE_FLAG = "            contacts.finalize(true);\n            if (contacts.limited) result.flags |= LV_RESULT_CONTACT_LIMIT;"
ECHO_LIMIT = "    LV_RESULT_ECHO_LIMIT = 8u,"
TOLERANT_FINALIZE = r"""    bool ambiguous{};

    static bool same_interface(const Contact& a, const Contact& b) {
        if (std::abs(dot(a.echo.normal, b.echo.normal)) < 0.9993908270190958) return false;  // 2 degrees
        double budget = a.tolerance + b.tolerance;
        if (a.grid > 0 && b.grid > 0) budget += a.grid + b.grid;
        return std::abs(a.echo.distance_m - b.echo.distance_m) * std::max(a.slope, b.slope) <= budget;
    }

    // Order-independent representative of a merged interface.
    static bool stronger(const Contact& a, const Contact& b) {
        if (a.transmission != b.transmission) return a.transmission < b.transmission;
        if (a.echo.instance_id != b.echo.instance_id) return a.echo.instance_id < b.echo.instance_id;
        if (a.echo.surface_id != b.echo.surface_id) return a.echo.surface_id < b.echo.surface_id;
        if (a.diffuse != b.diffuse) return a.diffuse > b.diffuse;
        return a.echo.distance_m < b.echo.distance_m;
    }

    void finalize(bool pulse) {
        const uint32_t n = std::min<uint32_t>(raw_count, LV_MAX_CONTACTS);
        std::array<uint32_t, LV_MAX_CONTACTS> parent{}, best{};
        for (uint32_t i = 0; i < n; ++i) parent[i] = best[i] = i;
        const auto root = [&](uint32_t i) { while (parent[i] != i) i = parent[i]; return i; };
        for (uint32_t i = 0; i < n; ++i)
            for (uint32_t j = i + 1; j < n; ++j)
                if (same_interface(raw[i], raw[j])) {
                    const uint32_t a = root(i), b = root(j);
                    if (a != b) parent[std::max(a, b)] = std::min(a, b);
                }
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t r = root(i);
            if (stronger(raw[i], raw[best[r]])) best[r] = i;
        }
        // A merged member that is not directly compatible with its representative is only transitively merged.
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t b = best[root(i)];
            if (i != b && !same_interface(raw[i], raw[b])) ambiguous = true;
        }
        double incoming = 1.0;
        for (uint32_t i = 0; i < n && incoming > 0; ++i) {
            if (root(i) != i) continue;
            const Contact& hit = raw[best[i]];
            const double distance = raw[i].echo.distance_m;
            uint32_t cluster = 0;
            for (; cluster < count; ++cluster) {
                const Return& old = items[cluster];
                if (distance - old.anchor <= SameSurfaceDistance &&
                    (pulse || (hit.echo.instance_id == old.hit->echo.instance_id &&
                               hit.echo.surface_id == old.hit->echo.surface_id))) break;
            }
            if (cluster == count) {
                items[count++] = {&hit, incoming, distance};
            } else if (pulse) {
                Return& old = items[cluster];
                if (hit.transmission < old.hit->transmission ||
                    (hit.transmission == old.hit->transmission && hit.diffuse > old.hit->diffuse))
                    old = {&hit, incoming, old.anchor};
            }
            incoming *= hit.transmission;
        }
        if (raw_count > LV_MAX_CONTACTS && incoming > 0) limited = true;
    }
};"""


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


def make_tolerant(folder):
    kernel = folder / "lidar/lidar_lab.cpp"
    kernel.write_text(replace(kernel.read_text(encoding="utf-8"), {
        CONTACT: TOLERANT_CONTACT,
        INSERT: TOLERANT_INSERT,
        RAY_FLAG: RAY_FLAG + "\n        if (contacts.ambiguous) result.flags |= LV_RESULT_AMBIGUOUS_INTERFACE;",
        PULSE_FLAG: PULSE_FLAG + "\n            if (contacts.ambiguous) result.flags |= LV_RESULT_AMBIGUOUS_INTERFACE;",
    }), encoding="utf-8")
    header = folder / "lidar/lidar_lab.h"
    header.write_text(replace(header.read_text(encoding="utf-8"), {
        ECHO_LIMIT: ECHO_LIMIT + "\n    LV_RESULT_AMBIGUOUS_INTERFACE = 16u,"}), encoding="utf-8")
    contacts = folder / "lidar/contacts.inc"
    text = contacts.read_text(encoding="utf-8")
    marker = "    void finalize(bool pulse) {"
    assert text.count(marker) == 1
    head, _, tail = text.partition(marker)
    end = tail.index("\n};") + len("\n};")
    contacts.write_text(head + TOLERANT_FINALIZE + tail[end:], encoding="utf-8")


def stage(source, folder, variant, tol_k):
    for file in FILES:
        dest = folder / file
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / file, dest)
    defines = []
    if variant != "reference":
        world = variant in ("world", "hybrid", "hybrid_f32")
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
        if variant.startswith("hybrid"):
            make_tolerant(folder)
            defines = [f"-DLV_TOL_K={tol_k}", f"-DLV_GRID={int(variant == 'hybrid_f32')}"]
    return defines


def build(source, run, variant, tol_k):
    folder = run / variant
    defines = stage(source, folder, variant, tol_k)
    compile_flags = [*FLAGS, "-Werror", "-static-libstdc++", "-static-libgcc"]
    command(["g++", *compile_flags, *defines, "-DM04_COUNT=0", "-DM04_MESH_SAH=0",
             "-DM04_INSTANCE_SAH=0", "-DLIDAR_LAB_BUILD", "-shared", "-I.",
             "lidar/lidar_lab.cpp", "-Wl,--out-implib,liblidar_lab.dll.a", "-o", "lidar_lab.dll"],
            folder, folder / "build-dll.log")
    command(["g++", *compile_flags, "-Ilidar", str(HERE / "seam_probe.cpp"),
             "liblidar_lab.dll.a", "-o", "probe.exe"], folder, folder / "build-probe.log")
    command([str(folder / "probe.exe"), str(folder / "rays.csv")], folder, folder / "probe.log")


def ulp32(x):
    """Spacing of float32 values just above |x| (x rounded to float32 first)."""
    f = struct.unpack("<f", struct.pack("<f", abs(x)))[0]
    return math.ldexp(1.0, math.frexp(f)[1] - 24)


def is_f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0] == x


def slope_of(ray):
    return abs(sum(a * b for a, b in zip(ray[3:], NORMAL))) / NORM


U = (.25, .03125, .125)
V = (.03125, .25, -.0625)


def vadd(a, b):
    return tuple(x + y for x, y in zip(a, b))


def vmul(a, scale):
    return tuple(x * scale for x in a)


def patch_vertices(center, u, v, width, height):
    """Replicate Mesh::patch/quad in double arithmetic (same operation order as seam_probe.cpp)."""
    corner = vadd(vadd(center, vmul(U, u)), vmul(V, v))
    du, dv = vmul(U, width), vmul(V, height)
    return corner, vadd(corner, du), vadd(vadd(corner, du), dv), vadd(corner, dv)


def plane_hit(offset, ray, shift):
    """Exact hit of `ray` with the plane spanned by U, V through (offset + shift, -offset, offset/2)."""
    origin = tuple(map(Fraction.from_float, ray[:3]))
    d = tuple(map(Fraction.from_float, ray[3:]))
    c = (Fraction(offset) + shift, -Fraction(offset), Fraction(offset) / 2)
    # U = (8,1,4)/32, V = (1,8,-2)/32. Their cross product is (-34,20,63)/1024.
    t = sum((p - o) * a for p, o, a in zip(c, origin, NORMAL)) / sum(a*b for a, b in zip(d, NORMAL))
    x, y = (origin[i] + t*d[i] - c[i] for i in range(2))
    return t, (8*x - y)*32/63, (8*y - x)*32/63, (Fraction(offset) + 2 - origin[0]) / d[0]


@lru_cache(maxsize=None)
def oracle(offset, ray, layer):
    assert abs(math.fsum(x*x for x in ray[3:]) - 1) <= 1e-12
    t, u, v, screen = plane_hit(offset, ray, layer)
    assert 0 < t < 2e6 and abs(u) < 1 and abs(v) < 1, (offset, ray, u, v)
    if layer == 0:
        assert abs(u) < Fraction(3, 4) and abs(v) < Fraction(1, 2), (offset, ray, u, v)
    return t, screen


@lru_cache(maxsize=None)
def f32_scale(offset):
    """Largest |coordinate| of the float32-rounded copy in the f32_overlap fixture."""
    center = (float(offset), -float(offset), .5 * offset)
    quad = patch_vertices(center, -14.7, -10.3, 28.1, 20.9)
    return max(abs(struct.unpack("<f", struct.pack("<f", x))[0]) for point in quad for x in point)


@lru_cache(maxsize=None)
def sweep_layers(offset, k):
    """Realized shift and (largest coordinate, float32 half-diagonal or 0) of both sweep layers."""
    center = (float(offset), -float(offset), .5 * offset)
    shifted = (center[0] + math.ldexp(1.0, -k), center[1], center[2])
    layers = []
    for c in (center, shifted):
        quad = patch_vertices(c, -2, -2, 4, 4)
        for point, (a, b) in zip(quad, ((-2, -2), (2, -2), (2, 2), (-2, 2))):
            # The probe's vertices lie exactly on the ideal plane through the realized center.
            assert all(Fraction(x) == Fraction(cc) + Fraction(uu) * a + Fraction(vv) * b
                       for x, cc, uu, vv in zip(point, c, U, V)), (offset, k)
        faces = ((quad[0], quad[1], quad[2]), (quad[0], quad[2], quad[3]))
        scales = {max(abs(x) for point in face for x in point) for face in faces}
        exact = {all(is_f32(x) for point in face for x in point) for face in faces}
        # Both triangles share the extreme vertices, so the hit face does not change the budget.
        assert len(scales) == 1 and len(exact) == 1, (offset, k)
        scale = scales.pop()
        layers.append((scale, .8660254037844386 * ulp32(scale) if exact.pop() else 0.0))
    return Fraction(shifted[0]) - offset, tuple(layers)


@lru_cache(maxsize=None)
def sweep_case(offset, ray, k):
    """Exact expectation for one sweep ray, or None when it sits on an ambiguous boundary."""
    s, ((m0, g0), (m1, g1)) = sweep_layers(offset, k)
    t0, u0, v0, screen = plane_hit(offset, ray, 0)
    assert 0 < t0 < screen and abs(u0) < Fraction(1, 2) and abs(v0) < Fraction(1, 2), (offset, ray, k)
    origin = max(abs(x) for x in ray[:3])
    base = dict(t0=t0, screen=screen, slope=slope_of(ray), scale0=max(origin, m0), grid0=g0, grid1=g1)
    if s == 0:
        return dict(base, t1=None, collapsed=True)
    t1, u1, v1, _ = plane_hit(offset, ray, s)
    assert t1 > t0, (offset, ray, k)
    # A grazing ray places its hit with an along-plane error of about ulp(scale + t) / slope; |U| = |V| = 9/32.
    # Evidence-b, sweep15 ray 150: 2.5e-9 inside the edge at slope 2.5e-5, missed by every variant.
    band = max(1e-9, 4 * 2.0**-53 * (max(origin, m1) + float(t1)) / (base["slope"] * .28125))
    if min(abs(abs(u1) - 2), abs(abs(v1) - 2)) < band or abs(t1 - screen) <= Fraction(1, 10**6):
        return None
    hit = abs(u1) < 2 and abs(v1) < 2 and t1 < screen
    return dict(base, t1=t1 if hit else None, collapsed=False, scale1=max(origin, m1))


def classify_sweep(cell, row, ray, k, variant, tol_k, witness, seen_issue, replay=None):
    """`replay` is world's ray-mode (front_count, first, last, attenuation) for the same ray, or None."""
    offset, mode = int(row["offset"]), int(row["mode"])
    cell["rays"] += 1
    case = sweep_case(offset, ray, k)
    gap_along = None if case is None or case["t1"] is None else case["t1"] - case["t0"]
    if case is None or (mode == 1 and gap_along is not None and
                        abs(gap_along - Fraction(1, 10**6)) <= Fraction(1, 10**9)):
        cell["skipped"] += 1
        cell["boundary"] += case is None
        return
    t0, t1 = case["t0"], case["t1"]
    power, seen = float(row["screen_power"]), float(row["screen_range"])
    ratio = power * seen**2 / (.5 * ray[3])
    front, flags = int(row["front_count"]), int(row["flags"])
    first, last = float(row["front_range"]), float(row["last_front_range"])
    issues = []
    if flags:
        cell["flagged"] += 1
    if flags & AMBIGUOUS:
        cell["flag16"] += 1
    if abs(seen - float(case["screen"])) > 2e-7:
        issues.append("screen_range_error")

    def matches(count, expected):
        return front == count and math.isclose(ratio, expected, rel_tol=2e-7)

    if t1 is None:
        cell["collapsed" if case["collapsed"] else "single"] += 1
        if not matches(1, .25):
            issues.append("other")
        error = max(abs(first - float(t0)), abs(last - float(t0))) if front else math.inf
    else:
        cell["two_interfaces"] += 1
        clustered = mode == 1 and gap_along <= Fraction(1, 10**6)
        tolerance = (tol_k * 2.0**-53) * (case["scale0"] + float(t0)) + \
                    (tol_k * 2.0**-53) * (case["scale1"] + float(t1))
        if variant == "hybrid_f32" and case["grid0"] > 0 and case["grid1"] > 0:
            tolerance += case["grid0"] + case["grid1"]
        gap = float(gap_along) * case["slope"]
        # One budget unit E: evidence-b measured computed-gap errors up to .377 E (analysis-b/replay_probe.json).
        unit = 2.0**-53 * ((case["scale0"] + float(t0)) + (case["scale1"] + float(t1)))
        predicted = variant.startswith("hybrid") and gap <= tolerance
        marginal = variant.startswith("hybrid") and abs(gap - tolerance) <= unit
        merged = matches(1, .25)
        if front == 2:
            cell["max_gap_error_E"] = max(cell["max_gap_error_E"], abs((last - first) * case["slope"] - gap) / unit)
        if variant.startswith("hybrid"):
            # Exact replay of the collector rule on world's computed distances (shared intersection code).
            if replay is None:
                issues.append("replay_unavailable")
            elif replay[0] == 2:
                r0, r1 = replay[1], replay[2]
                budget = (tol_k * 2.0**-53) * (case["scale0"] + r0) + (tol_k * 2.0**-53) * (case["scale1"] + r1)
                if variant == "hybrid_f32" and case["grid0"] > 0 and case["grid1"] > 0:
                    budget += case["grid0"] + case["grid1"]
                computed = abs(r1 - r0) * case["slope"]
                replayed = computed <= budget
                cell["replay_marginal"] += abs(computed - budget) <= 1e-9 * budget
                if abs(computed - budget) > 1e-9 * budget and merged != replayed:
                    issues.append("replay_disagreement")
            elif replay[0] == 1 and math.isclose(replay[3], .25, rel_tol=2e-7):
                cell["replay_world_single"] += 1
                if not merged:
                    issues.append("replay_disagreement")
            else:
                issues.append("replay_unavailable")
        if matches(1 if clustered else 2, .0625):
            cell["correct"] += 1
        elif merged:
            cell["merged"] += 1
        else:
            issues.append("other")
        cell["predicted_merge"] += predicted
        cell["marginal"] += marginal
        if not marginal and merged != predicted:
            issues.append("prediction_disagreement")
        if front == 2:
            error = max(abs(first - float(t0)), abs(last - float(t1)))
        elif front == 1:
            error = min(abs(first - float(t0)), abs(first - float(t1)) if clustered else math.inf)
        else:
            error = math.inf
    if front and error > 2e-6:
        issues.append("range_error")
    if front:
        cell["max_range_error_m"] = max(cell["max_range_error_m"], error)
    for name in issues:
        cell[name] += 1
        if (k, name) not in seen_issue:
            seen_issue.add((k, name))
            witness.append(dict(issue="sweep_" + name, k=k, expected_ranges=[float(t0)] + (
                [] if t1 is None else [float(t1)]), actual_t_squared=ratio, **row))


def analyze(raw, witness, tol_k, variant, world_ranges):
    """`world_ranges` collects world's ray-mode sweep echoes and feeds the hybrid replay check."""
    counts = defaultdict(Counter)
    sweep = defaultdict(Counter)
    seen_issue = set()
    ordered = {}
    with raw.open(encoding="ascii", newline="") as src:
        for row in csv.DictReader(src):
            fixture, mode = row["fixture"], int(row["mode"])
            ray = tuple(float(row[k]) for k in RAY_FIELDS)
            if fixture.startswith("sweep"):
                assert row["order"] == "0"
                k = int(fixture[5:])
                key = f'{row["offset"]}/{row["nominal"]}/{"pulse" if mode else "ray"}/k{k:02d}'
                ident = (row["offset"], row["nominal"], k, row["index"])
                if variant == "world" and mode == 0:
                    world_ranges[ident] = (int(row["front_count"]), float(row["front_range"]),
                                           float(row["last_front_range"]),
                                           float(row["screen_power"]) * float(row["screen_range"])**2 / (.5 * ray[3]))
                classify_sweep(sweep[key], row, ray, k, variant, tol_k, witness, seen_issue,
                               world_ranges.get(ident) if variant.startswith("hybrid") else None)
                continue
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
            first, last = float(row["front_range"]), float(row["last_front_range"])
            error = max(abs(first - float(interfaces[0])), abs(last - float(interfaces[-1])))
            issue = []
            if row["flags"] != "0":
                issue.append("flagged")
            if int(row["flags"]) & AMBIGUOUS:
                issue.append("ambiguous_flag")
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
                elif math.isclose(actual_ratio, ratio / 16, rel_tol=2e-7):
                    issue.append("two_extra_interfaces")
            if abs(seen - float(screen)) > 2e-7:
                issue.append("screen_range_error")
            if front:
                local["max_front_range_error_m"] = max(local["max_front_range_error_m"], error)
                if error > 2e-6:
                    issue.append("front_range_error")
            if mode == 0 and front >= 2 and fixture in SAME_PLANE + ("f32_overlap",):
                # Separation of copies of one interface, in units of the hybrid's per-contact budget scale.
                gap = (last - first) * slope_of(ray)
                observed = gap / (2.0**-53 * 2 * (max(abs(x) for x in ray[:3]) + first))
                local["split_rows"] += 1
                local["max_observed_K"] = max(local["max_observed_K"], observed)
                if observed > tol_k:
                    local["split_rows_K_gt_tol"] += 1
                if fixture == "f32_overlap":
                    local["max_gap_over_ulp32"] = max(local["max_gap_over_ulp32"],
                                                      gap / ulp32(f32_scale(int(row["offset"]))))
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
    return ({f"{fixture}/{('pulse' if mode else 'ray')}": dict(cnt)
             for (fixture, mode), cnt in sorted(counts.items())},
            {key: dict(cnt) for key, cnt in sorted(sweep.items())})


SWEEP_TOTALS = ("rays", "skipped", "collapsed", "single", "two_interfaces", "correct", "merged", "other",
                "predicted_merge", "marginal", "prediction_disagreement", "range_error", "screen_range_error",
                "flagged", "flag16", "boundary", "replay_disagreement", "replay_unavailable", "replay_marginal",
                "replay_world_single")


def sweep_zones(sweep):
    zones, totals = {}, {}
    for variant, cells in sweep.items():
        groups = defaultdict(lambda: defaultdict(list))
        total = Counter()
        for key, cell in cells.items():
            offset, nominal, mode, kk = key.split("/")
            k = int(kk[1:])
            group = groups[f"{offset}/{nominal}/{mode}"]
            for name in ("merged", "predicted_merge", "prediction_disagreement", "other", "collapsed"):
                if cell.get(name):
                    group[name].append(k)
            if cell.get("two_interfaces") and cell.get("merged") == cell["two_interfaces"]:
                group["fully_merged"].append(k)
            total.update({name: cell.get(name, 0) for name in SWEEP_TOTALS})
            total["max_range_error_m"] = max(total["max_range_error_m"], cell.get("max_range_error_m", 0))
            total["max_gap_error_E"] = max(total["max_gap_error_E"], cell.get("max_gap_error_E", 0))
        zones[variant] = {name: {kind: sorted(ks) for kind, ks in group.items()}
                          for name, group in sorted(groups.items())}
        totals[variant] = dict(total)
    return zones, totals


def validate(report, sweep_totals):
    failures = []

    def check(condition, *context):
        if not condition:
            failures.append([str(item) for item in context])

    clean = ("flagged", "front_count_error", "attenuation_error", "screen_range_error",
             "front_range_error", "order_or_winding_difference")
    for mode in ("ray", "pulse"):
        def result(variant, fixture):
            return report[variant][f"{fixture}/{mode}"]

        check(result("reference", "tee").get("missing_front", 0) > 0, "reference", "tee", mode, "missing_front")
        check(result("reference", "overlap").get("one_extra_interface", 0) > 0,
              "reference", "overlap", mode, "one_extra_interface")
        tested = [("reference", "split"), ("reference", "near")]
        if "world" in report:
            check(result("world", "tee").get("missing_front", 0) > 0, "world", "tee", mode, "missing_front")
            check(result("world", "offgrid_rebase").get("one_extra_interface", 0) > 0,
                  "world", "offgrid_rebase", mode, "one_extra_interface")
            tested += [("plane", "overlap"), ("world", "split"), ("world", "near"),
                       ("world", "overlap"), ("world", "rebased")]
        for variant in ("hybrid", "hybrid_f32"):
            if variant in report:
                check(result(variant, "tee").get("missing_front", 0) > 0, variant, "tee", mode, "missing_front")
                tested += [(variant, fixture) for fixture in HYBRID_PASS]
        if "hybrid_f32" in report:
            tested.append(("hybrid_f32", "f32_overlap"))
        for variant, fixture in tested:
            stats = result(variant, fixture)
            for failed in clean:
                check(failed not in stats, variant, fixture, mode, failed, stats.get(failed))
    for variant in ("hybrid", "hybrid_f32"):
        if variant in sweep_totals:
            for failed in ("other", "prediction_disagreement", "range_error", "screen_range_error", "flagged",
                           "replay_disagreement", "replay_unavailable"):
                check(not sweep_totals[variant].get(failed), variant, "sweep", failed,
                      sweep_totals[variant].get(failed))
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=HERE.parent / "source-m05")
    parser.add_argument("--reference-only", action="store_true")
    parser.add_argument("--tol-k", type=int, default=16, help="numeric budget multiplier of the hybrid collector")
    args = parser.parse_args()
    if not __debug__:
        parser.error("run with assertions enabled")
    source, output = args.source.resolve(), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    variants = ["reference"] if args.reference_only else list(VARIANTS)
    metadata = dict(compiler=subprocess.check_output(["g++", "--version"], text=True).splitlines()[0],
                    flags=list(FLAGS), tol_k=args.tol_k, variants=variants,
                    source={file: digest(source / file) for file in FILES},
                    probe={file: digest(HERE / file) for file in
                           ("seam_probe.cpp", "seam_study.py", "plane.inc", "world_plane.inc")})
    (output / "environment.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="ascii")
    for variant in variants:
        build(source, output, variant, args.tol_k)
    report, examples, sweep, world_ranges = {}, {}, {}, {}
    # The hybrid replay check needs world's computed distances first.
    assert all(variants.index("world") < variants.index(v) for v in variants if v.startswith("hybrid"))
    expected = 2048 * 3 * 2 * 2
    for variant in variants:
        records = []
        report[variant], sweep[variant] = analyze(output / variant / "rays.csv", records, args.tol_k, variant,
                                                    world_ranges)
        assert len(report[variant]) == 2 * len(MAIN_FIXTURES), sorted(report[variant])
        assert all(x["rays"] == expected for x in report[variant].values())
        per_k = Counter()
        for key, cell in sweep[variant].items():
            per_k[key.split("/", 2)[2]] += cell["rays"]
        assert len(per_k) == 2 * len(SWEEP_KS) and set(per_k.values()) == {3 * 2 * SWEEP_RAYS}, per_k
        examples[variant] = records
    zones, totals = sweep_zones(sweep)
    for name, result in [("summary", report), ("witnesses", examples),
                         ("sweep", dict(tol_k=args.tol_k, totals=totals, zones=zones, cells=sweep))]:
        (output / f"{name}.json").write_text(json.dumps(result, indent=2) + "\n", encoding="ascii")
    for variant in variants:
        raw = output / variant / "rays.csv"
        with raw.open("rb") as src, gzip.open(raw.with_suffix(".csv.gz"), "wb", compresslevel=6) as dst:
            shutil.copyfileobj(src, dst)
        raw.unlink()
    failures = validate(report, totals)
    (output / "validation.json").write_text(json.dumps(dict(passed=not failures, failures=failures),
                                                       indent=2) + "\n", encoding="ascii")
    main_rows = expected * 2 * len(MAIN_FIXTURES)
    sweep_rows = 2 * len(SWEEP_KS) * 3 * 2 * SWEEP_RAYS
    print(f"analyzed {(main_rows + sweep_rows) * len(variants):,} observations in {len(variants)} variant(s); "
          f"validation {'passed' if not failures else f'FAILED ({len(failures)})'}")
    assert not failures, failures


if __name__ == "__main__":
    main()
