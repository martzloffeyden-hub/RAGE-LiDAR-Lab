import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path


HERE = Path(__file__).resolve().parent
RELEASE = HERE.parents[1]
SOURCE = RELEASE / "continuation/mission-06/source-m05"
SEAMS = RELEASE / "continuation/mission-07/seams"
M08 = HERE.parent / "mission-08"
FLAGS = ["-std=c++20", "-O3", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off",
         "-static-libstdc++", "-static-libgcc"]

BINDINGS = """
int32_t lv_set_interface_groups(LvScene* scene, const LvInterfaceGroup* groups, uint32_t count) {
    if (!scene || (count && !groups)) return LV_BAD_ARGUMENT;
    try {
        std::vector<Binding> next;
        next.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            const auto& group = groups[i];
            if (group.group_id == 0) return LV_BAD_ARGUMENT;
            const auto& instances = scene->snapshot.instances;
            const auto item = std::find_if(instances.begin(), instances.end(),
                [&](const Instance& obj) { return obj.id == group.instance_id; });
            if (item == instances.end()) return LV_BAD_ARGUMENT;
            const auto& triangles = scene->meshes[item->mesh]->triangles;
            if (std::none_of(triangles.begin(), triangles.end(), [&](const Primitive& prim) {
                    return prim.source.surface_id == group.surface_id;
                })) return LV_BAD_ARGUMENT;
            next.push_back({group.instance_id, group.surface_id, group.group_id});
        }
        std::sort(next.begin(), next.end(), [](const Binding& a, const Binding& b) { return a.key() < b.key(); });
        if (std::adjacent_find(next.begin(), next.end(),
                [](const Binding& a, const Binding& b) { return a.key() == b.key(); }) != next.end())
            return LV_BAD_ARGUMENT;
        scene->interfaces.swap(next);
        return LV_OK;
    } catch (...) {
        return LV_NO_MEMORY;
    }
}
"""

INSERT = """        auto slot = std::lower_bound(raw.begin(), raw.begin() + raw_count, range,
                                    [](const Contact& contact, double r) { return contact.echo.distance_m < r; });
        if (slot != raw.begin() + raw_count && slot->echo.distance_m == range) {
            if (closer(hit, *slot)) *slot = hit;
            return;
        }
"""

EXACT_INSERT = """        const auto end = raw.begin() + raw_count;
        const auto duplicate = std::find_if(raw.begin(), end, [&](const Contact& old) {
            return same_interface(hit, old);
        });
        if (duplicate != end) {
            const bool preferred = hit.transmission != duplicate->transmission
                ? hit.transmission < duplicate->transmission
                : hit.diffuse != duplicate->diffuse ? hit.diffuse > duplicate->diffuse : closer(hit, *duplicate);
            if (!preferred) return;
            std::move(duplicate + 1, end, duplicate);
            --raw_count;
        }
        auto slot = std::lower_bound(raw.begin(), raw.begin() + raw_count, hit, closer);
"""


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def alter(path, replacements):
    text = path.read_text(encoding="utf-8")
    for before, after in replacements:
        if text.count(before) != 1:
            raise ValueError(f"{path.name}: expected one occurrence of {before!r}")
        text = text.replace(before, after)
    path.write_text(text, encoding="utf-8", newline="\n")


def checked(args, cwd, path):
    with path.open("w", encoding="utf-8") as log:
        subprocess.run(args, cwd=cwd, stdout=log, stderr=subprocess.STDOUT, check=True)


def prepare(output):
    original = json.loads((SEAMS / "evidence/environment.json").read_bytes())["source"]
    for path, digest in original.items():
        src, dest = SOURCE / path, output / path
        if sha(src) != digest:
            raise ValueError(f"Reference fingerprint changed: {src}")
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dest)
    for path in (SEAMS / "world_plane.inc", HERE / "support.inc"):
        shutil.copyfile(path, output / "lidar" / path.name)
    kernel = output / "lidar"
    alter(kernel / "lidar_lab.h", [
        ("typedef struct LvShot {", """typedef struct LvInterfaceGroup { uint32_t instance_id, surface_id, group_id; } LvInterfaceGroup;

/* Optional positive group IDs certify a shared physical interface, pending exact
   plane equality. Unlisted pairs retain the default compatibility policy.
   Atomically replaces the map for the current snapshot. A successful snapshot
   replacement clears it; a refit preserves it. Scene writer exclusivity applies. */
LV_API int32_t lv_set_interface_groups(LvScene* scene, const LvInterfaceGroup* groups, uint32_t count);

typedef struct LvShot {"""),
    ])
    alter(kernel / "watertight.inc", [
        ("struct Triangle {", '#include "world_plane.inc"\n\nstruct Triangle {'),
        ("    double area;", "    double area;\n    WorldPlane support;\n    std::array<uint32_t, 3> ids;"),
        ("double far) const {", "double far, std::array<uint32_t, 2>& feature) const {"),
        ("        double distance;", """        feature = {UINT32_MAX, UINT32_MAX};
        const auto vertex = [&](size_t i) { feature = {ids[i], ids[i]}; };
        const auto edge = [&](size_t i, size_t j) {
            feature = {std::min(ids[i], ids[j]), std::max(ids[i], ids[j])};
        };
        if (v == 0 && w == 0) vertex(0);
        else if (w == 0 && u == 0) vertex(1);
        else if (u == 0 && v == 0) vertex(2);
        else if (u == 0) edge(1, 2);
        else if (v == 0) edge(2, 0);
        else if (w == 0) edge(0, 1);
        double distance;"""),
        ("Triangle make_triangle(Vec a, Vec b, Vec c) {",
         "Triangle make_triangle(Vec a, Vec b, Vec c, std::array<uint32_t, 3> ids) {"),
        ("    auto order = [&](Vec& p, Vec& q) {",
         "    auto order = [&](Vec& p, Vec& q, size_t i, size_t j) {"),
        ("            std::swap(p, q);", "            std::swap(p, q);\n            std::swap(ids[i], ids[j]);"),
        ("    order(a, b);\n    order(b, c);\n    order(a, b);",
         "    order(a, b, 0, 1);\n    order(b, c, 1, 2);\n    order(a, b, 0, 1);"),
        (" : Vec{}, area};", " : Vec{}, area, WorldPlane::from(a, b, c), ids};"),
    ])
    alter(kernel / "lidar_lab.cpp", [
        ('};\n\n#include "contacts.inc"', '''    WorldPlane support;
    std::array<uint32_t, 2> feature;
    uint32_t group;
    bool world_support;
};

#include "support.inc"
#include "contacts.inc"'''),
        ("    Snapshot snapshot;", "    Snapshot snapshot;\n    std::vector<Binding> interfaces;"),
        ("void lv_destroy(LvScene* scene) { delete scene; }",
         "void lv_destroy(LvScene* scene) { delete scene; }\n" + BINDINGS),
        ("        scene->snapshot = std::move(next);",
         "        scene->snapshot = std::move(next);\n        scene->interfaces.clear();"),
        ("        const RayProjection projected(local);",
         "        const RayProjection projected(local);\n        const PlanePlacement placement(pose);"),
        ("make_triangle(a, b, c)", "make_triangle(a, b, c, {t.i0, t.i1, t.i2})"),
        ("mesh.frames[t.i2].at(vertex_fraction));",
         "mesh.frames[t.i2].at(vertex_fraction), {t.i0, t.i1, t.i2});"),
        ("            double range = triangle->intersect(projected, contacts.far);",
         "            std::array<uint32_t, 2> feature;\n            double range = triangle->intersect(projected, contacts.far, feature);"),
        ("            contacts.insert({{range, 0.0, normal, obj.id, t.surface_id}, diffuse, t.transmission});",
         """            const auto group = group_of(scene.interfaces, obj.id, t.surface_id);
            contacts.insert({{range, 0.0, normal, obj.id, t.surface_id}, diffuse, t.transmission,
                             placement.at(triangle->support), feature, group,
                             placement.world});"""),
    ])
    alter(kernel / "contacts.inc", [(INSERT, EXACT_INSERT)])
    return original


def main():
    parser = argparse.ArgumentParser(description="Build and verify the certified-interface LiDAR candidate.")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir()
    upstream = prepare(out)
    checked(["g++", *FLAGS, "-DM04_COUNT=0", "-DM04_MESH_SAH=0", "-DM04_INSTANCE_SAH=0",
             "-DLIDAR_LAB_BUILD", "-shared", "-I.", "lidar/lidar_lab.cpp",
             "-Wl,--out-implib,liblidar_lab.dll.a", "-o", "lidar_lab.dll"], out, out / "kernel.log")
    for name, source in [("controls", SOURCE / "lidar/controls.cpp"),
                         ("seam_probe", SEAMS / "seam_probe.cpp"),
                         ("lidar_maturation", SOURCE / "lidar/lidar_maturation.cpp"),
                         ("lidar_bench", RELEASE / "lidar/lidar_bench.cpp")]:
        checked(["g++", *FLAGS, "-Ilidar", str(source), "liblidar_lab.dll.a", "-o", name + ".exe"],
                out, out / f"build-{name}.log")
    checked(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
             str(SOURCE / "lidar/exemple_c.c"), "-Ilidar", "liblidar_lab.dll.a", "-o", "c_abi.exe"],
            out, out / "build-c.log")
    for name, arguments in [("controls", ["corrected", "controls.csv"]), ("c_abi", []),
                            ("lidar_maturation", []), ("lidar_bench", [])]:
        checked([str(out / (name + ".exe")), *arguments], out, out / (name + ".log"))
    (out / "environment.json").write_text(json.dumps({
        "baseline": upstream, "sources": {p.relative_to(out).as_posix(): sha(p) for p in (out / "lidar").iterdir()},
        "build_recipe": sha(Path(__file__)), "build_flags": FLAGS, "binary": sha(out / "lidar_lab.dll"),
        "compiler": subprocess.check_output(["g++", "--version"], text=True).splitlines()[0],
    }, indent=2) + "\n", encoding="utf-8")
    print("C ABI, M05 optical and edge controls, LiDAR and maturation suites passed")


if __name__ == "__main__":
    main()
