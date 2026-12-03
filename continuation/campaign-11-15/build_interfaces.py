"""Build Mission 14 from the unchanged, fingerprint-checked December revision."""
import argparse
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "revision-2026-12-03"))
import build_kernel as revision
prepare_revision = revision.prepare


def prepare(output):
    baseline = prepare_revision(output)
    kernel = output / "lidar"
    shutil.copyfile(HERE / "interface_classes.inc", kernel / "interface_classes.inc")
    revision.alter(kernel / "support.inc", [
        ("""bool same_interface(const Contact& a, const Contact& b) {
    if (a.group != b.group) return false;
    if (!a.group && a.feature[0] != UINT32_MAX &&
        a.echo.instance_id == b.echo.instance_id && a.feature == b.feature) return true;
    if (a.world_support != b.world_support) return false;
    if (!a.world_support && a.echo.instance_id != b.echo.instance_id) return false;
    return a.support.n != WorldPlane::Lattice{} && a.support.n == b.support.n && a.support.h == b.support.h;
}""",
         """std::array<double, 7> frame_key(LvPose pose) {
    auto q = pose.rotation;
    if (std::tuple{q.w, q.z, q.y, q.x} < std::tuple{0., 0., 0., 0.})
        q = {-q.x, -q.y, -q.z, -q.w};
    return {pose.position.x, pose.position.y, pose.position.z, q.x, q.y, q.z, q.w};
}"""),
    ])
    revision.alter(kernel / "lidar_lab.cpp", [
        ("    bool world_support;", """    bool world_support;
    std::array<double, 7> frame;
    uint32_t mesh, face;"""),
        ("        const PlanePlacement placement(pose);",
         "        const PlanePlacement placement(pose);\n        const auto frame = frame_key(pose);"),
        ("                             placement.world});",
         """                             placement.world,
                             placement.world && triangle->support.n != WorldPlane::Lattice{}
                                 ? std::array<double, 7>{} : frame, obj.mesh, index});"""),
        ("                 const LvOptics* optics, LvResult* out) {",
         "                 const LvOptics* optics, LvResult* out) try {"),
        ("                        const LvPulseOptics* optics, LvResult* out) {",
         "                        const LvPulseOptics* optics, LvResult* out) try {"),
        ("    for (uint32_t i = 0; i < count; ++i) {\n        LvResult& result",
         "    InterfaceCandidates candidates;\n    for (uint32_t i = 0; i < count; ++i) {\n        LvResult& result"),
        ("    for (uint32_t i = 0; i < count; ++i) {\n        auto& result",
         "    InterfaceCandidates candidates;\n    for (uint32_t i = 0; i < count; ++i) {\n        auto& result"),
        ("Contacts contacts(optics->max_range_m);", "Contacts contacts(optics->max_range_m, candidates);"),
        ("Contacts contacts(optics->gates.max_range_m);", "Contacts contacts(optics->gates.max_range_m, candidates);"),
        ("    return LV_OK;\n}\n\nint32_t lv_trace_pulses",
         "    return LV_OK;\n} catch (const std::bad_alloc&) {\n    std::fill_n(out, count, LvResult{});\n    return LV_NO_MEMORY;\n}\n\nint32_t lv_trace_pulses"),
        ("        resolve_pulse(pool, pool_count, shot_key, *optics, result);\n    }\n    return LV_OK;\n}",
         """        resolve_pulse(pool, pool_count, shot_key, *optics, result);
    }
    return LV_OK;
} catch (const std::bad_alloc&) {
    std::fill_n(out, count, LvResult{});
    return LV_NO_MEMORY;
}"""),
    ])
    revision.alter(kernel / "contacts.inc", [
        ("struct Contacts {", '#include "interface_classes.inc"\n\nstruct Contacts {'),
        ("std::array<Contact, LV_MAX_CONTACTS + 1> raw;", """std::array<Contact, LV_MAX_CONTACTS + 1> raw;
    InterfaceCandidates& candidates;"""),
        ("    explicit Contacts(double max_range) : far(max_range) {}",
         """    Contacts(double max_range, InterfaceCandidates& workspace) : candidates(workspace), far(max_range) {
        candidates.nodes.clear();
    }"""),
        ("    void insert(Contact hit) {", """    void insert(Contact hit) { candidates.insert(hit); }

    void keep(Contact hit) {"""),
        ("""        const double range = hit.echo.distance_m;
        if (range > far) return;
        if (hit.transmission == 0) {
            far = std::min(far, range + SameSurfaceDistance);
            while (raw_count > 0 && raw[raw_count - 1].echo.distance_m > far) --raw_count;
        }
""" + revision.EXACT_INSERT,
         "        auto slot = std::lower_bound(raw.begin(), raw.begin() + raw_count, hit, closer);\n"),
        ("    void finalize(bool pulse) {", """    void finalize(bool pulse) {
        candidates.resolve([&](Contact hit) { keep(hit); });"""),
    ])
    return baseline


if __name__ == "__main__":
    revision.prepare = prepare
    revision.main()
