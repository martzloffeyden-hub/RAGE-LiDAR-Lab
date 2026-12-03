import argparse
import ctypes as c
import json
import math
import sys
from collections import Counter
from itertools import permutations
from pathlib import Path

from build_kernel import HERE, SEAMS, checked, sha

sys.path.extend([str(SEAMS), str(HERE.parent / "mission-10")])
import layers as api
import seam_study as seam


class Group(c.Structure):
    _fields_ = [(name, c.c_uint32) for name in ("instance", "surface", "group")]


def mixed_order(dll, output, expected_implicit=(1, 2)):
    # One planar overlap and a fold meet at the same indexed edge. The intended
    # source labels for this fixture designate the tilted face as a separate layer.
    points = [*api.sheet(1), (-1,0,1), (1,0,1), (0,1,1), (0,-1,1.125), *api.sheet(4)]
    vertices = (api.Vec*len(points))(*(api.Vec(*p) for p in points))
    front = [api.Triangle(0,1,2,1,0,.75), api.Triangle(3,4,5,2,0,.75),
             api.Triangle(4,3,6,3,0,.75)]
    screen = api.Triangle(7,8,9,4,1,0)
    ray = api.Ray(1, api.Vec(0,0,0), api.Vec(0,0,1))
    gates = api.Optics(.01, 10, 0)
    rows = []
    for order in permutations(range(3)):
        scene = dll.lv_create()
        try:
            triangles = (api.Triangle*4)(*(front[i] for i in order), screen)
            mesh = c.c_uint32()
            assert dll.lv_add_mesh(scene, vertices, len(points), triangles, 4, c.byref(mesh)) == 0
            pose = api.Pose(api.Vec(0,0,0), api.Quat(0,0,0,1))
            obj = api.Instance(1, mesh.value, pose, pose)
            assert dll.lv_set_snapshot(scene, 0, 2, c.byref(obj), 1) == 0
            observation = {"facet_order": order}
            groups = (Group*3)(Group(1,1,7), Group(1,2,7), Group(1,3,8))
            for label in ("implicit", "declared"):
                if label == "declared":
                    assert dll.lv_set_interface_groups(scene, groups, 3) == 0
                hit = api.Result()
                assert dll.lv_trace(scene, c.byref(ray), 1, c.byref(gates), c.byref(hit)) == 0
                assert hit.flags == 0 and hit.count == 1 and hit.echoes[0].surface == 4
                energy = hit.echoes[0].power*16
                count, = [i for i in (1,2,3) if math.isclose(energy, .75**(2*i), rel_tol=1e-12)]
                observation[label] = count
            rows.append(observation)
        finally:
            dll.lv_destroy(scene)
    assert {r["implicit"] for r in rows} == set(expected_implicit) and {r["declared"] for r in rows} == {2}
    (output / "mixed-order.json").write_text(json.dumps(rows, indent=2)+"\n", encoding="utf-8")
    return Counter(row["implicit"] for row in rows)


def build_case(dll, scene, sheets, reversed_order):
    objects = []
    for i, (vertices, z, fl, rotation) in enumerate(sheets, 1):
        vs = (api.Vec*3)(*(api.Vec(*p) for p in vertices))
        face = api.Triangle(0, 1, 2, i, 1 if fl else 0, 0 if fl else .75)
        handle = c.c_uint32()
        assert dll.lv_add_mesh(scene, vs, 3, c.byref(face), 1, c.byref(handle)) == 0
        pose = api.Pose(api.Vec(0, 0, z), api.Quat(*rotation))
        objects.append(api.Instance(i, handle.value, pose, pose))
    if reversed_order:
        objects.reverse()
    return (api.Instance*len(objects))(*objects)


def controls(dll, output):
    attach = dll.lv_set_interface_groups
    attach.argtypes = [c.c_void_p, c.POINTER(Group), c.c_uint32]
    attach.restype = c.c_int32
    refit = dll.lv_refit_snapshot
    refit.argtypes = [c.c_void_p, c.c_uint64, c.c_uint64, c.POINTER(api.Instance), c.c_uint32]
    refit.restype = c.c_int32
    identity = (0,0,0,1)
    front = api.sheet(1)
    screen = (api.sheet(4), 0, True, identity)
    normal = lambda points, z=0: (points, z, False, identity)
    checks = [
        ("crossing_low_angle", normal(api.sheet(1, 1/64)), 2, 2),
        ("crossing_above_limit", normal(api.sheet(1, 1/8)), 2, 2),
        ("separation_inside_old_f64_budget", normal(front, 2**-50), 2, 2),
        ("separation_inside_old_f32_budget", normal(front, 2**-26), 2, 2),
        ("translation", normal(api.sheet(0), 1), 1, 1),
        ("rotation_180", ([(x, -y, -z) for x,y,z in front], 0, False, (1,0,0,0)), 1, 1),
    ]
    results = []
    ray = api.Ray(1, api.Vec(0,0,0), api.Vec(0,0,1))
    pulse = api.Pulse(ray, 17)
    gates = api.Optics(.01, 10, 0)
    optics = api.PulseOptics(gates, 0, 0, 0, 1, 0, 17, 0, 0)
    for label, other, default, aliased in checks:
        for descending in (False, True):
            scene = dll.lv_create()
            try:
                bodies = build_case(dll, scene, [normal(front), other, screen], descending)
                assert dll.lv_set_snapshot(scene, 0, 2, bodies, 3) == 0
                groups = (Group*2)(Group(1,1,7), Group(2,2,7))

                def check_power(stage, expected):
                    for mode in ("ray", "pulse"):
                        hit = api.Result()
                        if mode == "ray":
                            code = dll.lv_trace(scene, c.byref(ray), 1, c.byref(gates), c.byref(hit))
                        else:
                            code = dll.lv_trace_pulses(scene, c.byref(pulse), 1, c.byref(optics), c.byref(hit))
                        assert code == 0 and hit.flags == 0 and hit.count == 1
                        screen_echo = hit.echoes[0]
                        assert screen_echo.surface == 3 and screen_echo.distance == 4
                        power = screen_echo.power
                        assert math.isclose(power*16, .75**(expected*2), rel_tol=1e-12), (label, stage, power)
                        results.append([label, descending, stage, mode, expected, power])

                check_power("unset", default)
                assert attach(scene, groups, 2) == 0
                check_power("shared group", aliased)
                groups[1].surface = 11
                assert attach(scene, groups, 2) == -1
                check_power("rejected map", aliased)
                groups[1] = Group(2,2,8)
                assert attach(scene, groups, 2) == 0
                check_power("distinct groups", 2)
                assert refit(scene, 0, 2, bodies, 3) == 0
                check_power("refit", 2)
                assert dll.lv_set_snapshot(scene, 0, 2, bodies, 3) == 0
                check_power("reset snapshot", default)
            finally:
                dll.lv_destroy(scene)
    (output / "group-controls.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    return len(results)


def main():
    parser = argparse.ArgumentParser(description="Exercise the new collection semantics and replay seam oracles.")
    parser.add_argument("build", type=Path)
    parser.add_argument("--controls-only", action="store_true")
    parser.add_argument("--connected", action="store_true", help="Expect the Mission 14 interface closure.")
    args = parser.parse_args()
    output = args.build.resolve()
    kernel = output / "lidar_lab.dll"
    env = json.loads((output / "environment.json").read_bytes())
    assert sha(kernel) == env["binary"]
    dll = api.kernel(kernel)
    cases = controls(dll, output)
    pressure = mixed_order(dll, output, (1,) if args.connected else (1, 2))
    print("C ABI grouping observations", cases, "mixed implicit layer counts", dict(pressure), flush=True)
    if args.controls_only:
        return
    rays = output / "seams.csv"
    if not rays.is_file():
        checked([str(output / "seam_probe.exe"), str(rays)], output, output / "seam_probe.log")
    witnesses = []
    main_rows, sweep = seam.analyze(rays, witnesses, 16, "certified", {})
    assert len(main_rows) == 20
    for mode in ("ray", "pulse"):
        assert main_rows[f"tee/{mode}"]["missing_front"] == 150
        assert main_rows[f"split/{mode}"].get("missing_front", 0) == 0
        assert main_rows[f"near/{mode}"].get("attenuation_error", 0) == 0
    counts = Counter()
    for row in sweep.values():
        counts.update({k: v for k,v in row.items() if isinstance(v, int)})
    assert counts["two_interfaces"] == counts["correct"] == 108392
    assert counts["merged"] == counts["other"] == 0
    evidence = {"binary_sha256": sha(kernel), "rays_sha256": sha(rays), "group_observations": cases,
                "checker_sha256": sha(Path(__file__)), "mixed_order_implicit": pressure,
                "fixtures": main_rows, "sweep_totals": counts, "sweep_by_cell": sweep, "witnesses": witnesses}
    (output / "seam-check.json").write_text(json.dumps(evidence, indent=2), encoding="utf-8")
    print("main rows", sum(r["rays"] for r in main_rows.values()), "sweep", {
         k: counts[k] for k in ("two_interfaces", "correct", "merged", "other")})
    print("ray fixture attenuation", {k: v.get("attenuation_error", 0) for k,v in main_rows.items() if k.endswith("/ray")})


if __name__ == "__main__":
    main()
