"""Pressure tests for certified common poses and contact capacity."""
import ctypes as c
import json
import math
import sys
from pathlib import Path

from build_interfaces import revision
import check_kernel as checks

api = checks.api
gates = api.Optics(.01, 10, 0)
optics = api.PulseOptics(gates, 0, 0, 0, 1, 0, 17, 0, 0)
ray = api.Ray(1, api.Vec(0,0,0), api.Vec(0,0,1))
pulse = api.Pulse(ray, 17)


def trace(dll, scene):
    results = []
    for mode in ("ray", "pulse"):
        hit = api.Result()
        code = (dll.lv_trace(scene, c.byref(ray), 1, c.byref(gates), c.byref(hit)) if mode == "ray"
                else dll.lv_trace_pulses(scene, c.byref(pulse), 1, c.byref(optics), c.byref(hit)))
        assert code == 0
        results.append([hit.flags, hit.count, hit.echoes[0].power*16 if hit.count else 0])
    return results


def observations(dll):
    angle = .237
    rotation = (0,0,math.sin(angle),math.cos(angle))
    opposite = tuple(-x for x in rotation)
    identity = (0,0,0,1)
    front = api.sheet(1)
    partial = [(.5*x,.5*y,z) for x,y,z in front]
    unknown = [(x+2**-49,y,z) for x,y,z in front]
    cases = [
        ("rotated_translated_retessellated", [(front, 2**-26, rotation, 1), (partial, 2**-26, opposite, 2)], 1),
        ("one_ulp_pose_difference", [(front, .25, rotation, 1),
                                     (partial, math.nextafter(.25, 1), opposite, 2)], 2),
        ("off_lattice_mesh_alias", [(unknown, 2**-26, rotation, 1), (unknown, 2**-26, opposite, 1)], 1),
        ("off_lattice_different_meshes", [(unknown, 2**-26, rotation, 1), (unknown, 2**-26, opposite, 2)], 2),
        ("duplicate_pressure", [(front, 0, identity, i) for i in range(1, 65)], 1),
        ("physical_contact_limit", [(front, i/16, identity, i+1) for i in range(24)], None),
        ("opaque_before_far_stack", [(front, 0, identity, 0)] +
         [(front, i/16, identity, i+1) for i in range(24, 0, -1)], 0),
    ]
    results = []
    for label, sheets, expected in cases:
        for reverse in (False, True):
            scene = dll.lv_create()
            try:
                bodies = []
                handles = {}
                for instance, (points, z, q, ref) in enumerate(
                        [*sheets, (api.sheet(4), 0, identity, 0 if expected != 0 else 999)], 1):
                    if ref not in handles:
                        vs = (api.Vec*3)(*(api.Vec(*p) for p in points))
                        face = api.Triangle(0, 1, 2, ref, int(ref in (0,999)), 0 if ref in (0,999) else .75)
                        mesh = c.c_uint32()
                        assert dll.lv_add_mesh(scene, vs, 3, c.byref(face), 1, c.byref(mesh)) == 0
                        handles[ref] = mesh.value
                    pose = api.Pose(api.Vec(0,0,z), api.Quat(*q))
                    bodies.append(api.Instance(instance, handles[ref], pose, pose))
                snapshot = (api.Instance*len(bodies))(*reversed(bodies) if reverse else bodies)
                assert dll.lv_set_snapshot(scene, 0, 2, snapshot, len(bodies)) == 0
                results.append({"case": label, "reversed": reverse, "expected": expected, "results": trace(dll, scene)})
            finally:
                dll.lv_destroy(scene)
    return results


def main():
    baseline, candidate, output = map(Path, sys.argv[1:])
    report = {}
    for label, folder in (("before", baseline), ("after", candidate)):
        dll = folder.resolve() / "lidar_lab.dll"
        assert revision.sha(dll) == json.loads((folder / "environment.json").read_bytes())["binary"]
        report[label] = observations(api.kernel(dll))
    result = report["after"]
    for item in result:
        for flags, n, energy in item["results"]:
            expected = item["expected"]
            if expected is None:
                assert flags == 4 and n == 0, item
            else:
                assert flags == 0 and n == 1, item
                assert math.isclose(energy, 16 if expected == 0 else .75**(expected*2), rel_tol=1e-12), item
    for before, after in zip(report["before"], result):
        should_change = before["case"] in ("off_lattice_mesh_alias", "rotated_translated_retessellated")
        assert (before["results"] != after["results"]) == should_change, (before, after)
    output.write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    print(f"{2*len(result)} candidate observations checked, paired to {2*len(result)} baseline observations.")


if __name__ == "__main__":
    main()
