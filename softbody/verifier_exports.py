"""Independent OBJ / binding checks for the native chassis fixture."""

import argparse
import ctypes
import hashlib
import json
import math
import subprocess
from collections import Counter
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def obj(path):
    groups = {}
    offset = 1
    vertices = faces = None
    for line in path.read_text(encoding="ascii").splitlines():
        command, *values = line.split()
        if command == "o":
            if vertices is not None:
                offset += len(vertices)
            name, = values
            assert name not in groups
            vertices, faces = groups[name] = ([], [])
        elif command == "v":
            assert len(values) == 3
            vertices.append(tuple(float(v) for v in values))
        elif command == "f":
            assert len(values) == 3
            faces.append([int(v) - offset for v in values])
    return groups


def check_closed_volume(vertices, faces):
    uses = Counter()
    for face in faces:
        for a, b in zip(face, face[1:] + face[:1]):
            uses[a, b] += 1
    assert all(occurrences == 1 and uses[b, a] == 1 for (a, b), occurrences in uses.items())
    euler = len(vertices) - len(uses) // 2 + len(faces)
    assert euler == 2
    return sum(dot(vertices[a], cross(vertices[b], vertices[c])) for a, b, c in faces) / 6


def verify(path):
    run = json.loads((path / "banc-natif.json").read_bytes())
    mapping = json.loads((path / "chassis-correspondance.json").read_bytes())
    assert run["assertions_pass"] and run["abi"] == 1
    assert mapping["unit"] == "m" and mapping["indices"] == 0
    exports = {}
    volumes = {}
    for phase, name in (("rest", "chassis-repos.obj"), ("contact", "chassis-contact.obj")):
        artifact = path / name
        groups = obj(artifact)
        assert list(groups) == ["visible", "collision"]
        snapshot = mapping[phase]
        assert len(snapshot["nodes"]) == 16
        front, right, up = (snapshot[key] for key in ("front", "right", "up"))
        assert abs(dot(cross(front, right), up) - 1) < 1e-12
        assert all(abs(dot(axis, axis) - 1) < 1e-12 for axis in (front, right, up))
        for mesh_name, (vertices, faces) in groups.items():
            expected = mapping[mesh_name]
            assert len(vertices) == len(expected["bindings"]) and faces == expected["faces"]
            for face in faces:
                assert len(set(face)) == 3 and 0 <= min(face) <= max(face) < len(vertices)
            for vertex, binding in zip(vertices, expected["bindings"]):
                nodes, weights = binding["node"], binding["weight"]
                assert len(nodes) == len(weights) == 4 and 0 <= min(weights) <= max(weights) <= 1
                assert abs(sum(weights) - 1) < 1e-12
                evaluated = [sum(snapshot["nodes"][n][axis] * w for n, w in zip(nodes, weights)) for axis in range(3)]
                assert math.dist(vertex, evaluated) < 1e-12
        volumes[phase] = check_closed_volume(*groups["collision"])
        exports[phase] = {"sha256": digest(artifact), "sum_oriented_collision_volume_m3": volumes[phase],
                          "time_s": snapshot["time_s"]}
    assert abs(volumes["rest"] - 1.05) < 1e-12 and 0 < volumes["contact"] < volumes["rest"]
    return exports


def physics_evidence(path):
    run = json.loads((path / "banc-natif.json").read_bytes())
    for row in run["impacts"]:
        for key in ("solver_wall_s_for_1s", "p95_step_us", "max_step_us"):
            row.pop(key)
    for row in run["capacity"]:
        for key in ("p50_ms", "p95_ms", "p99_ms"):
            row.pop(key)
    for row in run["ray_capacity"]:
        row.pop("median_ms")
    for row in run["ccd_bvh"]:
        row.pop("median_create_us")
        row.pop("median_step_us")
    return run


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=here / "resultats")
    parser.add_argument("--rerun", action="store_true", help="rerun the bench and compare geometry and physical results")
    args = parser.parse_args()
    exports = verify(args.directory)
    if args.rerun:
        previous = physics_evidence(args.directory)
        execution = subprocess.run([here / "bin" / "SoftBodyBench.exe", args.directory],
                                   check=True, capture_output=True, text=True)
        assert verify(args.directory) == exports and physics_evidence(args.directory) == previous
        (args.directory / "execution.log").write_text(execution.stdout, encoding="utf-8")
    dll_path = here / "bin" / "SoftBodyCore.dll"
    dll = ctypes.CDLL(str(dll_path))
    dll.sb_abi_version.argtypes = []
    dll.sb_abi_version.restype = ctypes.c_uint32
    assert dll.sb_abi_version() == 1
    names = ("sb_abi_version", "sb_add_impulse", "sb_copy_beams", "sb_copy_nodes", "sb_copy_vertices",
             "sb_create", "sb_destroy", "sb_raycast", "sb_step", "sb_copy_ccd_stats")
    ordinals = dict(enumerate(names, start=1))
    for ordinal, name in ordinals.items():
        assert ctypes.cast(dll[ordinal], ctypes.c_void_p).value == ctypes.cast(dll[name], ctypes.c_void_p).value
    verification = {"pass": True, "deterministic_rerun_ignoring_durations": args.rerun, "export_ordinals": ordinals,
                    "objects": exports,
                    "dll_sha256": digest(dll_path), "exe_sha256": digest(here / "bin" / "SoftBodyBench.exe")}
    rendered = json.dumps(verification, indent=2) + "\n"
    if args.rerun:
        (args.directory / "verification-exports.json").write_text(rendered, encoding="utf-8")
    print(rendered, end="")


if __name__ == "__main__":
    main()
