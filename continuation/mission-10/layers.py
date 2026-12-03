import ctypes as c
import csv
import json
import math
import os
import shutil
from itertools import product
from pathlib import Path


class Vec(c.Structure):
    _fields_ = [(name, c.c_double) for name in "xyz"]


class Quat(c.Structure):
    _fields_ = [(name, c.c_double) for name in "xyzw"]


class Pose(c.Structure):
    _fields_ = [("position", Vec), ("rotation", Quat)]


class Triangle(c.Structure):
    _fields_ = [(name, c.c_uint32) for name in ("i0", "i1", "i2", "surface")] + [
        ("reflectance", c.c_float), ("transmission", c.c_float)]


class Instance(c.Structure):
    _fields_ = [("id", c.c_uint32), ("mesh", c.c_uint32), ("start", Pose), ("end", Pose)]


class Ray(c.Structure):
    _fields_ = [("time", c.c_uint64), ("origin", Vec), ("direction", Vec)]


class Pulse(c.Structure):
    _fields_ = [("ray", Ray), ("shot", c.c_uint64)]


class Optics(c.Structure):
    _fields_ = [(name, c.c_double) for name in ("minimum", "maximum", "signal")]


class PulseOptics(c.Structure):
    _fields_ = [("gates", Optics)] + [
        (name, c.c_double) for name in ("beam", "resolution", "extinction", "power", "noise")] + [
        ("seed", c.c_uint64), ("mode", c.c_uint32), ("reserved", c.c_uint32)]


class Echo(c.Structure):
    _fields_ = [("distance", c.c_double), ("power", c.c_double), ("normal", Vec),
                ("instance", c.c_uint32), ("surface", c.c_uint32)]


class Result(c.Structure):
    _fields_ = [("flags", c.c_uint32), ("count", c.c_uint32), ("echoes", Echo*4)]


def kernel(path):
    compiler = Path(shutil.which("g++")).resolve().parent
    with os.add_dll_directory(str(compiler)):
        dll = c.CDLL(str(path.resolve()))
    handle, index, time, ptr = c.c_void_p, c.c_uint32, c.c_uint64, c.POINTER
    signatures = {
        "create": (handle, []),
        "destroy": (None, [handle]),
        "add_mesh": (c.c_int32, [handle, ptr(Vec), index, ptr(Triangle), index, ptr(index)]),
        "set_snapshot": (c.c_int32, [handle, time, time, ptr(Instance), index]),
        "trace": (c.c_int32, [handle, ptr(Ray), index, ptr(Optics), ptr(Result)]),
        "trace_pulses": (c.c_int32, [handle, ptr(Pulse), index, ptr(PulseOptics), ptr(Result)]),
    }
    for name, (result, args) in signatures.items():
        function = getattr(dll, "lv_" + name)
        function.restype = result
        function.argtypes = args
    return dll


def trace(dll, panels, x, mode, visible_front=False):
    scene = dll.lv_create()
    assert scene
    try:
        geometry = []
        for i, (points, shift, _) in enumerate([*panels, (sheet(4), 0, "screen")], 1):
            screen = i == len(panels)+1
            vertices = (Vec*3)(*(Vec(*point) for point in points))
            reflectance = 1 if screen else .125 if visible_front else 0
            face = Triangle(0, 1, 2, 2 if screen else 1, reflectance, 0 if screen else .75)
            mesh = c.c_uint32()
            status = dll.lv_add_mesh(scene, vertices, 3, c.byref(face), 1, c.byref(mesh))
            assert status == 0, status
            pose = Pose(Vec(0, 0, shift), Quat(0, 0, 0, 1))
            geometry.append(Instance(i, mesh.value, pose, pose))
        instances = (Instance*len(geometry))(*geometry)
        assert dll.lv_set_snapshot(scene, 0, 2, instances, len(geometry)) == 0
        ray = Ray(1, Vec(x,0,0), Vec(0,0,1))
        gates = Optics(.01, 10, 0)
        result = Result()
        if mode == "ray":
            status = dll.lv_trace(scene, c.byref(ray), 1, c.byref(gates), c.byref(result))
        else:
            pulse = Pulse(ray, 7)
            optics = PulseOptics(gates, 0, 0, 0, 1, 0, 17, 0, 0)
            status = dll.lv_trace_pulses(scene, c.byref(pulse), 1, c.byref(optics), c.byref(result))
        assert status == 0
        if visible_front:
            assert result.count == 2 and result.echoes[0].surface == 1 and result.echoes[1].surface == 2
            return result.flags, result.echoes[0].distance
        assert result.count == 1
        assert result.echoes[0].surface == 2 and result.echoes[0].distance == 4
        return result.flags, result.echoes[0].power
    finally:
        dll.lv_destroy(scene)


def sheet(z, slope=0):
    return [(-1., -1., z-slope), (1., -1., z+slope), (0., 2., z)]


def certified_interfaces(panels, x, exact):
    """Count fixture interfaces with a shared provenance label and an identical world plane."""
    origin = (exact.Q(x), 0, 0)
    identities, distances = set(), []
    for points, offset, provenance in panels:
        a = tuple((p[0], p[1], p[2]+exact.Q(offset)) for p in exact.rational(points))
        normal, plane_offset = exact.plane(a)
        parameter = (plane_offset-exact.dot(origin, normal))/normal[2]
        assert parameter > 0
        point = (origin[0], origin[1], parameter)
        assert all(exact.dot(normal, exact.cross(exact.sub(y, x), exact.sub(point, x))) > 0
                   for x, y in exact.edges(a))
        nonzero = next(x for x in normal if x)
        identities.add((provenance, tuple(x/nonzero for x in (*normal, plane_offset))))
        distances.append(str(parameter))
    return len(identities), distances


def run(output, dll_dir, exact, sha):
    source = json.loads((dll_dir / "environment.json").read_bytes())
    variants = ["reference", "world", "hybrid", "hybrid_f32"]
    libraries = {}
    for name in variants:
        path = dll_dir / (name + ".dll")
        assert source["binaries"][path.name] == sha(path)
        libraries[name] = kernel(path)
    a = (sheet(1), 0, "a")
    parallel = lambda delta: [a, (sheet(1), delta, "b")]
    crossing = [a, (sheet(1, 1/64), 0, "b")]
    fixtures = {
        "exact_alias": ([a, (sheet(1)[::-1], 0, "a")], 0., 1),
        "parallel_3_9mm": (parallel(2**-8), 0., 2),
        "parallel_sub_ulp32": (parallel(2**-26), 0., 2),
        "parallel_within_f64_budget": (parallel(2**-50), 0., 2),
        "parallel_transitive_chain": ([*parallel(2**-22), (sheet(1), 2**-21, "c")], 0., 3),
        "crossing_equal_range": (crossing, 0., 2),
        "crossing_separate_ranges": (crossing, 1/16, 2),
        "crossing_above_angle_limit": ([a, (sheet(1, 1/8), 0, "b")], 0., 2),
    }
    cases = {}
    with (output / "native-layers.csv").open("w", encoding="ascii", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["case", "variant", "mode", "expected_interfaces", "observed_interfaces", "flags", "screen_power"])
        for label, (panels, x, layers) in fixtures.items():
            count, distances = certified_interfaces(panels, x, exact)
            assert count == layers
            cases[label] = {"expected": layers, "exact_ranges": distances, "observed": {}}
            for name, mode in product(variants, ("ray", "pulse")):
                flags, power = trace(libraries[name], panels, x, mode)
                assert flags in (0, 16)
                n = next((k for k in range(1,4) if math.isclose(power*16, .75**(2*k), rel_tol=1e-12)), None)
                assert n is not None, (label, name, mode, power)
                if mode == "ray":
                    cases[label]["observed"][name] = [n, flags]
                else:
                    assert cases[label]["observed"][name] == [n, flags], (label, name)
                writer.writerow([label, name, mode, count, n, flags, power])
    for label in ("exact_alias", "parallel_3_9mm", "crossing_separate_ranges"):
        assert all(n == cases[label]["expected"] and flags == 0
                   for n, flags in cases[label]["observed"].values()), label
    assert cases["crossing_equal_range"]["observed"] == {
        "reference": [2, 0], "world": [1, 0], "hybrid": [1, 0], "hybrid_f32": [1, 0],
    }
    assert all(result == [1, 0] for result in cases["crossing_above_angle_limit"]["observed"].values())
    for label in ("crossing_equal_range", "crossing_above_angle_limit"):
        panels, x, _ = fixtures[label]
        cases[label]["isolated_ranges_binary64"] = {
            name: [trace(dll, [panel], x, "ray", visible_front=True)[1].hex() for panel in panels]
            for name, dll in libraries.items()
        }
    assert cases["parallel_transitive_chain"]["observed"]["hybrid_f32"] == [1, 16]
    assert cases["parallel_sub_ulp32"]["observed"]["hybrid_f32"] == [1, 0]
    assert cases["parallel_within_f64_budget"]["observed"]["hybrid"] == [1, 0]
    return {"observations": len(cases)*len(variants)*2, "cases": cases,
            "binaries": {name: source["binaries"][name+".dll"] for name in variants}}
