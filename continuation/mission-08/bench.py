import argparse
import csv
import gzip
import hashlib
import json
import math
import os
import platform
import random
import shutil
import statistics
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path


HERE = Path(__file__).resolve().parent
CONTINUATION = HERE.parent
SEAMS = CONTINUATION / "mission-07/seams"
REFERENCE = CONTINUATION / "mission-06/source-m05"
sys.path.insert(0, str(SEAMS))
from seam_study import stage
VARIANTS = ("reference", "world", "hybrid", "hybrid_f32")
LAYERS = {"single": 1, "duplicate": 1, "spaced2": 2, "thin2": 2, "thin12": 12}
MODES = ("ray", "pulse")
SHOTS = 4096
FLAGS = ["-std=c++20", "-O3", "-Wall", "-Wextra", "-Werror", "-ffp-contract=off",
         "-static-libstdc++", "-static-libgcc"]


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def command(args, log):
    with log.open("w", encoding="utf-8") as stream:
        subprocess.run(args, stdout=stream, stderr=subprocess.STDOUT, check=True)


def prepare(build, staged):
    build.mkdir()
    compiler = subprocess.check_output(["g++", "--version"], text=True).splitlines()[0]
    environment = staged / "environment.json" if staged else SEAMS / "evidence/environment.json"
    original = json.loads(environment.read_text(encoding="utf-8"))
    assert original["tol_k"] == 16
    for path, fingerprint in original["source"].items():
        assert digest(REFERENCE / path) == fingerprint, path
        if staged:
            assert digest(staged / "reference" / path) == fingerprint, path
    sources = {}
    for variant in VARIANTS:
        folder = staged / variant if staged else build / "sources" / variant
        defines = ["-DM04_COUNT=0", "-DM04_MESH_SAH=0", "-DM04_INSTANCE_SAH=0", "-DLIDAR_LAB_BUILD"]
        if not staged:
            defines.extend(stage(REFERENCE, folder, variant, 16))
        elif variant.startswith("hybrid"):
            defines += ["-DLV_TOL_K=16", f"-DLV_GRID={int(variant == 'hybrid_f32')}"]
        files = sorted((*folder.glob("*.h"), *folder.glob("*.inc"), *folder.glob("lidar/*.*")))
        sources[variant] = {p.relative_to(folder).as_posix(): digest(p) for p in files if p.is_file()}
        command(["g++", *FLAGS, *defines, "-shared", f"-I{folder}", str(folder / "lidar/lidar_lab.cpp"),
                 "-o", str(build / f"{variant}.dll")], build / f"build-{variant}.log")
    command(["g++", *FLAGS, "-municode", f"-I{REFERENCE / 'lidar'}", str(HERE / "dense_probe.cpp"),
             "-o", str(build / "dense.exe")], build / "build-probe.log")
    write_json(build / "environment.json", {
        "compiler": compiler, "flags": FLAGS, "platform": platform.platform(),
        "cpu": platform.processor(), "logical_cpus": os.cpu_count(),
        "sources": sources, "probe": digest(HERE / "dense_probe.cpp"), "runner": digest(Path(__file__)),
        "binaries": {p.name: digest(p) for p in sorted((*build.glob("*.dll"), *build.glob("*.exe")))},
    })


def q(values, p):
    values = sorted(values)
    position = (len(values) - 1) * p
    lower = int(position)
    upper = math.ceil(position)
    return values[lower] + (values[upper] - values[lower]) * (position - lower)


def summarize_latency(path, blocks):
    data = defaultdict(dict)
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            key = row["scenario"], row["mode"], int(row["block"])
            variant = row["variant"]
            assert variant not in data[key], row
            data[key][variant] = tuple(int(row[n]) for n in ("wall_ns", "thread_cycles", "order"))
    assert len(data) == len(LAYERS) * len(MODES) * blocks
    for key, samples in data.items():
        assert set(samples) == set(VARIANTS), key
        assert sorted(order for _, _, order in samples.values()) == [0, 1, 2, 3], key
        assert all(wall > 0 and cycles > 0 for wall, cycles, _ in samples.values()), key
    boot = random.Random(818)
    result = {}
    for scenario in LAYERS:
        for mode in MODES:
            samples = [data[scenario, mode, n] for n in range(blocks)]
            result[f"{scenario}/{mode}"] = report = {}
            for variant in VARIANTS:
                assert Counter(b[variant][2] for b in samples) == dict.fromkeys(range(4), blocks // 4)
                wall = [b[variant][0] / 1e6 for b in samples]
                delta = [ms - b["reference"][0] / 1e6 for b, ms in zip(samples, wall)]
                ratio = [b[variant][1] / b["reference"][1] - 1 for b in samples]
                groups = [delta[i:i + 4] for i in range(0, blocks, 4)]
                medians = [statistics.median(v for g in boot.choices(groups, k=len(groups)) for v in g)
                           for _ in range(3000)]
                # Large wall-time per on-thread cycle can indicate a scheduling interruption.
                ratios = [max(b[k][0] / b[k][1] for k in VARIANTS) for b in samples]
                clean = sorted(range(blocks), key=ratios.__getitem__)[:math.ceil(0.9 * blocks)]
                report[variant] = {
                    "median_ms": statistics.median(wall), "p95_ms": q(wall, .95),
                    "paired_delta_ms": statistics.median(delta),
                    "paired_delta_ci95_ms": [q(medians, .025), q(medians, .975)],
                    "paired_thread_cycles_pct": 100 * statistics.median(ratio),
                    "paired_delta_without_slowest_wall_per_cycle_ms": statistics.median(delta[i] for i in clean),
                    "paired_delta_first_half_ms": statistics.median(delta[:blocks // 2]),
                    "paired_delta_second_half_ms": statistics.median(delta[blocks // 2:]),
                    "paired_delta_vs_world_ms": statistics.median(
                        (b[variant][0] - b["world"][0]) / 1e6 for b in samples),
                    "paired_thread_cycles_vs_world_pct": 100 * statistics.median(
                        b[variant][1] / b["world"][1] - 1 for b in samples),
                }
    return result


def validate(path):
    totals = defaultdict(Counter)
    witnesses = {}
    seen = defaultdict(set)
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            scenario, mode, variant = (row[k] for k in ("scenario", "mode", "variant"))
            assert mode in MODES and variant in VARIANTS
            key = f"{scenario}/{mode}/{variant}"
            shot = int(row["shot"])
            assert 0 <= shot < SHOTS and shot not in seen[key], row
            seen[key].add(shot)
            metrics = totals[key]
            flags = int(row["flags"])
            metrics["shots"] += 1
            if flags:
                metrics[f"flags_{flags}"] += 1
            if int(row["echo_count"]) != 1 or int(row["surface"]) != 2 or not math.isclose(
                    float(row["range"]), 16, abs_tol=1e-10, rel_tol=0):
                metrics["screen_errors"] += 1
                witnesses.setdefault(key + "/screen", row)
                continue
            ratio = float(row["signal"]) * 16**2
            expected = LAYERS[scenario]
            physical = next((n for n in range(14) if math.isclose(ratio, .75**(2*n), rel_tol=1e-10)), None)
            metrics[f"optical_interfaces_{physical}"] += 1
            if physical != expected:
                metrics["attenuation_errors"] += 1
                witnesses.setdefault(key + "/attenuation", row)
    assert len(totals) == len(LAYERS) * len(MODES) * len(VARIANTS)
    failures = []
    for key, count in sorted(totals.items()):
        scenario, mode, variant = key.split("/")
        if count["shots"] != SHOTS or count["screen_errors"] or any(
                k.startswith("flags_") and k != "flags_16" for k in count):
            failures.append((key, "invalid ray results"))
        if scenario.startswith("thin") and variant == "hybrid_f32":
            if count["attenuation_errors"] != SHOTS or count["optical_interfaces_1"] != SHOTS:
                failures.append((key, "thin layer counterexample changed"))
        elif scenario != "duplicate" or variant.startswith("hybrid"):
            if count["attenuation_errors"]:
                failures.append((key, "unexpected attenuation error"))
        if count["flags_16"] != (SHOTS if scenario == "thin12" and variant == "hybrid_f32" else 0):
            failures.append((key, "unexpected transitive merge flags"))
    return {"passed": not failures, "failures": failures, "totals": totals, "witnesses": witnesses}


def main():
    parser = argparse.ArgumentParser(description="Paired dense-scene replay of the retained M07 kernels.")
    parser.add_argument("output", type=Path)
    parser.add_argument("--staged", type=Path, help="Use sources staged by a retained Mission 07 run.")
    parser.add_argument("--build", type=Path, help="Reuse a build directory from an earlier run.")
    parser.add_argument("--blocks", type=int, default=48)
    args = parser.parse_args()
    if args.blocks < 4 or args.blocks % 4:
        parser.error("--blocks must be a positive multiple of four")
    output = args.output.resolve()
    output.mkdir()
    build = args.build.resolve() if args.build else output / "build"
    if not args.build:
        prepare(build, args.staged.resolve() if args.staged else None)
    compiled = json.loads((build / "environment.json").read_text(encoding="utf-8"))
    assert compiled["probe"] == digest(HERE / "dense_probe.cpp")
    for name, fingerprint in compiled["binaries"].items():
        assert digest(build / name) == fingerprint, name
    write_json(output / "environment.json", compiled | {
        "analysis_runner": digest(Path(__file__)), "blocks": args.blocks, "shots_per_trace": SHOTS,
    })
    command([str(build / "dense.exe"), str(output), str(args.blocks),
             *(str(build / f"{variant}.dll") for variant in VARIANTS)], output / "run.log")
    result = validate(output / "observations.csv")
    write_json(output / "oracle.json", result)
    with (output / "observations.csv").open("rb") as raw, gzip.open(output / "observations.csv.gz", "wb") as saved:
        shutil.copyfileobj(raw, saved)
    (output / "observations.csv").unlink()
    write_json(output / "latency.json", summarize_latency(output / "samples.csv", args.blocks))
    print(f"{args.blocks} blocks, {len(result['totals']) * SHOTS:,} oracle observations; failures={result['failures']}")
    if not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
