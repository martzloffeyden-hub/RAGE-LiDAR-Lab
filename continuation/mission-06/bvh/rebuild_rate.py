"""Reproduce the controlled BVH rebuild-rate sweep with the Mission 05 sources."""

import argparse
import csv
import hashlib
import itertools
import json
import platform
import random
import shutil
import subprocess
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
CONTINUATION = HERE.parents[1]
M05 = CONTINUATION / "mission-05-2026-12-01/lidar/evidence-final/candidate"
SAH = CONTINUATION / "mission-04-2026-12-01/lidar/sah_partition.inc"
VARIANTS = {"median": (0, 0), "mesh": (1, 0), "both": (1, 1)}
VARIANT_ORDERS = tuple(itertools.permutations(VARIANTS))
RATES = (0, 1, 2, 4)
RATE_ORDERS = tuple(tuple(RATES[(shift + i) % 4] for i in (0, 1, 3, 2)) for shift in range(4))
ORDERS = tuple(itertools.product(RATE_ORDERS, VARIANT_ORDERS))
FLAGS = ["-std=c++20", "-O3", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
         "-D_GLIBCXX_ASSERTIONS", "-static", "-ffp-contract=off"]
FILES = ("Timing.cpp", "lab_counts.h", "profile.h", "lidar/lidar_lab.cpp", "lidar/lidar_lab.h",
         "lidar/contacts.inc", "lidar/watertight.inc", "hybrid/geometry/geometry_exchange.h",
         "hybrid/geometry/profiled_geometry.cpp", "continuation/scan/scan_batch.h",
         "continuation/scan/profiled_scan.cpp")
SCAN = "continuation/scan"


def replace(source, old, new):
    assert source.count(old) == 1, old
    return source.replace(old, new)


def driver(source):
    source = replace(source, "#include <stdexcept>", "#include <stdexcept>\n#include <string>")
    source = replace(source, "warmups = 2, measured = 10", "warmups = 5, measured = 20")
    start = source.index("enum class Pattern")
    end = source.index("    const auto front=", start)
    source = source[:start] + """void measure(std::ostream& out, uint32_t count, uint32_t quarters) {
""" + source[end:]
    source = replace(source, "    const auto fixed=catalog({front,back,proxy,mobile,revision(relief(12,1000,0,Optical))});",
                     """    const auto panel=relief(12,1000,0,Optical);
    auto active=catalog({front,back,proxy,mobile,revision(panel)});""")
    source = replace(source, "        std::array<ScanWindow,windows> frames;",
                     """        // Each firing phase gets the same number of revised scans.
        const bool revise=(run/5+run%5)%4<quarters;
        std::array<ScanWindow,windows> frames;""")
    start = source.index("            auto chosen=fixed;")
    end = source.index("                instances,motions}", start)
    source = source[:start] + """            if (revise) active=catalog({front,back,proxy,mobile,revision(panel)});
            frames[i]={active,{begin+i*duration/windows,begin+(i+1)*duration/windows,
                         """ + source[end:]
    source = replace(source, "counters.built_meshes==expected_builds(pattern,run)",
                     "counters.built_meshes==(revise ? 2*windows+(run==0 ? 3 : 0) : (run==0 ? 5 : 0))")
    source = replace(source, "out << label << ',' << count+14", "out << quarters << ',' << revise << ',' << count+14")
    source = replace(source, "if (argc != 2)", "if (argc != 6)")
    source = replace(source, '"case,instances,', '"quarters,revised,instances,')
    start = source.index("        native_control(std::clog);")
    end = source.index("    } catch", start)
    source = source[:start] + """        std::array<uint32_t,4> rates;
        for (size_t i=0; i<rates.size(); ++i) rates[i]=std::stoul(argv[i+2]);
        auto sorted=rates;
        std::ranges::sort(sorted);
        check(sorted==std::array<uint32_t,4>{0,1,2,4},"rate order");
        for (auto rate : rates) measure(out, 512, rate);
""" + source[end:]
    start = source.index("\n#ifdef SHARE_REVISIONS\nGeometryMesh plate")
    end = source.index("\n}  // namespace", start)
    source = source[:start] + source[end:]
    return source


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(command, log, cwd, evidence_command=None):
    with log.open("wb") as stream:
        stream.write(("$ " + subprocess.list2cmdline(evidence_command or command) + "\n").encode())
        stream.flush()
        subprocess.run(command, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT, check=True)


def build(output, source, sah):
    stage = output / "build"
    stage.mkdir()
    for name in FILES:
        target = stage / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / name, target)
    shutil.copyfile(sah, stage / "lidar/sah_partition.inc")
    (stage / "rate.cpp").write_text(driver((stage / "Timing.cpp").read_text(encoding="utf-8")),
                                  encoding="utf-8", newline="\n")
    for name, (mesh, instance) in VARIANTS.items():
        (stage / name).mkdir()
        run(["g++", *FLAGS, "-DLIDAR_LAB_BUILD", "-DM04_COUNT=0", f"-DM04_MESH_SAH={mesh}",
             f"-DM04_INSTANCE_SAH={instance}", "-I.", "-shared", "lidar/lidar_lab.cpp",
             f"-Wl,--out-implib,{name}/liblidar_lab.dll.a", "-o", f"{name}/lidar_lab.dll"],
            output / f"build-{name}.log", stage)
    run(["g++", *FLAGS, "-DSHARE_REVISIONS", f"-I{SCAN}", "-include", "profile.h", "rate.cpp",
         f"{SCAN}/profiled_scan.cpp", "hybrid/geometry/profiled_geometry.cpp",
         "median/liblidar_lab.dll.a", "-o", "RateBench.exe"], output / "build-bench.log", stage)
    for name in VARIANTS:
        shutil.copyfile(stage / "RateBench.exe", stage / name / "RateBench.exe")
    files = (*FILES, "lidar/sah_partition.inc", "rate.cpp", "RateBench.exe",
             *(f"{name}/lidar_lab.dll" for name in VARIANTS))
    metadata = dict(compiler=subprocess.check_output(["g++", "--version"], text=True).splitlines()[0],
                    system=platform.system(), machine=platform.machine(), flags=FLAGS, variants=VARIANTS,
                    sha256={name: digest(stage / name) for name in files})
    write_json(output / "environment.json", metadata)
    return stage


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def game_absent():
    command = "$items = Get-Process -ErrorAction Stop | Where-Object ProcessName -in GTA5,GTA5_Enhanced; if ($items) { exit 3 }"
    subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", command], check=True)


def collect(output, stage, blocks):
    logs = output / "runs"
    logs.mkdir()
    records = []
    with (output / "game-process.csv").open("w", encoding="ascii") as checks:
        checks.write("block,position,absent\n")
        for block, (rate_order, variant_order) in enumerate(ORDERS[:blocks]):
            game_absent()
            checks.write(f"{block},before,1\n")
            checks.flush()
            for position, variant in enumerate(variant_order):
                path = logs / f"{block:02d}-{variant}.csv"
                binary = stage / variant / "RateBench.exe"
                args = [str(n) for n in rate_order]
                run([str(binary), str(path), *args], path.with_suffix(".log"), binary.parent,
                    ["RateBench.exe", path.name, *args])
                with path.open(newline="", encoding="ascii") as stream:
                    records.extend(dict(block=block, position=position, variant=variant, **row)
                                   for row in csv.DictReader(stream))
            game_absent()
            checks.write(f"{block},after,1\n")
            checks.flush()
            if (block + 1) % 4 == 0:
                print(f"timing blocks {block+1}/{blocks}", flush=True)
    with (output / "samples.csv").open("w", newline="", encoding="ascii") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def qualified(path):
    data = {}
    signatures = {}
    with path.open(newline="", encoding="ascii") as stream:
        for row in csv.DictReader(stream):
            block, position, rate, run_index, warm, phase, revised, builds = (
                int(row[field]) for field in ("block", "position", "quarters", "run", "warmup",
                                             "phase", "revised", "builds"))
            variant = row["variant"]
            _, permutation = ORDERS[block]
            assert permutation[position] == variant and warm == (run_index < 5) and phase == run_index % 5
            assert 0 <= run_index < 25 and rate in RATES and int(row["instances"]) == 526
            assert revised == ((run_index // 5 + phase) % 4 < rate)
            assert builds == (64 * revised + (5 - 2 * revised if run_index == 0 else 0))
            assert all(int(row[field]) == 0 for field in ("trace_rays", "instance_nodes", "instance_bounds",
                       "mesh_entries", "mesh_nodes", "planar_pretests", "triangle_tests", "triangle_hits"))
            assert 0 <= int(row["flagged"]) <= int(row["shots"]) and int(row["shots"]) > 0
            key = (block, variant, rate, run_index)
            assert key not in data, key
            signature = tuple(row[field] for field in ("shots", "echoes", "revision_echoes", "flagged", "signature"))
            assert signatures.setdefault(run_index, signature) == signature, (key, signatures[run_index], signature)
            data[key] = row
    blocks, remainder = divmod(len(data), len(VARIANTS) * len(RATES) * 25)
    assert not remainder and blocks in (1, len(ORDERS))
    expected_order = [(block, variant, rate, run_index)
                      for block, (rates, variants) in enumerate(ORDERS[:blocks])
                      for variant, rate, run_index in itertools.product(variants, rates, range(25))]
    assert list(data) == expected_order
    assert len({signature[-1] for signature in signatures.values()}) == 25
    assert any(int(signature[2]) > 0 for signature in signatures.values())
    for block, variant, rate, phase in itertools.product(range(blocks), VARIANTS, RATES, range(5)):
        assert sum(int(data[block, variant, rate, run_index]["revised"])
                   for run_index in range(5+phase, 25, 5)) == rate
    return data, blocks, len(signatures)


def quantile(values, fraction):
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    index = int(position)
    return ordered[index] + (position - index) * (ordered[min(index + 1, len(ordered) - 1)] - ordered[index])


def reduce(values, statistic, draws):
    def evaluate(indices):
        return statistic(list(itertools.chain.from_iterable(values[i] for i in indices)))

    estimate = evaluate(range(len(values)))
    interval = None
    if draws:
        samples = [evaluate(indices) for indices in draws]
        interval = [quantile(samples, p) for p in (0.025, 0.975)]
    return {"estimate_ms": estimate, "interval_95_ms": interval}


def analyse(output):
    data, blocks, signatures = qualified(output / "samples.csv")
    rng = random.Random(20261202)
    strata = [[i for i in range(blocks) if i % 6 == order] for order in range(6)]
    draws = [[rng.choice(s) for s in strata for _ in s] for _ in range(2000)] if blocks > 1 else []
    measured = range(5, 25)

    def times(block, variant, rate, run_index):
        row = data[block, variant, rate, run_index]
        prep, submit = (float(row[field]) for field in ("input_ms", "submit_ms"))
        build_ms, geometry, trace = (int(row[field])*1e-6 for field in ("mesh_build_ns", "geometry_ns", "trace_ns"))
        assert 0 <= build_ms <= geometry <= submit and 0 <= trace <= submit and prep >= 0
        assert (build_ms > 0) == (int(row["builds"]) > 0)
        return {"elapsed": prep+submit, "submit": submit, "mesh_build": build_ms,
                "geometry": geometry, "native": trace}

    timings = {(block, variant, rate, r): times(block, variant, rate, r)
               for block, variant, rate, r in itertools.product(range(blocks), VARIANTS, RATES, measured)}
    fields = ("elapsed", "submit", "mesh_build", "geometry", "native")
    result = dict(blocks=blocks, measured_scans=len(timings), unique_scan_signatures=signatures,
                  bootstrap_draws=len(draws), samples_per_variant_rate=blocks*len(measured),
                  deadline_submit_20ms={}, comparisons={})
    for rate in RATES:
        result["deadline_submit_20ms"][rate] = {
            v: sum(timings[b, v, rate, r]["submit"] <= 20 for b in range(blocks) for r in measured)
            for v in VARIANTS}
    for variant, rate in itertools.product(("mesh", "both"), RATES):
        paired = [[(timings[b, "median", rate, r], timings[b, variant, rate, r],
                    timings[b, "median", 0, r], timings[b, variant, 0, r],
                    int(data[b, variant, rate, r]["revised"]), r % 5)
                   for r in measured] for b in range(blocks)]
        result["comparisons"][f"{variant}:{rate}"] = comparison(paired, fields, draws)
    write_json(output / "summary.json", result)


def comparison(paired, fields, draws):
    stats = {field: reduce(paired, lambda rows: median(b[field] - a[field] for a, b, *_ in rows), draws)
             for field in fields}
    stats["p95_submit"] = reduce(paired, lambda rows: quantile([b["submit"] for _, b, *_ in rows], .95)
                                - quantile([a["submit"] for a, *_ in rows], .95), draws)
    stats["submit_interaction_vs_fixed"] = reduce(
        paired, lambda rows: median((b["submit"]-a["submit"]) - (d["submit"]-c["submit"])
                                    for a, b, c, d, *_ in rows), draws)
    stats["submit_by_revision"] = {
        state: reduce(subset, lambda rows: median(b["submit"] - a["submit"] for a, b, *_ in rows), draws)
        for state in (0, 1)
        if (subset := [[row for row in block if row[-2] == state] for block in paired])[0]}
    stats["submit_by_phase"] = {
        phase: reduce([[row for row in block if row[-1] == phase] for block in paired],
                      lambda rows: median(b["submit"] - a["submit"] for a, b, *_ in rows), draws)
        for phase in range(5)}
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", type=Path, default=M05)
    parser.add_argument("--sah", type=Path, default=SAH)
    parser.add_argument("--smoke", action="store_true", help="execute a single validation block")
    parser.add_argument("--analyse", action="store_true", help="recompute the summary from existing samples.csv")
    args = parser.parse_args()
    if not __debug__:
        parser.error("run with assertions enabled")
    output = args.output.resolve()
    if not args.analyse:
        output.mkdir(parents=True, exist_ok=False)
        stage = build(output, args.source.resolve(), args.sah.resolve())
        collect(output, stage, 1 if args.smoke else len(ORDERS))
    analyse(output)


if __name__ == "__main__":
    main()
