"""Alternate equivalent native capacity runs for a baseline and the CCD build."""

import argparse
import hashlib
import json
import statistics
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def benchmark(exe, output):
    subprocess.run([exe, output], stdout=subprocess.DEVNULL, check=True)
    result = json.loads((output / "banc-natif.json").read_bytes())
    assert result["abi"] == 1 and result["assertions_pass"]
    return result["capacity"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--pairs", type=int, default=5)
    args = parser.parse_args()
    if args.pairs < 1:
        parser.error("--pairs must be positive")

    paths = {name: getattr(args, name).resolve(strict=True) for name in ("baseline", "candidate")}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    proof = {
        "pairs": args.pairs,
        "step_hz": 240,
        "substeps_per_frame": 4,
        "iterations_per_substep": 8,
        "tests": {},
    }
    for name, exe in paths.items():
        proof["tests"][name] = {
            "bench_sha256": digest(exe),
            "dll_sha256": digest(exe.with_name("SoftBodyCore.dll")),
            "runs": [],
        }
    with TemporaryDirectory(dir=args.output.parent) as working:
        for index in range(args.pairs):
            order = ("baseline", "candidate") if index % 2 == 0 else ("candidate", "baseline")
            for name in order:
                sample = benchmark(paths[name], Path(working) / name)
                proof["tests"][name]["runs"].append(sample)
    for test in proof["tests"].values():
        runs = test["runs"]
        test["median_p95_ms_by_instances"] = {
            str(row["instances"]): statistics.median(run[index]["p95_ms"] for run in runs)
            for index, row in enumerate(runs[0])
        }
    args.output.write_text(json.dumps(proof, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
