import argparse
import gzip
import json
import shutil
import sys
from pathlib import Path

from build_kernel import FLAGS, HERE, M08, SOURCE, checked, sha

sys.path.insert(0, str(M08))
import bench


def main():
    parser = argparse.ArgumentParser(description="Paired dense replay with the certified collector.")
    parser.add_argument("build", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--blocks", type=int, default=48)
    parser.add_argument("--baseline", type=Path, default=HERE.parents[1] / "build/mission-08/build")
    args = parser.parse_args()
    if args.blocks < 4 or args.blocks % 4:
        parser.error("--blocks must be a positive multiple of four")
    out = args.output.resolve()
    out.mkdir()
    old = args.baseline.resolve()
    previous = json.loads((old / "environment.json").read_bytes())
    baseline = [old / f"{name}.dll" for name in ("reference", "world", "hybrid")]
    candidate = args.build.resolve() / "lidar_lab.dll"
    for path in baseline:
        assert sha(path) == previous["binaries"][path.name], path
    expected = json.loads((candidate.parent / "environment.json").read_bytes())
    assert sha(candidate) == expected["binary"]
    probe = M08 / "dense_probe.cpp"
    assert sha(probe) == previous["probe"]
    text = probe.read_text(encoding="utf-8")
    assert text.count('"hybrid_f32"') == 1
    (out / "dense.cpp").write_text(text.replace('"hybrid_f32"', '"certified"'), encoding="utf-8")
    checked(["g++", *FLAGS, "-municode", f"-I{SOURCE / 'lidar'}", "dense.cpp", "-o", "dense.exe"],
            out, out / "build.log")
    checked([str(out / "dense.exe"), str(out), str(args.blocks), *map(str, baseline), str(candidate)],
            out, out / "run.log")
    bench.VARIANTS = ("reference", "world", "hybrid", "certified")
    result = bench.validate(out / "observations.csv")
    assert result["passed"], result["failures"]
    assert all(not row.get("attenuation_errors", 0) for key, row in result["totals"].items()
               if key.endswith("/certified"))
    bench.write_json(out / "oracle.json", result)
    with (out / "observations.csv").open("rb") as raw, gzip.open(out / "observations.csv.gz", "xb") as packed:
        shutil.copyfileobj(raw, packed)
    (out / "observations.csv").unlink()
    latency = bench.summarize_latency(out / "samples.csv", args.blocks)
    bench.write_json(out / "latency.json", latency)
    bench.write_json(out / "environment.json", {"blocks": args.blocks, "probe_source": sha(probe),
        "analysis_source": sha(M08 / "bench.py"), "runner": sha(Path(__file__)),
        "binaries": {p.name: sha(p) for p in [*baseline, candidate]},
        "timing_samples": sha(out / "samples.csv"), "observations": sha(out / "observations.csv.gz")})
    for label in ("single/ray", "thin2/ray", "thin12/ray", "thin12/pulse"):
        row = latency[label]["certified"]
        print(label, row["paired_delta_ms"], row["paired_delta_ci95_ms"],
              row["paired_delta_without_slowest_wall_per_cycle_ms"])


if __name__ == "__main__":
    main()
