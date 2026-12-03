"""Paired timing of the December revision and the connected-interface candidate."""
import gzip
import json
import shutil
import sys
from pathlib import Path

from build_interfaces import revision

sys.path.insert(0, str(revision.M08))
import bench


def main():
    baseline, candidate, output = (Path(arg).resolve() for arg in sys.argv[1:4])
    blocks = int(sys.argv[4]) if len(sys.argv) > 4 else 48
    assert blocks >= 4 and blocks % 4 == 0
    output.mkdir()
    binaries = [baseline / "lidar_lab.dll", candidate / "lidar_lab.dll"]
    for path in binaries:
        assert revision.sha(path) == json.loads((path.parent / "environment.json").read_bytes())["binary"]
    probe = revision.M08 / "dense_probe.cpp"
    source = probe.read_text(encoding="utf-8")
    assert source.count('"hybrid_f32"') == 1
    (output / "dense.cpp").write_text(source.replace('"hybrid_f32"', '"connected"'), encoding="utf-8")
    revision.checked(["g++", *revision.FLAGS, "-municode", f"-I{revision.SOURCE / 'lidar'}",
                      "dense.cpp", "-o", "dense.exe"], output, output / "build.log")
    old, new = binaries
    revision.checked([str(output / "dense.exe"), str(output), str(blocks), str(old), str(old), str(new), str(new)],
                     output, output / "run.log")
    names = {"reference": "december", "world": "december_repeat", "hybrid": "components_repeat",
             "connected": "components"}
    bench.VARIANTS = tuple(names)
    result = bench.validate(output / "observations.csv")
    for key, counts in result["totals"].items():
        if counts["attenuation_errors"]:
            result["failures"].append((key, "attenuation mismatch"))
    assert not result["failures"], result["failures"]
    bench.write_json(output / "oracle.json", result)
    with (output / "observations.csv").open("rb") as raw, gzip.open(output / "observations.csv.gz", "xb") as packed:
        shutil.copyfileobj(raw, packed)
    timings = bench.summarize_latency(output / "samples.csv", blocks)
    report = {key: {names[label]: row for label, row in samples.items()} for key, samples in timings.items()}
    bench.write_json(output / "latency.json", report)
    bench.write_json(output / "environment.json", {"blocks": blocks, "probe_source": revision.sha(probe),
        "analysis_source": revision.sha(revision.M08 / "bench.py"), "runner": revision.sha(Path(__file__)),
        "sample_labels": names, "december_binary": revision.sha(old), "components_binary": revision.sha(new),
        "timing_samples": revision.sha(output / "samples.csv"),
        "observations": revision.sha(output / "observations.csv.gz")})
    for label in ("single/ray", "thin2/ray", "thin12/ray", "thin12/pulse"):
        row = report[label]["components"]
        print(label, row["paired_delta_ms"], row["paired_delta_ci95_ms"],
              row["paired_delta_without_slowest_wall_per_cycle_ms"])


if __name__ == "__main__":
    main()
