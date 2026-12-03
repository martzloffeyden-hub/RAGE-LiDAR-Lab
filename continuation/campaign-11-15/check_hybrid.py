"""Rebuild the host and verify a single, identified LiDAR kernel in the hybrid exchange."""
import argparse
import json
import os
import shutil
from pathlib import Path

from build_interfaces import HERE, revision

ROOT = HERE.parents[1]
RAGE = ROOT / "hybrid/rage"
ACK = ROOT / "continuation/host"
COUPLING = ROOT / "hybrid/coupling"
SOFT = ROOT / "softbody"


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("candidate", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--prior-gate", type=Path)
    cli.add_argument("--shvdn3", type=Path)
    args = cli.parse_args()
    out, candidate = args.output.resolve(), args.candidate.resolve()
    out.mkdir()
    kernel = candidate / "lidar_lab.dll"
    assert revision.sha(kernel) == json.loads((candidate / "environment.json").read_bytes())["binary"]
    checked = revision.checked

    def run(command, name):
        checked(command, out, out / name)

    compiler = shutil.which("g++")
    assert compiler, "MinGW-w64 g++ is required."
    run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(SOFT / "build.ps1"),
         "-Cxx", compiler], "build-softbody.log")
    for source in (kernel, SOFT / "bin/SoftBodyCore.dll"):
        shutil.copyfile(source, out / source.name)
    flags = ["-std=c++20", "-O3", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
             "-D_GLIBCXX_ASSERTIONS", "-static", "-Wl,--no-insert-timestamp"]
    run(["g++", *flags, str(ROOT / "hybrid/geometry/geometry_exchange.cpp"),
         str(ROOT / "hybrid/geometry/geometry_checks.cpp"), str(candidate / "liblidar_lab.dll.a"),
         str(SOFT / "bin/libSoftBodyCore.dll.a"), "-o", "geometry.exe"], "build-geometry.log")
    run([str(out / "geometry.exe")], "geometry.log")
    run(["g++", *flags, "-DHY_BUILD_DLL", "-shared", str(COUPLING / "hybrid_exchange.cpp"),
         "-Wl,--out-implib,libHybridExchange.dll.a", "-o", "HybridExchange.dll"], "build-exchange.log")
    run(["g++", *flags, str(COUPLING / "exchange_bench.cpp"), "libHybridExchange.dll.a",
         str(SOFT / "bin/libSoftBodyCore.dll.a"), "-o", "exchange.exe"], "build-exchange-bench.log")
    run([str(out / "exchange.exe"), "exchange-controls.csv", "exchange-capacity.csv", "exchange-latency.csv"],
        "exchange.log")
    csc = Path(os.environ["WINDIR"]) / "Microsoft.NET/Framework64/v4.0.30319/csc.exe"
    managed = [COUPLING / "HybridNative.cs", RAGE / "ImpulsePlan.cs", RAGE / "RageEntityPort.cs"]

    def compile_cs(name, files, *options):
        target = out / name
        run([str(csc), "/nologo", "/unsafe+", "/platform:x64", "/optimize+", "/warnaserror+",
             f"/out:{target}", *options, *map(str, files)], "build-" + name + ".log")
        return target

    for name, gate, arguments in (("current", ACK / "HostAckGate.cs", []),
                                  ("legacy", args.prior_gate, ["legacy"])):
        if gate:
            bench = compile_cs(name + ".exe", [gate.resolve(), ACK / "HostAckBench.cs", *managed,
                                              RAGE / "RagePortBench.cs"], "/main:HostAckBench")
            run([str(bench), *arguments], "host-" + name + ".csv")
    if args.shvdn3:
        refs = ["/target:library", f"/reference:{args.shvdn3.resolve()}"]
        compile_cs("HostAcknowledgement.dll", [ACK / "HostAckGate.cs", *managed], *refs)
        compile_cs("CampaignProbe.dll", [HERE / "CampaignProbe.cs"], *refs, "/reference:System.Windows.Forms.dll")
    probe = compile_cs("probe-harness.exe", [HERE / "CampaignProbe.cs", HERE / "ProbeHarness.cs"],
                       "/reference:System.Windows.Forms.dll")
    run([str(probe), str(out / "capture-harness")], "probe-harness.log")
    from fixture_trace import classify, write_rows
    for mode in ("normal", "blocked"):
        root = out / "capture-harness" / mode
        capture, = (path for path in (root / "scripts/RageLabCampaign").iterdir() if path.is_dir())
        shots = []
        result = classify(capture, .01, 3, shots)
        assert result["seen_generations"] == 2 and result["operator_marks"] == 1, result
        assert result["run_status"][-1] == ("complete" if mode == "normal" else "pending_at_drain_limit"), result
        if mode == "normal":
            assert result["availability"]["async/Ready"] == 240
        else:
            assert result["availability"]["async/unresolved"] == 7
        write_rows(root / "qualified.csv", shots, shots[0])
        (root / "summary.json").write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")
    artifacts = {p.name: revision.sha(p) for p in out.glob("*.dll")}
    receipt = {"artifacts": artifacts, "compiler": Path(compiler).name,
               "shvdn3": revision.sha(args.shvdn3) if args.shvdn3 else None}
    (out / "environment.json").write_text(json.dumps(receipt, indent=2)+"\n", encoding="utf-8")
    print((out / "geometry.log").read_text().strip())
    print("Host controls", len((out / "host-current.csv").read_text().splitlines()) - 1)


if __name__ == "__main__":
    main()
