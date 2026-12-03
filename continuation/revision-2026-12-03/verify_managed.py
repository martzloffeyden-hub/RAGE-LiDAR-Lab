import argparse
import json
import os
import shutil
from pathlib import Path

from build_kernel import HERE, checked, sha


ROOT = HERE.parents[1]
SRC = HERE / "managed"
CSC = Path(os.environ["WINDIR"]) / "Microsoft.NET/Framework64/v4.0.30319/csc.exe"
FLAGS = [str(CSC), "/nologo", "/unsafe", "/platform:x64", "/optimize+"]


def compile_cs(output, name, inputs, extra=()):
    artifact = output / name
    checked([*FLAGS, f"/out:{artifact}", *extra, *map(str, inputs)], output, output / f"build-{name}.log")
    return artifact


def run(exe, output, *args):
    log = output / (exe.stem + ".log")
    checked([str(exe), *map(str, args)], output, log)
    print(exe.stem, log.read_text().splitlines()[-1], flush=True)


def main():
    parser = argparse.ArgumentParser(description="Verify managed clock, recorder, and optional RAGE boundaries.")
    parser.add_argument("output", type=Path)
    parser.add_argument("--legacy-rules", type=Path, help="Previously retained LidarRules.cs for the before control.")
    parser.add_argument("--native-abi", type=Path, help="Previously retained LidarCore binary for ABI controls.")
    parser.add_argument("--shvdn3", type=Path)
    parser.add_argument("--shvdn2", type=Path)
    parser.add_argument("--lemon-ui", type=Path)
    args = parser.parse_args()
    if args.lemon_ui and not (args.shvdn3 and args.shvdn2):
        parser.error("The full mod build requires --shvdn3 and --shvdn2 with --lemon-ui.")
    out = args.output.resolve()
    out.mkdir()
    timing = HERE / "ManagedChecks.cs"
    if args.legacy_rules:
        run(compile_cs(out, "clock-before.exe", [args.legacy_rules.resolve(), timing]), out, "legacy")

    source = (SRC / "LidarEngine.cs").read_text(encoding="utf-8-sig")
    _, marker, tail = source.partition("    internal sealed class Recorder")
    assert marker and source.count(marker) == 1
    extracted = out / "Recorder.cs"
    extracted.write_text("using System;\nusing System.Collections.Generic;\nusing System.IO;\nnamespace LidarV\n{\n"
                         + marker + tail, encoding="utf-8")
    core, rules, writer = (SRC / f"{name}.cs" for name in ("CoreInterop", "LidarRules", "CloudWriter"))
    run(compile_cs(out, "checked-mod.exe", [core, rules, writer, extracted, timing], ["/define:CURRENT"]), out, out)
    run(compile_cs(out, "physics.exe", [rules, SRC / "LidarTests.cs"]), out)

    if args.native_abi:
        abi = HERE / "abi"
        stub = out / "ScriptHookV.dll"
        checked(["gcc", "-Wall", "-Wextra", "-Werror", "-O2", "-shared", str(abi / "stub.c"),
                 str(abi / "stub.def"), "-o", str(stub)], out, out / "build-stub.log")
        probe = compile_cs(out, "native-abi.exe", [core, rules, abi / "ProbeCoreAbi.cs"])
        run(probe, out, args.native_abi.resolve(), stub)

    if args.shvdn3:
        shvdn = args.shvdn3.resolve()
        telemetry = ROOT / "rage-adapter/RageBoundaryProbe.cs"
        refs = [f"/reference:{shvdn}", "/reference:System.Windows.Forms.dll", "/warnaserror+"]
        clock = compile_cs(out, "probe-clock.exe", [telemetry, HERE / "ProbeClockCheck.cs"], refs)
        shutil.copyfile(shvdn, out / "ScriptHookVDotNet3.dll")
        run(clock, out)
        compile_cs(out, "RageBoundaryProbe.dll", [telemetry], [*refs, "/target:library"])

    if args.lemon_ui:
        refs = [args.shvdn3.resolve(), args.shvdn2.resolve(), args.lemon_ui.resolve()]
        code = sorted(p for p in SRC.glob("*.cs") if p.name != "LidarTests.cs")
        compile_cs(out, "LidarV-lab.dll", code,
                   ["/target:library", "/reference:System.Drawing.dll", "/reference:System.Windows.Forms.dll",
                    *(f"/reference:{p}" for p in refs)])

    receipt = {"managed_sources": {p.name: sha(p) for p in sorted(SRC.glob("*.cs"))},
               "legacy_control": bool(args.legacy_rules), "native_abi": bool(args.native_abi),
               "telemetry": bool(args.shvdn3), "full_mod_build": bool(args.lemon_ui)}
    (out / "environment.json").write_text(json.dumps(receipt, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
