import argparse
import json
import sys
from pathlib import Path


HERE = Path(__file__).resolve().parent
CONT = HERE.parent
SYMMETRY = CONT / "mission-09"
BUILD = CONT.parent / "build"
DLL_DIR = BUILD / "mission-08/build"
sys.path.insert(0, str(SYMMETRY))
import exact_projection as exact
import run as audit
import contacts
import layers
import rigid


def main():
    parser = argparse.ArgumentParser(description="Exact contact, rigid geometry and optical-layer controls.")
    parser.add_argument("output", type=Path)
    parser.add_argument("--root", type=Path, default=audit.ROOT)
    parser.add_argument("--symmetric", type=Path, default=BUILD / "mission-09")
    parser.add_argument("--predicate", type=Path, default=BUILD / "mission-09/symmetric.dll")
    parser.add_argument("--kernels", type=Path, default=DLL_DIR)
    parser.add_argument("--controls-only", action="store_true")
    args = parser.parse_args()
    path = args.output.resolve()
    path.mkdir()
    checks = {"contact_queries": contacts.self_test(exact), "rigid": rigid.self_test()}
    print("synthetic contacts and identity", checks, flush=True)
    native = layers.run(path, args.kernels, exact, audit.sha)
    audit.write(path / "layers.json", native)
    print("native layer observations", native["observations"], flush=True)
    summary = {"controls": checks, "layer_observations": native["observations"],
               "sources": {p.name: audit.sha(p) for p in sorted(HERE.glob("*.py"))},
               "exact_oracle_sha256": audit.sha(SYMMETRY / "exact_projection.py")}
    if not args.controls_only:
        previous = audit.TRIAGE
        m09 = json.loads((args.symmetric / "summary.json").read_bytes())
        assert m09["binary_sha256"] == audit.sha(args.predicate)
        assert m09["index_sha256"] == audit.sha(audit.INDEX)
        assert m09["native_sha256"] == audit.sha(SYMMETRY / "symmetric.cpp")
        inventory = list(audit.inventory(args.root))
        predicate = audit.Predicate(args.predicate)
        findings = contacts.analyze(path, previous, args.symmetric, predicate, args.root, inventory, audit, exact)
        audit.write(path / "contacts.json", findings)
        print("confirmed contact records", findings["records"], flush=True)
        identities = rigid.corpus(inventory, args.root, audit.parse_obj)
        audit.write(path / "identities.json", identities)
        summary.update({"contact_records": findings["records"], "geometry_groups": identities["groups"],
                        "geometry_certificates": identities["certificates"],
                        "symmetric_summary_sha256": audit.sha(args.symmetric / "summary.json"),
                        "legacy_triage_sha256": audit.sha(previous / "aggregate.json"),
                        "index_sha256": audit.sha(audit.INDEX)})
        print("rigid geometry groups", identities["groups"], flush=True)
    audit.write(path / "summary.json", summary)


if __name__ == "__main__":
    main()
