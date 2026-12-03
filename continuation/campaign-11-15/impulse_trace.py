"""Fit the existing wrench model to matched CampaignProbe pulse and sham runs."""
import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

from fixture_trace import dot, rows, scale, sub, xyz

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hybrid/rage"))
from calibrate_wrench import calibrate


def extract(folder, lag):
    log = list(rows(folder / "run.csv"))
    if len(log) != 2 or [r["event"] for r in log] != ["begin", "complete"]:
        raise ValueError(f"{folder}: expected a complete run.")
    event, = (r for r in rows(folder / "events.csv") if r["event"] != "marker")
    if event["event"] not in ("native_call", "sham"):
        raise ValueError(f"{folder}: pulse was ineligible.")
    issue = int(event["tick"])
    sample = {}
    for row in rows(folder / "samples.csv"):
        tick = int(row["tick"])
        if issue <= tick <= issue+lag:
            if (tick, row["stage"]) in sample:
                raise ValueError(f"{folder}: duplicate scene sample.")
            if row["collided"] != "0" or row["archetype"] != "1" or row["collision_model"] != "1" or (
                    row["handle"], row["generation"]) != (event["handle"], event["generation"]):
                raise ValueError(f"{folder}: collision, streaming loss or lease changed at tick {tick}.")
            sample[tick, row["stage"]] = row
    expected = {(tick, stage) for tick in range(issue, issue+lag+1) for stage in ("pre", "post")}
    if set(sample) != expected:
        raise ValueError(f"{folder}: missing scene samples in the pulse window.")
    first, after = sample[issue, "pre"], sample[issue+lag, "post"]
    a, b = int(event["h0"]), int(event["h1"])
    clock = int(log[0]["host_hz"])
    if not int(first["h0"]) <= int(first["h1"]) <= a <= b <= int(after["h0"]) <= int(after["h1"]) or clock <= 0:
        raise ValueError(f"{folder}: pulse and response samples have an invalid clock order.")
    poses = [xyz(s, "qx qy qz qw") for s in sample.values()]
    q = xyz(first, "qx qy qz qw")
    norm = math.hypot(*q)
    if not .99 < norm < 1.01:
        raise ValueError(f"{folder}: invalid initial attitude.")
    q = scale(q, 1/norm)
    if any(not .99 < math.hypot(*p) < 1.01 or abs(dot(q, p)/math.hypot(*p)) < .99995 for p in poses):
        raise ValueError(f"{folder}: attitude moved outside the constant-frame model.")
    force, offset = xyz(event, "jx jy jz"), xyz(event, "rx ry rz")
    p = xyz(first, "px py pz")
    dv = sub(xyz(after, "vx vy vz"), xyz(first, "vx vy vz"))
    dw = sub(xyz(after, "wx wy wz"), xyz(first, "wx wy wz"))
    if not all(map(math.isfinite, (*force, *offset, *p, *dv, *dw))) or (
            (event["event"] == "sham") != (math.hypot(*force) == 0)):
        raise ValueError(f"{folder}: invalid pulse vector or response.")
    return {"event": event["event"], "force": force, "offset": offset, "dv": dv, "dw": dw, "q": q, "p": p,
            "model_hash": log[0]["model_hash"], "read_after_call_ms": 1000*(int(after["h1"])-b)/clock,
            "game_frames": (int(after["frame1"])-int(event["frame1"])) & 0xFFFFFFFF}


def qualify(manifest, lag, match_position):
    groups = defaultdict(dict)
    reference = None
    ledger = []
    for row in rows(manifest):
        role = row["role"]
        group = groups[row["group"]]
        if role in group or role not in ("plus", "minus", "sham", "held"):
            raise ValueError(f"Duplicated or invalid trial role: {row}")
        folder = manifest.parent / row["directory"]
        data = extract(folder, lag)
        if (role == "sham") != (data["event"] == "sham"):
            raise ValueError(f"{folder}: declared role conflicts with the capture.")
        if reference is None:
            reference = data
        if (data["model_hash"] != reference["model_hash"] or
                math.dist(data["p"], reference["p"]) > match_position or abs(dot(data["q"], reference["q"])) < .99995):
            raise ValueError(f"{folder}: unmatched model or initial pose.")
        group[role] = data
        ledger.append(dict(group=row["group"], role=role, **data))
    pairs, holdout = [], []
    for label, group in groups.items():
        if set(group) not in ({"plus", "minus", "sham"}, {"held", "sham"}):
            raise ValueError(f"Group {label}: expected plus/minus/sham or held/sham.")
        sham = group["sham"]

        def corrected(row):
            drift = abs(row["read_after_call_ms"]-sham["read_after_call_ms"])
            if row["game_frames"] != sham["game_frames"] or drift > 4:
                raise ValueError(f"Group {label}: response and sham clocks do not match.")
            return {k: sub(row[k], sham[k]) for k in ("dv", "dw")}

        if "held" in group:
            held = group["held"]
            holdout.append(dict(corrected(held), force=held["force"], offset=held["offset"]))
        else:
            plus, minus = group["plus"], group["minus"]
            if plus["force"] != minus["force"] or plus["offset"] != scale(minus["offset"], -1):
                raise ValueError(f"Group {label}: expected the same force at opposite offsets.")
            pairs.append({"force": plus["force"], "arm": plus["offset"],
                          "positive": corrected(plus), "negative": corrected(minus)})
    return {"pairs": pairs, "holdout": holdout}, ledger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, help="CSV columns group,role,directory")
    parser.add_argument("output", type=Path)
    parser.add_argument("--lag", type=int, required=True, help="Prespecified observation delay in script ticks")
    parser.add_argument("--position-tolerance", type=float, required=True, help="Maximum initial pose mismatch in metres")
    parser.add_argument("--mass", type=float, help="Independently measured effective mass in kilograms")
    args = parser.parse_args()
    if not 0 <= args.lag <= 30 or not 0 < args.position_tolerance <= 1:
        parser.error("Use a delay from 0 to 30 ticks and a positive position tolerance up to 1 m.")
    data, ledger = qualify(args.manifest, args.lag, args.position_tolerance)
    if args.mass is not None:
        data["known_effective_mass_kg"] = args.mass
    fit = calibrate(data)
    result = {"lag_script_ticks": args.lag, "position_tolerance_m": args.position_tolerance,
              "observations": ledger, "fitter_input": data, "fit": fit}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(fit, allow_nan=False))


if __name__ == "__main__":
    main()
