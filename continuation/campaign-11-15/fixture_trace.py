"""Generate fixed world rays and qualify paired captures from CampaignProbe."""
import argparse
import csv
import json
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path

TET = ((-.12, 0., 0.), (.12, 0., 0.), (0., .22, 0.), (0., .05, .16))
FACES = ((0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3))
MODES = ("sync", "async")
HYPOTHESES = ("bone_bound", "root_rigid", "root_only", "medium_render", "no_fixture")


def xyz(row, fields):
    return tuple(float(row[k]) for k in fields.split())


def add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def scale(a, k):
    return tuple(x*k for x in a)


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]


def transform(p, q, v):
    n = math.hypot(*q)
    if not .99 <= n <= 1.01:
        raise ValueError(f"Unqualified quaternion: {q}")
    u = scale(q[:3], 1/n)
    t = scale(cross(u, v), 2)
    return add(p, add(v, add(scale(t, q[3]/n), cross(u, t))))


def hit(ray, points):
    origin, end = ray
    direction = sub(end, origin)
    length = math.hypot(*direction)
    closest = math.inf
    for i, j, k in FACES:
        a = points[i]
        u, v = sub(points[j], a), sub(points[k], a)
        p = cross(direction, v)
        d = dot(p, u)
        if abs(d) <= length*1e-14:
            continue
        s = sub(origin, a)
        r = cross(s, u)
        x, y, t = dot(s, p)/d, dot(direction, r)/d, dot(v, r)/d
        if x >= 0 and y >= 0 and x+y <= 1 and 0 <= t <= 1:
            closest = min(closest, t*length)
    return closest


def predictions(ray, pose):
    p, q = xyz(pose, "px py pz"), xyz(pose, "qx qy qz qw")
    if not all(map(math.isfinite, p)) or not .99 <= math.hypot(*q) <= 1.01:
        return dict(zip(HYPOTHESES, (None, None, None, None, math.inf)))
    root = hit(ray, [transform(p, q, v) for v in TET])
    rigid = hit(ray, [transform(p, q, add(v, (0., 1., 0.))) for v in TET])
    bone = medium = None
    if pose["bone_valid"] == "1":
        b, q = xyz(pose, "bx by bz"), xyz(pose, "bqx bqy bqz bqw")
        if all(map(math.isfinite, b)) and .99 <= math.hypot(*q) <= 1.01:
            bone = min(root, hit(ray, [transform(b, q, v) for v in TET]))
            medium = min(root, hit(ray, [transform(b, q, add(v, (0., 0., .30))) for v in TET]))
    return dict(zip(HYPOTHESES, (bone, min(root, rigid), root, medium, math.inf)))


def make_plan(path, origin, model="lab_articulated_lod"):
    deck = []
    for name, y, z in (("root", .08, .05), ("child", 1.08, .05), ("lod_marker", 1.08, .35),
                       ("posed_child", 1.40, .05), ("empty", 1.62, .05)):
        a, b = add(origin, (-2, y, z)), add(origin, (2, y, z))
        deck.append((name, *a, *b, 16, 0))
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow((model, "lab_knuckle"))
        writer.writerows(deck)


def load_plan(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        model, bone = next(reader)
        plan = {}
        for key, *row in reader:
            numbers = list(map(float, row[:6]))
            if key in plan or len(row) != 8 or not all(math.isfinite(x) for x in numbers):
                raise ValueError(f"Invalid ray {key}")
            plan[key] = (numbers[:3], numbers[3:])
        if not plan:
            raise ValueError("Empty plan")
        return model, plan


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if None in row or None in row.values():
                raise ValueError(f"Truncated or malformed CSV row in {path}")
            yield row


def write_rows(path, data, fields):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(data)


def classify(folder, tolerance, snapshot_age, result):
    model, plan = load_plan(folder / "plan.csv")
    run = list(rows(folder / "run.csv"))
    if not run or run[0]["event"] != "begin" or int(run[0]["host_hz"]) <= 0:
        raise ValueError("Missing or invalid run start.")
    if any(row["model_hash"] != run[0]["model_hash"] or row["host_hz"] != run[0]["host_hz"] for row in run):
        raise ValueError("Clock or model changed within a capture.")
    hz = int(run[0]["host_hz"])
    poses, by_frame, seen = {}, defaultdict(list), set()
    previous = -1
    for s in rows(folder / "samples.csv"):
        key = int(s["tick"]), s["stage"]
        if key in poses or s["stage"] not in ("pre", "post") or not previous <= int(s["h0"]) <= int(s["h1"]):
            raise ValueError(f"Invalid scene timeline at {key}")
        previous = int(s["h1"])
        poses[key] = s
        if s["frame0"] == s["frame1"]:
            by_frame[int(s["frame0"])].append(s)
        if s["handle"] != "0":
            seen.add((s["handle"], s["generation"]))
    requests = defaultdict(list)
    previous = -1
    for r in rows(folder / "rays.csv"):
        if r["mode"] not in MODES or r["slot"] not in plan or not previous <= int(r["h0"]) <= int(r["h1"]):
            raise ValueError("Invalid ray timeline.")
        previous = int(r["h1"])
        requests[int(r["id"]), r["mode"]].append(r)
    pairs, availability, grouped = defaultdict(dict), Counter(), Counter()
    latency = defaultdict(list)
    for (number, mode), events in sorted(requests.items()):
        issue, *polls = events
        if issue["event"] != "issue" or issue["status"] not in ("issued", "RequestFailed") or any(
                p["event"] != "poll" or (p["slot"], p["ignore"]) != (issue["slot"], issue["ignore"]) for p in polls):
            raise ValueError(f"Invalid issue/poll records {number}/{mode}")
        if (issue["status"] == "RequestFailed" and polls) or any(p["status"] != "NotReady" for p in polls[:-1]):
            raise ValueError(f"Duplicated terminal record {number}/{mode}")
        terminal = polls[-1] if polls else issue
        status = terminal["status"]
        if status in ("issued", "NotReady"):
            status = "unresolved"
        availability[f"{mode}/{status}"] += 1
        pose = poses.get((int(issue["tick"]), "pre"))
        read_pose = poses.get((int(terminal["tick"]), "post"))
        phase = "unqualified"
        fits, unknown = set(), set()
        slot = issue["slot"]
        f0, f1 = int(issue["frame0"]), int(terminal["frame1"])
        camera = observer = ""
        if pose and pose["handle"] != "0":
            target = xyz(pose, "px py pz")
            camera = math.dist(target, xyz(pose, "cx cy cz"))
            observer = math.dist(target, xyz(pose, "ox oy oz"))
        if status == "Ready":
            pairs[number][mode] = terminal
            a, b = plan[slot]
            d, measured = sub(b, a), math.inf
            if terminal["hit"] == "1":
                point = xyz(terminal, "x y z")
                delta = sub(point, a)
                u = dot(delta, d) / dot(d, d)
                on_ray = -.001 <= u <= 1.001 and math.dist(delta, scale(d, u)) <= tolerance
                phase = "fixture_hit" if read_pose and (terminal["entity"], read_pose["generation"]) in seen and (
                    terminal["entity"] == read_pose["handle"] and on_ray) else "unattributed_hit"
                measured = math.hypot(*delta)
            elif terminal["hit"] == "0":
                phase = "miss"
            if 0 <= f1-f0 <= 120 and pose and read_pose and pose["handle"] == read_pose["handle"] != "0" and (
                    pose["generation"] == read_pose["generation"] and phase in ("fixture_hit", "miss")):
                for frame in range(f0-snapshot_age, f1+1):
                    states = [s for s in by_frame[frame] if s["handle"] == pose["handle"] and
                              s["generation"] == pose["generation"] and int(s["h0"]) <= int(terminal["h1"])]
                    if not states:
                        unknown.add(str(frame))
                    for s in states:
                        for label, estimate in predictions((a, b), s).items():
                            if estimate is None:
                                unknown.add(f"{label}:{frame}")
                            elif estimate == measured or abs(estimate-measured) <= tolerance:
                                fits.add(f"{label}:{frame}")
        pending = [p for p in polls if p["status"] == "NotReady"]
        record = {"id": number, "mode": mode, "slot": slot, "terminal": status, "attribution": phase,
                  "issue_frame": f0, "read_frame": f1,
                  "issue_to_last_ms": 1000*(int(terminal["h1"])-int(issue["h0"]))/hz,
                  "last_pending_frame": pending[-1]["frame1"] if pending else "",
                  "match_hypotheses_frames": " ".join(sorted(fits)), "unobserved": " ".join(sorted(unknown)),
                  "camera_m": camera, "observer_m": observer,
                  "model_loaded": pose["archetype"] if pose else "", "model_collision": pose["collision_model"] if pose else "",
                  "area_collision": pose["collision_area"] if pose else "",
                  "lod_setting": pose["lod_setting"] if pose else "",
                  "generation": pose["generation"] if pose else ""}
        peer = requests.get((number, MODES[1] if mode == MODES[0] else MODES[0]))
        if peer and (peer[0]["slot"], peer[0]["ignore"]) != (slot, issue["ignore"]):
            raise ValueError(f"Unmatched pair inputs: {number}")
        record["first_in_pair"] = "" if not peer else int(int(issue["h0"]) <= int(peer[0]["h0"]))
        if status == "Ready":
            latency[mode].append(record["issue_to_last_ms"])
        result.append(record)
        grouped[mode, slot, phase] += 1
    for number, matches in pairs.items():
        if set(matches) == set(MODES):
            s, a = (matches[m] for m in MODES)
            same = (s["hit"], s["entity"], s["material"], s["slot"]) == (a["hit"], a["entity"], a["material"], a["slot"])
            if same and s["hit"] == "1":
                same = math.dist(xyz(s, "x y z"), xyz(a, "x y z")) <= tolerance
            availability["paired_ready_agreement" if same else "paired_ready_disagreement"] += 1
    intervals = {}
    for mode, values in latency.items():
        ordered = sorted(values)
        intervals[mode] = {"n": len(ordered), "p50": statistics.median(ordered),
                           "p95": ordered[math.ceil(.95*len(ordered))-1],
                           "p99": ordered[math.ceil(.99*len(ordered))-1]}
    return {"model": model, "run_status": [r["event"] for r in run], "issue_to_ready_host_ms": intervals,
            "availability": dict(availability), "seen_generations": len(seen),
            "by_mode_ray_attribution": {"/".join(key): value for key, value in grouped.items()},
            "operator_marks": sum(row["event"] == "marker" for row in rows(folder / "events.csv"))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    plan = sub.add_parser("plan")
    plan.add_argument("output", type=Path)
    plan.add_argument("x", type=float)
    plan.add_argument("y", type=float)
    plan.add_argument("z", type=float)
    plan.add_argument("--model", default="lab_articulated_lod")
    audit = sub.add_parser("trace")
    audit.add_argument("capture", type=Path)
    audit.add_argument("output", type=Path)
    audit.add_argument("--tolerance", type=float, required=True, help="Prequalified spatial tolerance in metres.")
    audit.add_argument("--snapshot-age", type=int, default=3, help="Sampled-frame lookback hypothesis.")
    args = parser.parse_args()
    if args.action == "plan":
        make_plan(args.output, (args.x, args.y, args.z), args.model)
    else:
        if not (math.isfinite(args.tolerance) and args.tolerance > 0 and 0 <= args.snapshot_age <= 120):
            parser.error("Use a positive finite tolerance and a lookback between 0 and 120.")
        observations = []
        summary = classify(args.capture, args.tolerance, args.snapshot_age, observations)
        args.output.mkdir()
        if observations:
            write_rows(args.output / "shots.csv", observations, observations[0])
        summary.update(tolerance_m=args.tolerance, snapshot_age_sampled_frames=args.snapshot_age)
        (args.output / "trace.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")
        print(json.dumps(summary, ensure_ascii=False))


if __name__ == "__main__":
    main()
