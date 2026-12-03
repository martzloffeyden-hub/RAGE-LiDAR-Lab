"""Replay a delayed result stream and independently perturb an original fixture."""
import json
import re
import sys
from itertools import product
from pathlib import Path

from fixture_trace import classify, load_plan, make_plan, predictions, write_rows

HERE = Path(__file__).resolve().parent


def headers(name):
    source = (HERE / "CampaignProbe.cs").read_text(encoding="utf-8")
    match, = re.findall(r'Open\(folder, "' + re.escape(name) + r'", "([^"]+)"\)', source)
    return match.split(",")


def save(folder, name, data):
    columns = headers(name)
    write_rows(folder / name, [dict(zip(columns, row, strict=True)) for row in data], columns)


def stamps(f0, h0, f1, h1):
    return (f0, f0*16, h0, f1, f1*16, h1)


def synthetic(folder, moving, unhealthy=False, missing_bone=False):
    folder.mkdir()
    make_plan(folder / "plan.csv", (0, 0, 0))
    sample = []
    for frame in range(4, 12):
        x = frame*.1 if moving else .7
        for stage, delta in (("pre", 1), ("post", 90)):
            h = frame*100+delta
            sample.append((frame, stage, *stamps(frame, h, frame, h+1), 18, 1, 1, 1, 1, 40, 0,
                           x, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                           1, x, 1, 0, 0, 0, 0, int(not (missing_bone and frame == 6)), 0, 4, 1, 0, 1, 0))
    save(folder, "samples.csv", sample)
    save(folder, "run.csv", [("begin", 10000, 98, 0, 0),
                             ("pending_at_drain_limit" if unhealthy else "complete", 10000, 98, 11, int(unhealthy))])

    def emit(idx, mode, kind, frame, part, code, x=None):
        h = frame*100+part
        return (idx, "root", mode, kind, frame, *stamps(frame, h, frame, h+1), 55, code,
                int(x is not None), 18 if x is not None else 0, 4 if x is not None else 0,
                *(("",)*6 if x is None else (x, .08, .05, -1, 0, 0)))

    # For y=.08 and z=.05, the inbound face is x=−(.12−(.12/.22)*y
    # −(.12−(.12/.22)*.05)/.16*z), independent of the ray tracer above.
    entrance = -(.12-.12/.22*.08-(.12-.12/.22*.05)/.16*.05)
    s = emit(0, "sync", "poll", 7, 22, "Ready", .7+entrance)
    a = emit(0, "async", "poll", 10, 10, "Ready", (.6 if moving else .7)+entrance)
    data = [emit(0, "sync", "issue", 7, 20, "issued"), s,
            emit(0, "async", "issue", 7, 24, "issued"), emit(0, "async", "poll", 8, 10, "NotReady"),
            emit(0, "async", "poll", 9, 10, "NotReady"), a]
    if unhealthy:
        data += [emit(1, "sync", "issue", 10, 22, "RequestFailed"),
                 emit(1, "async", "issue", 10, 23, "issued"), emit(1, "async", "poll", 11, 10, "NotReady")]
    save(folder, "rays.csv", data)
    save(folder, "events.csv", [("marker", 8, *stamps(8, 50, 8, 50), 0, 1, "", "", "", "", "", "")])
    return folder


def matrix(plan, result):
    expected = {
        "root":         (1, 1, 1, 1, 0),
        "child":        (1, 1, 0, 0, 0),
        "lod_marker":   (0, 0, 0, 1, 0),
        "posed_child":  (0, 0, 0, 0, 0),
        "empty":        (0, 0, 0, 0, 0),
    }
    for x, y, z, child_y in product((-.008, 0., .008), repeat=4):
        for name, ray in plan.items():
            shift = .32 if child_y else 0.
            p = dict(zip("px py pz qx qy qz qw bx by bz bqx bqy bqz bqw bone_valid".split(),
                         (x, y, z, 0, 0, 0, 1, x, y+1.+shift, z, 0, 0, 0, 1, "1")))
            actual = tuple(int(v != float("inf")) for v in predictions(ray, p).values())
            target = expected[name]
            if shift and name in ("child", "lod_marker", "posed_child"):
                target = {"child": (0,1,0,0,0), "lod_marker": (0,0,0,0,0), "posed_child": (1,0,0,0,0)}[name]
            assert actual == target, (p, name, actual, target)
            result.append({"x": x, "y": y, "z": z, "child_shift_y": shift, "ray": name,
                           "bone": actual[0], "rigid": actual[1], "root": actual[2],
                           "medium": actual[3], "no_fixture": actual[4]})


def main(output):
    output.mkdir()
    report = {}
    for label, moving, unhealthy, missing_bone in (("moving", True, False, False), ("static", False, False, False),
                                                    ("partial", True, True, False), ("bone_unreadable", True, False, True)):
        folder = synthetic(output / label, moving, unhealthy, missing_bone)
        shots = []
        report[label] = classify(folder, .001, 3, shots)
        write_rows(folder / "qualified.csv", shots, shots[0])
        a = next(row for row in shots if row["mode"] == "async" and row["id"] == 0)
        frames = {int(tag.split(":")[1]) for tag in a["match_hypotheses_frames"].split()
                  if tag.startswith("bone_bound:")}
        expected = set() if missing_bone else {6} if moving else set(range(4, 11))
        assert frames == expected, (label, a, frames)
        if missing_bone:
            assert "bone_bound:6" in a["unobserved"].split()
            assert "root_only:6" in a["match_hypotheses_frames"].split()
        assert a["last_pending_frame"] == "9"
        assert report[label]["availability"]["paired_ready_disagreement" if moving else "paired_ready_agreement"] == 1
        if unhealthy:
            assert report[label]["availability"]["sync/RequestFailed"] == report[label]["availability"]["async/unresolved"] == 1
        report[label]["compatible_snapshot_frames"] = sorted(frames)
    fixture = []
    matrix(load_plan(output / "static/plan.csv")[1], fixture)
    write_rows(output / "fixtures.csv", fixture, fixture[0])
    report["jittered_ray_observations"] = len(fixture)
    report["geometry_hypotheses_per_ray"] = 5
    (output / "qualification.json").write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    print("Moving snapshot frame 6, static witness aliases 7 frames, invalid and unresolved retained.")
    print(f"{len(fixture)} jittered observations compared against five geometry hypotheses.")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
