import argparse
import csv
import json
from collections import Counter
from pathlib import Path


def frame_delta(earliest, latest):
    distance = (latest - earliest) & 0xFFFFFFFF
    if distance >= 1 << 31:
        raise ValueError(f"Native frame reset or ambiguous order: {earliest}, {latest}")
    return distance


def qualify(rows):
    results = []
    counts = Counter()
    terminal = set()
    for row in rows:
        status = row["status"]
        counts[status] += 1
        key = int(row["pair"]), int(row["options"])
        if key in terminal:
            raise ValueError(f"Multiple terminal observations for {key}")
        if status != "PendingAtLimit":
            terminal.add(key)
        if status != "Ready":
            continue
        names = ("issue_before", "issue_after", "read_before", "read_after")
        host = [int(row[f"{name}_host"]) for name in names]
        if sorted(host) != host or int(row["host_hz"]) <= 0:
            raise ValueError(f"Inconsistent host stamps for {key}")
        frames = [int(row[f"{name}_frame"]) for name in names]
        counters = [frame_delta(frames[0], frame) for frame in frames]
        if sorted(counters) != counters:
            raise ValueError(f"Inconsistent native frame stamps for {key}")
        pending = row["last_pending_frame"]
        pending_delta = None if pending == "" else frame_delta(frames[0], int(pending))
        if pending_delta is not None:
            pending_host = int(row["last_pending_host"])
            if not (counters[1] <= pending_delta <= counters[2] and host[1] <= pending_host <= host[2]):
                raise ValueError(f"Inconsistent pending observation for {key}")
        results.append({"pair": key[0], "options": key[1],
                        "earliest_issue_frame_u32": frames[0] & 0xFFFFFFFF,
                        "ready_by_frame_u32": frames[3] & 0xFFFFFFFF,
                        "request_window_delta": [0, counters[3]],
                        "last_observed_pending_delta": pending_delta,
                        "host_elapsed_ticks": host[3] - host[0],
                        "host_hz": int(row["host_hz"]), "hit": int(row["hit"])})
    return {"statuses": counts, "ready_request_windows": results,
            "interpretation": "Pending bounds response availability, not collision-state sampling."}


def self_test():
    cases, exclusions = 0, 0
    # Allow execution and publication to occur on separate frames. A pending
    # poll strictly precedes publication, but may follow execution.
    for issue in range(7):
        for execution in range(issue, 7):
            for publication in range(execution, 7):
                for last_pending in range(issue, publication):
                    for ready in range(publication, 7):
                        cases += 1
                        assert issue <= execution <= ready
                        exclusions += int(execution < last_pending)
    assert cases > 0 and exclusions > 0
    row = {"pair":"1", "options":"0", "status":"Ready", "host_hz":"1000", "hit":"0",
           "last_pending_frame":"-2147483648", "last_pending_host":"25"}
    for name, frame, host in zip(("issue_before", "issue_after", "read_before", "read_after"),
                                 (2147483647,2147483647,-2147483647,-2147483647), (10,15,30,35)):
        row[f"{name}_frame"], row[f"{name}_host"] = str(frame), str(host)
    result, = qualify([row])["ready_request_windows"]
    assert result["request_window_delta"] == [0,2] and result["last_observed_pending_delta"] == 1
    try:
        qualify([row | {"read_after_host": "20"}])
    except ValueError:
        pass
    else:
        raise AssertionError("Reversed host clock accepted")
    assert not qualify([row | {"status":"UnresolvedAtDrainLimit"}])["ready_request_windows"]
    return {"model_cases": cases, "true_executions_excluded_if_pending_used_as_lower_bound": exclusions,
            "example_frames": {"issue":0, "execution":0, "last_pending":2, "publication":3, "ready":3},
            "frame_wrap_and_invalid_trace_controls": "pass"}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Qualify request windows from the revised RAGE telemetry.")
    parser.add_argument("output", type=Path)
    parser.add_argument("--capture", type=Path)
    args = parser.parse_args()
    report = {"controls": self_test()}
    if args.capture:
        with args.capture.open(encoding="utf-8-sig", newline="") as stream:
            report["observations"] = qualify(csv.DictReader(stream))
    with args.output.open("x", encoding="utf-8") as file:
        json.dump(report, file, indent=2)
        file.write("\n")
    print(report["controls"])
