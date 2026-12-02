"""Worst-case frame-window guarantees under the single contiguous B model."""

import json
import sys
from itertools import combinations
from pathlib import Path

from collision_transients import admissible, expand, path_kind


def guarantees(windows, start, end):
    proven = (
        any(c < start for _, c in windows)
        and any(start <= i and c < end for i, c in windows)
        and any(end <= i for i, _ in windows)
    )
    point_frames = {i for i, c in windows if i == c}
    exact = {start-1, start, end-1, end} <= point_frames
    return proven, exact


def minimum_schedule(horizon, delay, first_start, last_return, duration):
    """Include two guard windows and hit every eligible interval of issue frames."""
    assert 0 <= delay < first_start < last_return <= horizon-delay
    assert 1 <= duration <= last_return-first_start
    if duration <= delay:
        return None
    width = duration-delay
    first_issue = first_start+width-1
    last_start = last_return-duration
    inside = list(range(first_issue, last_start+width, width))
    return [0, *inside, horizon-delay]


def check_guarantees():
    checked = 0
    for horizon in range(2, 6):
        windows = [(i, c) for i in range(horizon+1) for c in range(i, horizon+1)]
        for count in range(5):
            for selection in combinations(windows, count):
                for start, end in combinations(range(1, horizon+1), 2):
                    states = [{start <= j < end for j in range(i, c+1)} for i, c in selection]
                    forced = [(next(iter(opts)), i, c) for opts, (i, c) in zip(states, selection) if len(opts)==1]
                    # A flexible window can always match a state seen by any competing path in that window.
                    paths = expand(admissible(horizon, forced))
                    oracle = (all(path_kind(p, horizon)=="A-B-A" for p in paths), paths=={(start, end)})
                    assert (start, end) in paths and guarantees(selection, start, end)==oracle
                    checked+=1
    return checked


def eligible(first, last, duration):
    return [(s,r) for s,r in combinations(range(first,last+1),2) if r-s>=duration]


def check_minimum():
    checked = 0
    for horizon in range(3, 10):
        for delay in range((horizon-2)//2+1):
            first, last = delay+1, horizon-delay
            for duration in range(1, last-first+1):
                proposed = minimum_schedule(horizon, delay, first, last, duration)
                pairs = eligible(first,last,duration)
                schedules = (issues for size in range(horizon-delay+2)
                             for issues in combinations(range(horizon-delay+1),size))
                optimum = next((issues for issues in schedules
                                if all(guarantees([(i,i+delay) for i in issues],s,r)[0]
                                       for s,r in pairs)), None)
                assert (proposed is None)==(optimum is None)
                if proposed is not None:
                    windows = [(i,i+delay) for i in proposed]
                    assert len(proposed)==len(optimum) and all(guarantees(windows,s,r)[0] for s,r in pairs)
                checked+=1
    return checked


def experiment():
    horizon, first, last, budget = 24, 5, 21, 6
    rows = []
    for delay in (0, 1, 3):
        for duration in range(1, last-first+1):
            issues = minimum_schedule(horizon, delay, first, last, duration)
            if issues and len(issues)<=budget:
                pairs = eligible(first,last,duration)
                windows = [(i,i+delay) for i in issues]
                assert all(guarantees(windows,s,r)[0] for s,r in pairs)
                rows.append(dict(delay=delay, duration=duration, windows=windows, pairs=len(pairs),
                                 exact_pairs=sum(guarantees(windows,s,r)[1] for s,r in pairs)))
                break
    return dict(horizon=horizon, first_start=first, last_return=last, max_batches=budget, choices=rows)


if __name__ == "__main__":
    if len(sys.argv)!=2 or not __debug__:
        raise SystemExit("usage: python -B probe_schedule.py NEW_JSON_FILE (assertions enabled)")
    result = dict(guarantee_checks=check_guarantees(), schedule_minimum_checks=check_minimum(), **experiment())
    with Path(sys.argv[1]).open("x", encoding="utf-8", newline="\n") as out:
        json.dump(result,out,indent=2)
        out.write("\n")
    print(json.dumps(result))
