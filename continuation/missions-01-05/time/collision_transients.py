"""Pure single-excursion solver and oracle from Mission 03."""

from collections import Counter
from itertools import combinations_with_replacement, groupby, product


def admissible(horizon, windows):
    """Return whether all-A fits, then inclusive ranges of returns by start."""
    if type(horizon) is not int or horizon < 0:
        raise ValueError("invalid horizon")
    all_a = True
    last_start, first_return = horizon, 1
    a_windows = []
    for state, issue, completion in windows:
        if (state not in (0, 1) or type(issue) is not int or type(completion) is not int
                or not 0 <= issue <= completion <= horizon):
            raise ValueError("invalid state or closed window")
        if state == 1:
            all_a = False
            last_start = min(last_start, completion)
            first_return = max(first_return, issue + 1)
        else:
            a_windows.append((issue, completion))

    rows = []
    for start in range(last_start + 1):
        earliest = max(start + 1, first_return)
        latest = min((end for issue, end in a_windows if issue >= start), default=horizon + 1)
        if earliest <= latest:
            rows.append((start, earliest, latest))
    return all_a, rows


def expand(solution):
    all_a, rows = solution
    paths = {None} if all_a else set()
    paths.update((start, finish) for start, lo, hi in rows for finish in range(lo, hi + 1))
    return paths


def path_kind(path, horizon):
    if path is None:
        return "A"
    start, finish = path
    if start == 0:
        return "B" if finish == horizon + 1 else "B-A"
    return "A-B" if finish == horizon + 1 else "A-B-A"


def oracle(horizon, windows):
    """Enumerate binary words and evaluate each candidate frame directly."""
    fits = set()
    for word in product((0, 1), repeat=horizon + 1):
        b_runs = [tuple(run) for state, run in groupby(range(len(word)), key=word.__getitem__) if state]
        if len(b_runs) <= 1 and all(state in word[issue:completion + 1] for state, issue, completion in windows):
            fits.add((b_runs[0][0], b_runs[0][-1] + 1) if b_runs else None)
    return fits


def check_oracle():
    checks = Counter()
    for horizon in range(4):
        observations = [(state, i, j) for state in (0, 1) for i in range(horizon + 1)
                        for j in range(i, horizon + 1)]
        for size in range(4):
            for record in combinations_with_replacement(observations, size):
                assert expand(admissible(horizon, record)) == oracle(horizon, record), (horizon, record)
                checks[horizon] += 1
    return checks
