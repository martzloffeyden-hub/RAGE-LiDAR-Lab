"""Count compatible binary collision histories by number of transitions."""

import json
import math
import sys
from collections import Counter
from itertools import combinations_with_replacement, product
from pathlib import Path

FIXTURES = Path(__file__).with_name('fixtures.json')


def solve(horizon, windows):
    """Count frame words and recover one witness with the fewest transitions."""
    if type(horizon) is not int or horizon < 0:
        raise ValueError("invalid horizon")
    stop = horizon + 1
    caps = [[stop] * stop for _ in range(2)]
    for state, issue, completion in windows:
        if (type(state) is not int or state not in (0, 1) or type(issue) is not int
                or type(completion) is not int or not 0 <= issue <= completion <= horizon):
            raise ValueError("invalid state or closed window")
        target = caps[1 - state]
        target[issue] = min(target[issue], completion)
    for cap in caps:
        for start in range(horizon - 1, -1, -1):
            cap[start] = min(cap[start], cap[start + 1])

    previous = [[1] + [0] * stop for _ in range(2)]
    pending_witness = []
    distribution, witness = [], None
    for transitions in range(stop):
        current = []
        for state, cap in enumerate(caps):
            differences = [0] * (stop + 2)
            for start, (weight, limit) in enumerate(zip(previous[1 - state], cap)):
                if weight and start < limit:
                    differences[start + 1] += weight
                    differences[limit + 1] -= weight
            counts, running = [0], 0
            for end in range(1, stop + 1):
                running += differences[end]
                counts.append(running)
            current.append(counts)

        total = current[0][stop] + current[1][stop]
        distribution.append(total)
        if witness is None and total:
            state = 0 if current[0][stop] else 1
            end, reversed_runs = stop, []
            for layer in reversed(pending_witness):
                start = next(start for start in range(end)
                             if layer[1 - state][start] and end <= caps[state][start])
                reversed_runs.append((state, start, end))
                state, end = 1 - state, start
            witness = [(state, 0, end), *reversed(reversed_runs)]
            pending_witness.clear()
        elif witness is None:
            pending_witness.append(tuple(bytes(value > 0 for value in counts) for counts in current))
        previous = current

    return {"counts_by_transitions": distribution, "total": sum(distribution),
            "minimum": len(witness) - 1 if witness is not None else None, "witness_runs": witness}


def compatible(word, windows):
    return all(state in word[issue:completion + 1] for state, issue, completion in windows)


def oracle(horizon, windows):
    counts = Counter(sum(a != b for a, b in zip(word, word[1:]))
                     for word in product((0, 1), repeat=horizon + 1) if compatible(word, windows))
    return [counts[transitions] for transitions in range(horizon + 1)]


def verify(horizon, windows, answer):
    expected = oracle(horizon, windows)
    assert answer["counts_by_transitions"] == expected, (horizon, windows, answer, expected)
    assert answer["total"] == sum(expected)
    assert answer["minimum"] == next((i for i, count in enumerate(expected) if count), None)
    runs = answer["witness_runs"]
    if runs is None:
        assert not sum(expected)
    else:
        assert len(runs) == answer["minimum"] + 1 and runs[0][1] == 0 and runs[-1][2] == horizon + 1
        assert all(state in (0, 1) and start < end for state, start, end in runs)
        assert all(x != y and end == start for (x, _, end), (y, start, _) in zip(runs, runs[1:]))
        assert compatible(tuple(state for state, start, end in runs for _ in range(start, end)), windows)


def check_oracle():
    checks = Counter()
    for horizon in range(5):
        observations = [(state, issue, end) for state in (0, 1) for issue in range(horizon + 1)
                        for end in range(issue, horizon + 1)]
        for size in range(4):
            for record in combinations_with_replacement(observations, size):
                verify(horizon, record, solve(horizon, record))
                checks[horizon] += 1

    horizon = 128
    exact = solve(horizon, [])
    assert exact["counts_by_transitions"] == [2 * math.comb(horizon, k) for k in range(horizon + 1)]
    alternating = solve(horizon, [(i % 2, i, i) for i in range(horizon + 1)])
    assert alternating["counts_by_transitions"] == [0] * horizon + [1]
    assert alternating["witness_runs"] == [(i % 2, i, i + 1) for i in range(horizon + 1)]
    return {"oracle_checks_by_horizon": checks, "oracle_checks": sum(checks.values()),
            "open_horizon_128": exact, "alternating_horizon_128": alternating}


def main(output):
    checked = check_oracle()
    fixture = json.loads(FIXTURES.read_text(encoding="utf-8"))
    horizon = fixture["horizon"]
    for case in fixture["cases"].values():
        windows = [(row["state"], row["issue"], row["completion"]) for row in case["qualified_observations"]]
        for field, hard in (
            ("free_edges", []),
            ("assuming_A_at_both_horizon_edges", [(0, 0, 0), (0, horizon, horizon)]),
        ):
            actual = solve(horizon, windows + hard)
            assert json.loads(json.dumps(actual)) == case[field], (field, actual, case[field])
    output.mkdir(parents=True, exist_ok=False)
    (output / "oracle.json").write_text(json.dumps(checked, separators=(",", ":")) + "\n", encoding="utf-8")
    print(f'{checked["oracle_checks"]} oracle cases and {len(fixture["cases"])} qualified journals passed')


if __name__ == "__main__":
    if len(sys.argv) != 2 or not __debug__:
        raise SystemExit("usage: python collision_runs.py NEW_OUTPUT_DIRECTORY (without -O)")
    main(Path(sys.argv[1]))
