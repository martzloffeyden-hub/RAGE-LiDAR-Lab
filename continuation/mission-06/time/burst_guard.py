"""Exhaustive offline oracle for one contiguous burst of corrupt issue frames."""

import argparse
from itertools import combinations, product
import json
from pathlib import Path


def masks(issues, horizon, width):
    """Include the empty burst and every placement, with overlap allowed."""
    return {0, *(
        sum(1 << j for j, i in enumerate(issues) if start <= i < start + width)
        for start in range(horizon - width + 2)
    )}


def possibilities(calendar, issues, delay, left, right):
    horizon = len(calendar) - 1
    return tuple(
        (1 if "A" in window else 0) | (2 if "B" in window else 0)
        for i in issues
        for window in (calendar[max(0, i - left):min(horizon, i + delay + right) + 1],)
    )


def alternatives(horizon):
    for first, last in ("AB", "BA"):
        for split in range(horizon + 1):
            yield first * split + last * (horizon + 1 - split)


def possible_mismatch(actual, alternate):
    return sum(1 << i for i, (a, b) in enumerate(zip(actual, alternate)) if not a & b)


def frames(mask, issues):
    return [frame for j, frame in enumerate(issues) if mask & (1 << j)]


def ambiguous(calendar, issues, delay, left, right, corruptions):
    actual = possibilities(calendar, issues, delay, left, right)
    for other in alternatives(len(calendar) - 1):
        against = possibilities(other, issues, delay, left, right)
        mismatch = possible_mismatch(actual, against)
        for true_error, fit_error in product(corruptions, repeat=2):
            if mismatch & ~(true_error | fit_error):
                continue
            journal = tuple(
                (b if true_error & (1 << i) else a) if not a & b else a & b
                for i, (a, b) in enumerate(zip(actual, against))
            )
            a_violations = possible_mismatch(actual, journal)
            b_violations = possible_mismatch(against, journal)
            assert not a_violations & ~true_error and not b_violations & ~fit_error
            return dict(
                alternate=other, journal="".join("A" if item & 1 else "B" for item in journal),
                unavoidable_mismatch_issues=frames(mismatch, issues),
                actual_corrupt_issues=frames(a_violations, issues),
                explanation_corrupt_issues=frames(b_violations, issues),
                actual_allowed_issues=frames(true_error, issues),
                explanation_allowed_issues=frames(fit_error, issues),
            )
    return None


def block_condition(calendar, issues, delay, left, right, corruptions):
    horizon = len(calendar) - 1
    bounds = [0, *(i for i in range(1, horizon + 1) if calendar[i - 1] != calendar[i]), horizon + 1]
    return all(
        not any(not (block & ~(x | y)) for x, y in product(corruptions, repeat=2))
        for start, end in zip(bounds, bounds[1:])
        for block in (sum(1 << j for j, i in enumerate(issues)
                          if max(0, i - left) >= start and min(horizon, i + delay + right) < end),)
    )


def literal_observable(possible, corruptions):
    """Enumerate literal emitted signs without using the mismatch test."""
    observed = set()
    for bad in corruptions:
        allowed = [tuple(ch for bit, ch in enumerate("AB") if mask & (1 << bit)
                         or bad & (1 << i)) for i, mask in enumerate(possible)]
        observed.update(product(*allowed))
    return observed


def check_small():
    cases = 0
    for horizon in range(2, 6):
        for split1, split2 in combinations(range(1, horizon + 1), 2):
            calendar = "A" * split1 + "B" * (split2 - split1) + "A" * (horizon + 1 - split2)
            for delay in range(2):
                legal = list(range(horizon - delay + 1))
                for left, right, width in product(range(2), range(2), (1, 2)):
                    for selection in range(1 << len(legal)):
                        issues = tuple(i for i in legal if selection & (1 << i))
                        corruptions = sorted(masks(issues, horizon, width))
                        true_words = literal_observable(
                            possibilities(calendar, issues, delay, left, right), corruptions)
                        direct = any(
                            not true_words.isdisjoint(literal_observable(
                                possibilities(other, issues, delay, left, right), corruptions))
                            for other in alternatives(horizon)
                        )
                        witness = ambiguous(calendar, issues, delay, left, right, corruptions)
                        assert direct == (witness is not None)
                        assert direct != block_condition(calendar, issues, delay, left, right, corruptions)
                        if witness:
                            assert tuple(witness["journal"]) in true_words
                            assert tuple(witness["journal"]) in literal_observable(
                                possibilities(witness["alternate"], issues, delay, left, right), corruptions)
                        cases += 1
    return cases


def scenario(length, delay, left, right, width, kind, issues=None):
    calendar = "A" * length + "B" * length + "A" * length
    horizon = len(calendar) - 1
    if issues is None:
        issues = list(range(horizon - delay + 1))
    if kind == "burst":
        corruptions = masks(issues, horizon, width)
    else:
        corruptions = {sum(1 << i for i in bad)
                       for n in range(width + 1) for bad in combinations(range(len(issues)), n)}
    witness = ambiguous(calendar, issues, delay, left, right, sorted(corruptions))
    guarantee = block_condition(calendar, issues, delay, left, right, corruptions)
    assert guarantee == (witness is None)
    return dict(horizon=horizon, block_length=length, true_calendar=calendar, delay=delay,
                left_extension=left, right_extension=right, fault_width=width, fault_model=kind,
                issues=issues, guarantees_two_transitions=guarantee, ambiguity=witness)


def report():
    delay, width = 2, 2
    undersized = scenario(5, delay, 0, 0, width, "burst")
    one_short = scenario(6, delay, 0, 0, width, "burst")
    sparse = [start + j for start in (0, 7, 14) for j in (0, 2, 4)]
    sparse_burst = scenario(7, delay, 0, 0, width, "burst", sparse)
    sparse_independent = scenario(7, delay, 0, 0, width, "independent", sparse)
    dense = [start + j for start in (0, 7, 14) for j in range(5)]
    dense_independent = scenario(7, delay, 0, 0, width, "independent", dense)
    widened_short = scenario(8, delay, 1, 1, width, "burst")
    widened_sparse = [start + j for start in (0, 9, 18) for j in (1, 3, 5)]
    widened = scenario(9, delay, 1, 1, width, "burst", widened_sparse)
    cases = [undersized, one_short, sparse_burst, sparse_independent, dense_independent,
             widened_short, widened]
    assert [r["guarantees_two_transitions"] for r in cases] == [
        False, False, True, False, True, False, True]
    thresholds = 0
    for burst, delay, left, right in product(range(1, 5), range(4), range(2), range(2)):
        length = delay + left + right + 2 * burst + 1
        issues = [start + left + offset for start in range(0, 3 * length, length)
                  for offset in (0, burst, 2 * burst)]
        assert scenario(length, delay, left, right, burst, "burst", issues)["guarantees_two_transitions"]
        assert not scenario(length - 1, delay, left, right, burst, "burst")["guarantees_two_transitions"]
        thresholds += 1
    return dict(schema=1, small_oracle_cases=check_small(), threshold_parameter_combinations=thresholds,
                scenarios=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if not __debug__:
        parser.error("Enable Python assertions for the exhaustive oracle")
    result = report()
    with args.output.open("x", encoding="utf-8", newline="\n") as out:
        json.dump(result, out, indent=2)
        out.write("\n")
    print(f"Verified {result['small_oracle_cases']} small cases and {len(result['scenarios'])} scenarios.")
