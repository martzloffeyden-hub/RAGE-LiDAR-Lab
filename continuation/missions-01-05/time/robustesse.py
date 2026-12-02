"""Infer the minimum number of collision-state changes with a batch error budget."""

import hashlib
import json
import random
import sys
from collections import Counter, defaultdict
from itertools import combinations, combinations_with_replacement, product
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIXTURE_LOG = HERE / "fixtures.json"
AUDIT = HERE.parent / "claude/rage/rage-audit.json"
from collision_runs import solve


def minimum_transitions(horizon, batches, kmax, anchors=()):
    """Return one minimum-transition witness for each budget 0..kmax.

    Batches are keyed by lot identifier. Each lot has a common issue frame.
    Anchors are hard observations and never spend the error budget.
    """
    if type(horizon) is not int or horizon < 0 or type(kmax) is not int or kmax < 0:
        raise ValueError("invalid horizon or error budget")
    stop = horizon + 1

    def validate(window):
        state, issue, completion = window
        if (type(state) is not int or state not in (0, 1) or type(issue) is not int
                or type(completion) is not int or not 0 <= issue <= completion < stop):
            raise ValueError("invalid state or closed window")
        return state, issue, completion

    costs = [[[0] * (stop + 1) for _ in range(stop + 1)] for _ in range(2)]
    for batch in batches.values():
        narrowest = {}
        common_issue = None
        for window in batch:
            state, issue, completion = validate(window)
            if common_issue is not None and issue != common_issue:
                raise ValueError("a batch must share one issue frame")
            common_issue = issue
            narrowest[state] = min(narrowest.get(state, completion), completion)
        if not narrowest:
            raise ValueError("an accepted batch must contain at least one observation")
        # A run can violate this lot only for the state opposite to the issue frame.
        for state, completion in narrowest.items():
            costs[1 - state][common_issue][completion + 1] += 1

    limits = [[stop] * (stop + 1) for _ in range(2)]
    for window in anchors:
        state, issue, completion = validate(window)
        limits[1 - state][issue] = min(limits[1 - state][issue], completion)
    for matrix, cap in zip(costs, limits):
        for start in range(stop - 1, -1, -1):
            cap[start] = min(cap[start], cap[start + 1])
            running = 0
            for end in range(start + 1, stop + 1):
                running += matrix[start][end]
                matrix[start][end] = running + matrix[start + 1][end]

    # Each entry stores the transition count and the start of the final run.
    unreachable = (stop, None)
    budget = min(kmax, len(batches))
    best = [[[unreachable] * (budget + 1) for _ in range(stop + 1)] for _ in range(2)]
    for end in range(1, stop + 1):
        for state in (0, 1):
            for start in range(end):
                cost = costs[state][start][end]
                if end > limits[state][start] or cost > budget:
                    continue
                if start == 0:
                    best[state][end][cost] = (0, start)
                    continue
                for spent in range(cost, budget + 1):
                    previous = best[1 - state][start][spent - cost][0]
                    if previous + 1 < best[state][end][spent][0]:
                        best[state][end][spent] = (previous + 1, start)

    results = []
    choice = (stop, 0, 0)
    for allowed in range(kmax + 1):
        if allowed <= budget:
            for state in (0, 1):
                choice = min(choice, (best[state][stop][allowed][0], allowed, state))
        minimum, spent, state = choice
        runs = []
        end = stop
        if minimum < stop:
            while end:
                start = best[state][end][spent][1]
                runs.append((state, start, end))
                spent -= costs[state][start][end]
                state, end = 1 - state, start
            runs.reverse()
        results.append({"minimum": minimum if runs else None, "witness_runs": runs or None,
                        "violated_batches": choice[1] if runs else None})
    return results


def grouped(observations):
    batches = defaultdict(list)
    for obs in observations:
        batches[obs["batch"]].append((obs["state"], obs["issue"], obs["completion"]))
    return dict(batches)


def minima(results):
    return [result["minimum"] for result in results]


def mapped(batches, transform):
    return {lot: [transform(*window) for window in windows] for lot, windows in batches.items()}


def oracle(horizon, batches, kmax, anchors=()):
    """Check all words directly from the original ray windows for small horizons."""
    answers = [None] * (kmax + 1)
    for word in product((0, 1), repeat=horizon + 1):
        if any(state not in word[i:c + 1] for state, i, c in anchors):
            continue
        violations = sum(any(state not in word[i:c + 1] for state, i, c in windows)
                         for windows in batches.values())
        if violations <= kmax:
            transitions = sum(a != b for a, b in zip(word, word[1:]))
            for allowed in range(violations, kmax + 1):
                if answers[allowed] is None or transitions < answers[allowed]:
                    answers[allowed] = transitions
    return answers


def verify(horizon, batches, kmax, anchors=()):
    results = minimum_transitions(horizon, batches, kmax, anchors)
    assert minima(results) == oracle(horizon, batches, kmax, anchors), (horizon, batches, anchors)
    for budget, result in enumerate(results):
        runs = result["witness_runs"]
        if runs is None:
            continue
        assert runs[0][1] == 0 and runs[-1][2] == horizon + 1
        assert all(start < end for _, start, end in runs)
        assert all(x != y and end == following for (x, _, end), (y, following, _) in zip(runs, runs[1:]))
        word = [state for state, start, end in runs for _ in range(start, end)]
        invalid = [lot for lot, windows in batches.items()
                   if any(state not in word[i:c + 1] for state, i, c in windows)]
        assert len(invalid) == result["violated_batches"] <= budget
        assert len(runs) - 1 == result["minimum"]
        assert all(state in word[i:c + 1] for state, i, c in anchors)
        result["violated_batch_ids"] = invalid
    return results


def check_solver():
    checked = Counter()
    for horizon in range(5):
        observations = [(state, i, c) for state in (0, 1) for i in range(horizon + 1)
                        for c in range(i, horizon + 1)]
        for size in range(4):
            for windows in combinations_with_replacement(observations, size):
                batches = {lot: [window] for lot, window in enumerate(windows)}
                verify(horizon, batches, 3)
                checked[horizon] += 1
    rng = random.Random(501)
    for _ in range(500):
        horizon = rng.randrange(9)
        issues = [rng.randrange(horizon + 1) for _ in range(rng.randrange(10))]
        batches = {lot: [(rng.randrange(2), i, rng.randrange(i, horizon + 1))
                         for _ in range(rng.randrange(1, 5))]
                   for lot, i in enumerate(issues)}
        anchors = [(rng.randrange(2), i, i)
                   for i in rng.sample(range(horizon + 1), rng.randrange(min(horizon, 3) + 1))]
        verify(horizon, batches, 3, anchors)
    horizon = 128
    batches = {i: [(i % 2, i, i)] for i in range(horizon + 1)}
    assert minima(minimum_transitions(horizon, batches, 3)) == [128, 126, 124, 122]
    return {"exhaustive_windows": checked, "random_grouped_with_anchors": 500,
            "grouped_seed": 501, "alternating_horizon_128": [128, 126, 124, 122]}


def posterior_example(horizon, observations, epsilon, p):
    """Recompute a finite-grid illustration using Claude's stated likelihood."""
    masses = [0.0, 0.0, 0.0]
    for word in product((0, 1), repeat=horizon + 1):
        transitions = sum(a != b for a, b in zip(word, word[1:]))
        mass = .5 * p ** transitions * (1 - p) ** (horizon - transitions)
        for state, start, end in observations:
            fraction = word[start:end + 1].count(state) / (end - start + 1)
            mass *= epsilon + (1 - 2 * epsilon) * fraction
        entries = sum(a == 0 and b == 1 for a, b in zip(word, word[1:]))
        complete_b = entries - (word[-1] == 1 and 0 in word)
        masses[0] += mass
        masses[1] += mass * (complete_b >= 1)
        masses[2] += mass * (complete_b >= 2)
    return {"P_ge1": masses[1] / masses[0], "P_ge2": masses[2] / masses[0]}


def replay_fixtures(fixture, external):
    horizon = fixture["horizon"]
    hard_a = [(0, 0, 0), (0, horizon, horizon)]
    out = {}
    for name, case in fixture["cases"].items():
        qualified, rejected = case["qualified_observations"], case["rejected_batches"]
        batches = grouped(qualified)
        windows = [window for lot in batches.values() for window in lot]
        audit = external["cases"][name]
        assert [list(window) for window in windows] == audit["windows"]
        k_per_ray = None
        if windows:
            k_per_ray = minima(minimum_transitions(horizon, {i: [w] for i, w in enumerate(windows)}, 3))
            assert k_per_ray == [audit["k_error_tolerant_minimum"][str(k)] for k in range(4)]
        case_out = {"qualified_observations": qualified, "rejected_batches": rejected, "per_ray": k_per_ray}
        for label, anchors, fixture_key in (("free", [], "free_edges"),
                                             ("hard_a_edges", hard_a, "assuming_A_at_both_horizon_edges")):
            legacy = solve(horizon, windows + anchors)
            legacy["witness_runs"] = None if legacy["witness_runs"] is None else list(map(list, legacy["witness_runs"]))
            assert legacy == case[fixture_key]
            verified = verify(horizon, batches, 3, anchors)
            assert verified[0]["minimum"] == legacy["minimum"]
            removed, flipped = {}, {}
            for lot in batches:
                trimmed = {b: ws for b, ws in batches.items() if b != lot}
                inverse = batches.copy()
                inverse[lot] = [(1 - s, i, c) for s, i, c in batches[lot]]
                removed[str(lot)] = minimum_transitions(horizon, trimmed, 0, anchors)[0]["minimum"]
                flipped[str(lot)] = minimum_transitions(horizon, inverse, 0, anchors)[0]["minimum"]
            conventions = {}
            for convention, left, right in (("[i,c]", 0, 0), ("[i-1,c]", 1, 0),
                                             ("[i,c+1]", 0, 1), ("[i-1,c+1]", 1, 1)):
                adjusted = mapped(batches, lambda s, i, c: (s, max(0, i - left), min(horizon, c + right)))
                conventions[convention] = minima(minimum_transitions(horizon, adjusted, 3, anchors))
            doubled = mapped(batches, lambda s, i, c: (s, 2 * i, 2 * c + 1))
            refined = minima(minimum_transitions(2 * horizon + 1, doubled, 3,
                                               [(0, 0, 0), (0, 2 * horizon + 1, 2 * horizon + 1)] if anchors else []))
            if not anchors:
                assert legacy["minimum"] == audit["independent_recount"]["minimum"]
                assert legacy["total"] == audit["independent_recount"]["total"]
                assert legacy["counts_by_transitions"] == audit["independent_recount"]["counts_by_transitions"]
            if windows and not anchors:
                assert removed == audit["leave_one_batch_out_minimum"] and flipped == audit["flip_one_batch_minimum"]
                assert conventions["[i,c]"][0] == audit["frame_convention_minimum"]["[i,c] (Codex)"]
                assert all(profile[0] == audit["frame_convention_minimum"][mode]
                           for mode, profile in conventions.items() if mode != "[i,c]")
                assert refined[0] == audit["two_substeps_per_frame_minimum"]
            case_out[label] = {"total_without_errors": legacy["total"], "per_lot": verified,
                               "remove": removed, "flip": flipped, "conventions_per_lot": conventions,
                               "two_substeps_per_frame": refined}
        out[name] = case_out

    audit = external["cases"]["two_forced_excursions"]["posterior_complete_excursions"]
    batches = grouped(out["two_forced_excursions"]["qualified_observations"])
    narrow = [min(windows, key=lambda w: w[2] - w[1]) for windows in batches.values()]
    all_windows = [window for windows in batches.values() for window in windows]
    sensitivity = {}
    for eps, p, mode, windows in ((0.05, 0.1, "per_ray", all_windows),
                                   (0.05, 0.1, "one_obs_per_batch", narrow),
                                   (0.1, 0.02, "one_obs_per_batch", narrow)):
        key = f"eps={eps},p={p},{mode}"
        value = posterior_example(horizon, windows, eps, p)
        assert all(abs(result - audit[key][event]) < 1e-12 for event, result in value.items())
        sensitivity[key] = value
    return {"horizon": horizon, "cases": out, "conditional_posterior_examples": sensitivity}


def exact_pair():
    horizon, start, end = 14, 5, 10
    observations = [(0, start - 1, start - 1), (1, start, start), (1, end - 1, end - 1), (0, end, end)]
    anchors = [(0, 0, 0), (0, horizon, horizon)]
    batches = {i: [window] for i, window in enumerate(observations)}
    legacy = solve(horizon, observations + anchors)
    assert legacy["total"] == 512 and legacy["counts_by_transitions"][2] == 1
    others = sum(legacy["counts_by_transitions"][4:])
    assert others == 511
    # Hard contradictory state at a frame: feasibility means that state is still possible.
    opposite_witnesses = {}
    for frame in range(start, end):
        trial = minimum_transitions(horizon, batches, 0, anchors + [(0, frame, frame)])[0]
        opposite_witnesses[frame] = trial["witness_runs"]
    assert [frame for frame, witness in opposite_witnesses.items() if witness is None] == [5, 9]
    return {"horizon": horizon, "four_point_batches": batches, "hard_anchors": anchors,
            "counts_by_transitions": legacy["counts_by_transitions"], "total": legacy["total"],
            "multiple_complete_excursions": others,
            "witness_runs_for_A_at_each_claimed_B_frame": opposite_witnesses}


def minimum_slots(issue_intervals, available, count):
    """Choose the fewest slots with at least count distinct slots in every interval."""
    if type(count) is not int or count < 0:
        raise ValueError("invalid coverage")
    available = sorted(set(available), reverse=True)
    selected = set()
    for start, end in sorted(set(issue_intervals), key=lambda interval: (interval[1], interval[0])):
        missing = count - sum(start <= issue <= end for issue in selected)
        if missing <= 0:
            continue
        usable = [issue for issue in available if start <= issue <= end and issue not in selected]
        if len(usable) < missing:
            return None
        selected.update(usable[:missing])
    return sorted(selected)


def triple_blocks(horizon, minimum_length):
    """Three consecutive homogeneous blocks of at least minimum_length frames."""
    stop = horizon + 1
    return [((0, split - 1), (split, return_at - 1), (return_at, horizon))
            for split in range(minimum_length, stop - 2 * minimum_length + 1)
            for return_at in range(split + minimum_length, stop - minimum_length + 1)]


def survey(horizon, maximum_delay, minimum_length, k):
    """Cover every block of every admissible A-B-A triple at worst-case delay."""
    if (any(type(x) is not int for x in (horizon, maximum_delay, minimum_length, k))
            or horizon < 0 or maximum_delay < 0 or minimum_length < 1 or k < 0):
        raise ValueError("invalid survey parameters")
    triples = triple_blocks(horizon, minimum_length)
    issues = sorted({(start, end - maximum_delay) for blocks in triples for start, end in blocks})
    chosen = minimum_slots(issues, range(horizon - maximum_delay + 1), 2 * k + 1) if triples else None
    return {"eligible_triples": len(triples), "issue_intervals": issues, "slots": chosen}


def check_survey():
    checks = Counter()
    for horizon in range(5):
        domain = list(range(horizon + 1))
        intervals = [(a, b) for a in domain for b in range(a, horizon + 1)]
        for size in range(4):
            for family in combinations(intervals, size):
                for count in range(1, 4):
                    available = [i for i in domain if (size + count) % 4 or i % 2 == 0]
                    expected = next((len(slots) for n in range(len(available) + 1)
                                     for slots in combinations(available, n)
                                     if all(sum(a <= i <= b for i in slots) >= count for a, b in family)), None)
                    result = minimum_slots(family, available, count)
                    assert expected == (len(result) if result is not None else None), (family, available, count)
                    if result is not None:
                        assert set(result).issubset(available)
                        assert all(sum(a <= i <= b for i in result) >= count for a, b in family)
                    checks[horizon] += 1

    profiles = {f"H14_delay{delay}_length5_k{k}": survey(14, delay, 5, k)
                for delay in (1, 2, 3) for k in range(4)}
    assert len(profiles["H14_delay2_length5_k1"]["slots"]) == 9
    assert profiles["H14_delay2_length5_k2"]["slots"] is None
    all_blocks = [(start, start + 2) for start in range(11)]
    universal_k1 = minimum_slots(all_blocks, range(13), 3)
    assert universal_k1 == list(range(13))
    # Clipping the enlarged windows to the horizon cannot help the interior B block.
    shifted_intervals = [(0, 1), (6, 6), (11, 12)]
    assert minimum_slots(shifted_intervals, range(13), 3) is None

    horizon, delay, length, k = 12, 1, 4, 1
    moving = survey(horizon, delay, length, k)
    slots = moving["slots"]
    corruption_trials = 0
    for blocks in triple_blocks(horizon, length):
        truth = tuple(s for s, (start, end) in zip((0, 1, 0), blocks) for _ in range(start, end + 1))
        possibilities = [sorted(set(truth[i:i + delay + 1])) for i in slots]
        for clean in product(*possibilities):
            for changes in ((), *((j,) for j in range(len(slots)))):
                log = {i: [(s ^ (n in changes), i, i + delay)] for n, (s, i) in enumerate(zip(clean, slots))}
                assert minimum_transitions(horizon, log, k)[k]["minimum"] == 2
                corruption_trials += 1
    # Two B lots can be split between the real corruption and the permitted repair.
    insufficient = {i: [(int(i in (5, 6, 7) and i != 5), i, i + 2)]
                    for i in (0, 1, 2, 5, 6, 10, 11, 12)}
    assert minima(minimum_transitions(14, insufficient, 1)) == [2, 0]
    profiles["H12_delay1_length4_k1"] = moving
    return {"optimality_checks_by_horizon": checks, "profiles": profiles,
            "adversarial_log_trials": corruption_trials, "two_middle_lots_counterexample": insufficient,
            "every_length_5_block_H14_delay2_k1": universal_k1,
            "H14_delay2_length5_k1_with_both_shifts": {"issue_intervals": shifted_intervals, "slots": None}}


def main(output):
    source = json.loads(FIXTURE_LOG.read_text(encoding="utf-8"))
    external = json.loads(AUDIT.read_text(encoding="utf-8"))
    assert source["horizon"] == external["horizon"]
    result = replay_fixtures(source, external)
    result.update({"input_sha256": {file.name: hashlib.sha256(file.read_bytes()).hexdigest()
                                    for file in (FIXTURE_LOG, AUDIT)},
                   "oracle": check_solver(), "exact_pair": exact_pair(), "survey": check_survey()})
    output.mkdir(parents=True, exist_ok=False)
    (output / "robustesse.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"free_edge_lot_profiles": {name: minima(case["free"]["per_lot"])
                                                   for name, case in result["cases"].items()},
                      "oracle": result["oracle"], "adversarial_trials": result["survey"]["adversarial_log_trials"]}))


if __name__ == "__main__":
    if len(sys.argv) != 2 or not __debug__:
        raise SystemExit("usage: python -B robustesse.py NEW_OUTPUT_DIRECTORY (without -O)")
    main(Path(sys.argv[1]))
