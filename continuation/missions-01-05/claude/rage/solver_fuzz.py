"""Fuzz Codex's solve() (imported read-only) against an independent brute force on larger instances."""
import json, random, sys
from itertools import product
from pathlib import Path
M04 = Path(__file__).resolve().parents[2] / "recherche-2026-11-29/phase-avancee/maturation/continuation/mission-04-2026-12-01/rage"
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "time"))
from collision_runs import solve  # noqa: E402

def brute(H, wins):
    dist = [0] * (H + 1)
    for w in product((0, 1), repeat=H + 1):
        if all(s in w[i:c + 1] for s, i, c in wins):
            dist[sum(a != b for a, b in zip(w, w[1:]))] += 1
    return dist

rng = random.Random(4242)
n = bad = 0
for trial in range(2500):
    H = rng.randint(5, 13)
    W = rng.randint(0, 12)
    wins = []
    for _ in range(W):
        i = rng.randint(0, H); c = min(H, i + rng.choice((0, 0, 1, 2, 3, 5)))
        wins.append((rng.randint(0, 1), i, c))
    got = solve(H, wins)
    exp = brute(H, wins)
    minimum = next((k for k, v in enumerate(exp) if v), None)
    okw = True
    if got["witness_runs"] is not None:
        word = tuple(s for s, a, b in got["witness_runs"] for _ in range(a, b))
        okw = len(word) == H + 1 and all(s in word[i:c + 1] for s, i, c in wins) and len(got["witness_runs"]) - 1 == minimum
    good = got["counts_by_transitions"] == exp and got["minimum"] == minimum and okw
    n += 1; bad += not good
    if not good and bad < 5:
        print("MISMATCH", H, wins, got, exp)
print(json.dumps({"instances": n, "mismatches": bad, "horizons": "5..13", "windows": "0..12"}))
