"""Independent audit of Codex mission-04 multi-excursion inference (Claude, 2026-12-01).

Reads ONLY the qualified windows stored in Codex's fixture.json (no Codex code imported).
For each replay case:
  1. brute-force recount over all 2^(H+1) frame words (independent implementation);
  2. robustness: leave-one-batch-out, single-batch state flip, k-error-tolerant minimum;
  3. sensitivity to the frame convention: [i-1,c], [i,c+1], and a 2-substep refinement;
  4. explicit generative reading: uniform execution frame inside [i,c], symmetric misclassification
     eps, per-frame switch probability p -> posterior P(>=2 complete B-excursions | log).
Usage: python -B rage_audit.py FIXTURE_JSON OUT_JSON
"""
import json
import math
import sys
from collections import Counter, defaultdict
from itertools import product

fixture = json.load(open(sys.argv[1], encoding="utf-8"))
H = fixture["horizon"]
WORDS = list(product((0, 1), repeat=H + 1))
TRANS = [sum(a != b for a, b in zip(w, w[1:])) for w in WORDS]


def excursions(w):
    """Number of maximal B runs strictly inside the horizon (A before and after)."""
    runs, n = [], len(w)
    i = 0
    while i < n:
        j = i
        while j < n and w[j] == w[i]:
            j += 1
        runs.append((w[i], i, j))
        i = j
    return sum(1 for s, a, b in runs if s == 1 and a > 0 and b < n)


EXC = [excursions(w) for w in WORDS]


def ok(w, win):
    s, i, c = win
    return s in w[max(i, 0):min(c, H) + 1]


def profile(windows, words=WORDS, trans=TRANS):
    dist = Counter(t for w, t in zip(words, trans) if all(ok(w, x) for x in windows))
    total = sum(dist.values())
    return {"total": total, "minimum": min(dist) if dist else None,
            "counts_by_transitions": [dist.get(k, 0) for k in range(H + 1)]}


def k_tolerant(windows, kmax=3):
    best = {}
    for w, t in zip(WORDS, TRANS):
        v = sum(not ok(w, x) for x in windows)
        for k in range(v, kmax + 1):
            if k not in best or t < best[k]:
                best[k] = t
    return {k: best.get(k) for k in range(kmax + 1)}


def substep_minimum(windows, m=2):
    """Each frame split into m sub-steps; a ray may execute in any sub-step of its window frames."""
    n = (H + 1) * m
    best = None
    # DP over sub-steps would be faster; n=30 -> 2^30 too big, so use the run-cap DP (independent of Codex)
    # Admissible run [a,b) of state x: no window of the other state entirely inside it.
    wins = [(s, i * m, c * m + m - 1) for s, i, c in windows]
    INF = float("inf")
    # f[x][e] = min transitions for a prefix ending exactly at e with last run state x
    f = {0: [INF] * (n + 1), 1: [INF] * (n + 1)}
    for x in (0, 1):
        for b in range(1, n + 1):
            if all(not (s != x and 0 <= i and c < b) for s, i, c in wins):
                f[x][b] = 0
    for b in range(1, n + 1):
        for x in (0, 1):
            for a in range(1, b):
                if f[1 - x][a] == INF:
                    continue
                if all(not (s != x and a <= i and c < b) for s, i, c in wins):
                    f[x][b] = min(f[x][b], f[1 - x][a] + 1)
    r = min(f[0][n], f[1][n])
    return None if r == INF else r


def posterior(windows, eps, p, per_batch_obs):
    """P(#complete excursions >= 2 | log) and P(>=1) under the explicit generative model."""
    obs = per_batch_obs if per_batch_obs is not None else windows
    num2 = num1 = den = 0.0
    for w, t, e in zip(WORDS, TRANS, EXC):
        prior = 0.5 * (p ** t) * ((1 - p) ** (H - t))
        like = 1.0
        for s, i, c in obs:
            frames = w[i:c + 1]
            frac = sum(x == s for x in frames) / len(frames)
            like *= (1 - eps) * frac + eps * (1 - frac)
        post = prior * like
        den += post
        num1 += post * (e >= 1)
        num2 += post * (e >= 2)
    return {"P_ge1": num1 / den if den else None, "P_ge2": num2 / den if den else None}


report = {"horizon": H, "cases": {}}
for name, case in fixture["cases"].items():
    obs = case["qualified_observations"]
    windows = [(o["state"], o["issue"], o["completion"]) for o in obs]
    batches = defaultdict(list)
    for o, win in zip(obs, windows):
        batches[o["batch"]].append(win)
    mine = profile(windows)
    codex = case["free_edges"]
    agree = (mine["total"] == codex["total"] and mine["minimum"] == codex["minimum"]
             and mine["counts_by_transitions"] == codex["counts_by_transitions"])
    r = {"windows": windows, "independent_recount": mine, "matches_codex": agree}
    if windows:
        r["leave_one_batch_out_minimum"] = {
            str(b): profile([w for bb, ws in batches.items() if bb != b for w in ws])["minimum"] for b in batches}
        r["flip_one_batch_minimum"] = {
            str(b): profile([w for bb, ws in batches.items() for w in
                             ([(1 - s, i, c) for s, i, c in ws] if bb == b else ws)])["minimum"] for b in batches}
        r["k_error_tolerant_minimum"] = k_tolerant(windows)
        r["frame_convention_minimum"] = {
            "[i,c] (Codex)": mine["minimum"],
            "[i-1,c]": profile([(s, max(i - 1, 0), c) for s, i, c in windows])["minimum"],
            "[i,c+1]": profile([(s, i, min(c + 1, H)) for s, i, c in windows])["minimum"],
            "[i-1,c+1]": profile([(s, max(i - 1, 0), min(c + 1, H)) for s, i, c in windows])["minimum"],
        }
        r["two_substeps_per_frame_minimum"] = substep_minimum(windows, 2)
        narrow = [min(ws, key=lambda x: x[2] - x[1]) for ws in batches.values()]
        r["posterior_complete_excursions"] = {
            f"eps={eps},p={p},{mode}": posterior(windows, eps, p, narrow if mode == "one_obs_per_batch" else None)
            for eps in (0.0, 0.01, 0.05, 0.1) for p in (0.02, 0.1) for mode in ("per_ray", "one_obs_per_batch")}
    report["cases"][name] = r
    print(f"{name:34s} recount_ok={agree} min={mine['minimum']} total={mine['total']}")
    if windows:
        print(f"   leave-one-batch-out min={r['leave_one_batch_out_minimum']}  flip-one-batch min={r['flip_one_batch_minimum']}")
        print(f"   k-tolerant={r['k_error_tolerant_minimum']} conventions={r['frame_convention_minimum']} substeps2={r['two_substeps_per_frame_minimum']}")
        for k in ("eps=0.0,p=0.1,per_ray", "eps=0.01,p=0.1,per_ray", "eps=0.05,p=0.1,per_ray", "eps=0.05,p=0.1,one_obs_per_batch",
                  "eps=0.1,p=0.02,one_obs_per_batch"):
            v = r["posterior_complete_excursions"][k]
            print(f"   {k:36s} P(>=1 exc)={v['P_ge1']} P(>=2 exc)={v['P_ge2']}")
json.dump(report, open(sys.argv[2], "w", encoding="utf-8"), indent=1)
