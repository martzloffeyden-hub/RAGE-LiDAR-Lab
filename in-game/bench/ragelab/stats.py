"""Outils statistiques sans dependance lourde (numpy seulement)."""
import math

import numpy as np


def quantiles(x, qs=(0.5, 0.95, 0.99)):
    x = np.asarray(list(x), dtype=float)
    if x.size == 0:
        return {"n": 0}
    out = {"n": int(x.size), "min": float(x.min()), "max": float(x.max()), "mean": float(x.mean())}
    for q in qs:
        out["p%g" % (q * 100)] = float(np.quantile(x, q))
    return out


def wilson(k, n, z=1.96):
    """Intervalle de Wilson a 95 % pour une proportion k/n."""
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def bootstrap_ci(x, stat=np.median, n=4000, seed=12345, alpha=0.05):
    x = np.asarray(list(x), dtype=float)
    if x.size < 2:
        return (float("nan"), float("nan"))
    rng = np.random.default_rng(seed)
    b = [stat(rng.choice(x, x.size, replace=True)) for _ in range(n)]
    return (float(np.quantile(b, alpha / 2)), float(np.quantile(b, 1 - alpha / 2)))


def linfit(x, y):
    """Regression lineaire y = a*x + b avec erreur-type de la pente et R^2."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    A = np.vstack([x, np.ones_like(x)]).T
    sol, res, rank, _ = np.linalg.lstsq(A, y, rcond=None)
    a, b = sol
    yhat = A @ sol
    ss_res = float(((y - yhat) ** 2).sum())
    ss_tot = float(((y - y.mean()) ** 2).sum()) or 1e-30
    n = x.size
    se = math.sqrt(ss_res / max(1, n - 2) / max(1e-30, ((x - x.mean()) ** 2).sum())) if n > 2 else float("nan")
    return {"slope": float(a), "intercept": float(b), "slope_se": se, "r2": 1 - ss_res / ss_tot, "n": int(n)}
