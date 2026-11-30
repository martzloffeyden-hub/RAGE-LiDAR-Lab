"""Estimate a rigid impulse response from three symmetric test pairs and held-out calls."""

import argparse
import json
import math
from pathlib import Path


def vector(v):
    if len(v) != 3:
        raise ValueError("Expected three components")
    values = tuple(float(x) for x in v)
    if not all(map(math.isfinite, values)):
        raise ValueError("Non-finite component")
    return values


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def scale(a, n):
    return tuple(x * n for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    p, q, r = b
    return y * r - z * q, z * p - x * r, x * q - y * p


AXES = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
ZERO = (0., 0., 0.)


def transform(columns, v):
    return tuple(dot(row, v) for row in zip(*columns))


def solve(columns, b):
    a0, a1, a2 = columns
    determinant = dot(a0, cross(a1, a2))
    scale_factor = math.prod(math.hypot(*c) for c in columns)
    if not math.isfinite(scale_factor) or not math.isfinite(determinant) or abs(determinant) <= 1e-9 * scale_factor:
        raise ValueError("Unobservable or nearly singular calibration")
    return tuple(dot(b, cross(columns[(i + 1) % 3], columns[(i + 2) % 3])) / determinant for i in range(3))


def calibrate(data):
    """Offsets, impulses and responses share the same world axes at a matched initial pose."""
    holdout = data["holdout"]
    if len(data["pairs"]) != 3 or not holdout:
        raise ValueError("Expected three independent symmetric pairs and at least one held-out sample")
    torque_columns, gain_columns, centrals, linear_samples, angular_samples = [], [], [], [], []
    for pair in data["pairs"]:
        f, r = vector(pair["force"]), vector(pair["arm"])
        p, n = pair["positive"], pair["negative"]
        w_plus, w_minus = vector(p["dw"]), vector(n["dw"])
        torque_columns.append(cross(r, f))
        gain_columns.append(scale(sub(w_plus, w_minus), .5))
        centrals.append((f, scale(add(w_plus, w_minus), .5)))
        linear_samples.extend((f, vector(y["dv"])) for y in (p, n))
        angular_samples.extend(((f, r, w_plus), (f, scale(r, -1.), w_minus)))
    inertia_map = tuple(transform(gain_columns, solve(torque_columns, e)) for e in AXES)
    symmetry = max(abs(inertia_map[i][j] - inertia_map[j][i]) for i in range(3) for j in range(3))
    symmetric = tuple(tuple(.5 * (inertia_map[i][j] + inertia_map[j][i]) for j in range(3)) for i in range(3))
    i0, i1, i2 = symmetric
    positive_definite = i0[0] > 0 and i0[0] * i1[1] > i0[1] ** 2 and dot(i0, cross(i1, i2)) > 0
    matrix = tuple(tuple(sum((dot(f, f) if i == j else 0.) - f[i] * f[j] for f, _ in centrals)
                         for j in range(3)) for i in range(3))
    c_rhs = ZERO
    for f, central in centrals:
        tau = solve(inertia_map, central)
        c_rhs = add(c_rhs, cross(tau, f))
    center = solve(matrix, c_rhs)
    linear_gain = sum(dot(f, dv) for f, dv in linear_samples) / sum(dot(f, f) for f, _ in linear_samples)
    if not math.isfinite(linear_gain) or linear_gain <= 0:
        raise ValueError("Expected a positive linear response")

    def errors(samples):
        return {
            "max_delta_omega_error": max(math.dist(transform(inertia_map, cross(sub(r, center), f)), dw)
                                         for f, r, _, dw in samples),
            "max_delta_v_error": max(math.dist(scale(f, linear_gain), dv) for f, _, dv, _ in samples),
        }

    fitted = tuple((f, r, dv, dw) for (f, r, dw), (_, dv) in zip(angular_samples, linear_samples))
    unseen = tuple((vector(s["force"]), vector(s["offset"]), vector(s["dv"]), vector(s["dw"])) for s in holdout)
    result = {"offset_reference_to_com_m": center, "linear_response_per_native_unit": linear_gain,
              "angular_impulse_response_columns": inertia_map, "angular_map_max_asymmetry": symmetry,
              "angular_map_symmetric_part_positive_definite": positive_definite,
              "fitted": errors(fitted), "held_out": errors(unseen), "held_out_count": len(unseen)}
    if "known_effective_mass_kg" in data:
        mass = float(data["known_effective_mass_kg"])
        if not math.isfinite(mass) or mass <= 0:
            raise ValueError("Expected positive independently measured mass")
        result["native_units_per_newton_second"] = 1 / (linear_gain * mass)
    return result


def fixture():
    center = (.25, -.3, .12)
    inertia = ((.0012, .00011, -.00008), (.00011, .0014, .00015), (-.00008, .00015, .0011))
    mass, units = 1200, .8

    def measure(f, offset):
        return {"dv": scale(f, 1 / (mass * units)), "dw": transform(inertia, cross(sub(offset, center), f))}

    pairs = []
    for i, axis in enumerate(AXES):
        f, r = scale(axis, 400 + 100 * i), scale(AXES[(i + 2) % 3], .8 + .15 * i)
        pairs.append({"force": f, "arm": r, "positive": measure(f, r), "negative": measure(f, scale(r, -1.))})
    unseen = []
    for f, r in (((350, -182, 110), (.78, -.13, .41)), ((-320, 200, -100), center),
                 ((0, 0, -423), (-1.2, .65, -.4)), ((350, 200, 300), (0, 0, 0))):
        unseen.append(dict(measure(f, r), force=f, offset=r))
    data = {"pairs": pairs, "holdout": unseen, "known_effective_mass_kg": mass}
    result = calibrate(data)
    assert math.dist(result["offset_reference_to_com_m"], center) < 1e-12
    assert max(math.dist(a, b) for a, b in zip(result["angular_impulse_response_columns"], inertia)) < 1e-12
    assert result["angular_map_symmetric_part_positive_definite"] and abs(result["native_units_per_newton_second"] - units) < 1e-12
    assert max(result["held_out"].values()) < 1e-12
    invalid = dict(data, pairs=pairs[:2] + [pairs[0]])
    try:
        calibrate(invalid)
    except ValueError:
        pass
    else:
        raise AssertionError("Degenerate fixture should fail")
    mistranslated = dict(data, holdout=[dict(unseen[0], dw=scale(unseen[0]["dw"], .95))])
    residual = calibrate(mistranslated)["held_out"]["max_delta_omega_error"]
    assert residual > .01
    result["synthetic_control"] = {"assertions_pass": True, "singular_rejected": True,
                                   "five_pct_angular_perturbation_residual": residual}
    return result


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("measurements", type=Path, nargs="?", help="JSON with three symmetric pairs and held-out samples")
    path = cli.parse_args().measurements
    print(json.dumps(calibrate(json.loads(path.read_bytes())) if path else fixture(), indent=2, allow_nan=False))
