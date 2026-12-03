from fractions import Fraction as Q
from itertools import product
from math import sqrt


def rational(triangle):
    return tuple(tuple(Q(float(x)) for x in point) for point in triangle)


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b, strict=True))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b, strict=True))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def det(a, b):
    return a[0]*b[1]-a[1]*b[0]


def turn(a, b, p):
    return det(sub(b, a), sub(p, a))


def edges(polygon):
    return zip(polygon, (*polygon[1:], polygon[0]))


def inside(point, polygon):
    signs = [turn(a, b, point) for a, b in edges(polygon)]
    return min(signs) >= 0 or max(signs) <= 0


def hull(points):
    points = sorted(set(points))
    if len(points) < 3:
        return points

    def chain(sequence):
        half = []
        for point in sequence:
            while len(half) >= 2 and turn(half[-2], half[-1], point) <= 0:
                half.pop()
            half.append(point)
        return half

    return chain(points)[:-1] + chain(reversed(points))[:-1]


def intersection(a, b):
    # Endpoints of collinear edge overlap are already included by vertex containment.
    points = [p for p in a if inside(p, b)] + [p for p in b if inside(p, a)]
    for (p, q), (r, s) in product(edges(a), edges(b)):
        e, f = sub(q, p), sub(s, r)
        denominator = det(e, f)
        if denominator:
            w = sub(r, p)
            t, u = det(w, f)/denominator, det(w, e)/denominator
            if 0 <= t <= 1 and 0 <= u <= 1:
                points.append((p[0] + t*e[0], p[1] + t*e[1]))
    return hull(points)


def plane(triangle):
    a, b, c = triangle
    normal = cross(sub(b, a), sub(c, a))
    return normal, dot(normal, a)


def opposite(a, b):
    return min(a, b) < 0 < max(a, b)


def dimension(count):
    return ("empty", "point", "segment")[count] if count < 3 else "area"


def projected_pair(a, b, direction):
    k = max(range(3), key=lambda i: abs(direction[i]))
    i, j = [n for n in range(3) if n != k]
    d = direction
    assert d[k] != 0

    def project(tri):
        return tuple((p[i]-p[k]*d[i]/d[k], p[j]-p[k]*d[j]/d[k]) for p in tri)

    polygon = intersection(project(a), project(b))
    gaps = []
    if polygon:
        (na, pa), (nb, pb) = plane(a), plane(b)
        da, db = dot(na, d), dot(nb, d)
        assert da and db
        gaps = [(pb-nb[i]*x-nb[j]*y)/db - (pa-na[i]*x-na[j]*y)/da for x, y in polygon]
    return polygon, gaps, k, i, j


def measure(a, b, direction, ulp, gap_limit):
    polygon, gaps, k, i, j = projected_pair(a, b, direction)
    if len(polygon) < 3:
        return "no_area", 0., 0., 0.
    d = direction
    length2 = dot(d, d)
    area = abs(sum(det(p, q) for p, q in edges(polygon)))/2
    area = float(area)*abs(float(d[k]))/sqrt(float(length2))
    widths2 = []
    for p, q in edges(polygon):
        x, y = sub(q, p)
        denominator = (x*x+y*y)*length2 - (x*d[i]+y*d[j])**2
        farthest = max(abs(turn(p, q, r)) for r in polygon)
        widths2.append((farthest*d[k])**2/denominator)
    width2 = min(widths2)
    gap2 = max(g*g for g in gaps)*length2
    stage = "sliver" if width2 <= (16*ulp)**2 else "gap" if gap2 > gap_limit**2 else "overlap"
    return stage, area, sqrt(float(width2)), sqrt(float(gap2))
