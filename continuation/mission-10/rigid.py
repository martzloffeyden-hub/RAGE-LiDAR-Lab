import hashlib
import math
from collections import Counter
from dataclasses import dataclass
from fractions import Fraction as Q

import numpy as np

from exact_projection import cross, dot


def dyad(value, exponent):
    if value == 0:
        return "0"
    trailing = (value & -value).bit_length()-1
    return f"{value >> trailing}:{exponent + trailing}"


@dataclass
class Identity:
    fingerprint: str
    vertices: int
    faces: int
    ties: int
    frame: tuple
    center: tuple
    cloud: tuple
    topology: bytes


def canonical(vertices, triangles):
    """Canonical oriented triangle multiset under exact proper rigid motions."""
    referenced = sorted({i for face in triangles for i in face})
    points = {}
    remap = {}
    for i in referenced:
        point = tuple(map(float, vertices[i]))
        if not all(map(math.isfinite, point)):
            raise ValueError("nonfinite referenced coordinate")
        remap[i] = points.setdefault(point, len(points))
    count = len(points)
    if count < 3:
        raise ValueError("fewer than three distinct referenced vertices")
    ratios = [tuple(x.as_integer_ratio() for x in point) for point in points]
    denominator = max(d for point in ratios for _, d in point)
    exponent = 1-denominator.bit_length()
    integers = [tuple(n*(denominator//d) for n, d in point) for point in ratios]
    sums = tuple(map(sum, zip(*integers, strict=True)))
    vectors = [tuple(x*count-s for x, s in zip(p, sums, strict=True)) for p in integers]
    faces = [tuple(remap[i] for i in face) for face in triangles]
    radii = [dot(p, p) for p in vectors]
    radius = max(radii)
    best = (-1, 0, 0)
    frames = []
    for i, size in enumerate(radii):
        if size != radius:
            continue
        a = vectors[i]
        for j, b in enumerate(vectors):
            inner = dot(a, b)
            score = (radius*radii[j]-inner*inner, inner, radii[j])
            if score > best:
                frames.clear()
                best = score
            if score == best:
                frames.append((i, j))
    if best[0] == 0:
        raise ValueError("collinear referenced vertices")

    center = tuple(Q(s, denominator*count) for s in sums)
    gram = [dyad(n, 2*exponent) for n in (radius, best[1], best[2])]
    winner = None
    for i, j in frames:
        a, b = vectors[i], vectors[j]
        normal = cross(a, b)
        coordinates = [(dot(a, p), dot(b, p), dot(normal, p)) for p in vectors]
        ordered = sorted(range(count), key=coordinates.__getitem__)
        rank = [0]*count
        for index, point in enumerate(ordered):
            rank[point] = index
        ranked_faces = []
        for u, v, w in faces:
            x, y, z = rank[u], rank[v], rank[w]
            ranked_faces.append(min((x, y, z), (y, z, x), (z, x, y)))
        topology = np.asarray(sorted(ranked_faces), dtype="<u4").tobytes()
        cloud = tuple(",".join(dyad(n, e*exponent) for n, e in zip(coordinates[i], (2, 2, 3), strict=True))
                      for i in ordered)
        digest = hashlib.sha256(f"{count}/{len(faces)}/{'/'.join(gram)}\n".encode())
        digest.update(("\n".join(cloud)+"\n").encode())
        digest.update(topology)
        fingerprint = digest.hexdigest()
        if winner is None or fingerprint < winner.fingerprint:
            av, bv = (tuple(Q(x, denominator) for x in v) for v in (a, b))
            winner = Identity(fingerprint, count, len(faces), len(frames),
                              (av, bv, cross(av, bv)), center, cloud, topology)
    return winner


def witness(a, b):
    assert a.fingerprint == b.fingerprint and a.cloud == b.cloud and a.topology == b.topology
    frame = a.frame
    determinant = dot(frame[0], cross(frame[1], frame[2]))
    dual = [tuple(x/determinant for x in cross(frame[i], frame[j])) for i, j in ((1, 2), (2, 0), (0, 1))]
    matrix = tuple(tuple(sum(b.frame[k][i]*dual[k][j] for k in range(3)) for j in range(3)) for i in range(3))
    assert tuple(dot(row, col) for row in matrix for col in matrix) == (1,0,0,0,1,0,0,0,1)
    assert dot(matrix[0], cross(matrix[1], matrix[2])) == 1
    translation = tuple(y-dot(row, a.center) for row, y in zip(matrix, b.center, strict=True))
    return matrix, translation


def encode_witness(a, b):
    matrix, translation = witness(a, b)
    return {"rotation": [list(map(str, row)) for row in matrix],
            "translation": list(map(str, translation))}


def self_test():
    points = np.array([[0,0,0], [5,0,0], [0,10,0], [0,0,15], [5,5,5]], dtype=float)
    faces = [(0,1,2), (0,3,1), (0,2,3), (1,3,4), (0,1,2)]
    identity = canonical(points, faces)
    rotations = [
        (np.array([[1,0,0], [0,1,0], [0,0,1]]), 1),
        (np.array([[0,-1,0], [1,0,0], [0,0,1]]), 1),
        (np.array([[3,-4,0], [4,3,0], [0,0,5]]), 5),
    ]
    generator = np.random.default_rng(108)
    positives = 0
    for q, (numerator, denominator) in enumerate(rotations):
        shift = np.array([2**20, -35, 175], dtype=float)*(q+1)/2
        product = points.astype(int) @ numerator.T
        assert not (product % denominator).any()
        moved = product//denominator + shift
        order = generator.permutation(len(points))
        inverse = np.argsort(order)
        reshuffled = [(inverse[b], inverse[c], inverse[a]) for a, b, c in reversed(faces)]
        other = canonical(np.vstack([moved[order], [999, 4, 17]]), reshuffled)
        assert other.fingerprint == identity.fingerprint
        r, t = witness(identity, other)
        assert [[float(x) for x in row] for row in r] == (numerator/denominator).tolist()
        assert list(map(float, t)) == shift.tolist()
        positives += 1
    cube = np.array(list(np.ndindex(2, 2, 2)), dtype=float)
    symmetric_faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5)]
    c1 = canonical(cube, symmetric_faces)
    c2 = canonical(cube @ rotations[1][0].T, symmetric_faces[::-1])
    assert c1.ties > 1 and c1.fingerprint == c2.fingerprint
    witness(c1, c2)
    moved = points.copy()
    moved[4, 0] += 2**-10
    theta = .314159265
    oblique = np.array([[math.cos(theta), -math.sin(theta), 0],
                        [math.sin(theta), math.cos(theta), 0], [0, 0, 1]])
    negatives = {
        "deformed": canonical(moved, faces),
        "reflected": canonical(points*[-1, 1, 1], faces),
        "face_winding_changed": canonical(points, [tuple(reversed(faces[0])), *faces[1:]]),
        "duplicate_removed": canonical(points, faces[:-1]),
        "rounded_oblique_rotation": canonical((points @ oblique.T).astype(np.float32), faces),
    }
    assert all(candidate.fingerprint != identity.fingerprint for candidate in negatives.values())
    return {"rigid_positives": positives+1, "negative_cases": list(negatives), "symmetry_ties": c1.ties}


def corpus(inventory, root, parse_obj):
    representatives = {}
    rows = []
    duplicates = []
    sizes = Counter()
    for export, source in inventory:
        points, faces = parse_obj(root / source["obj"])
        assert len(points) == source["manifest_vertices"] and len(faces) == source["manifest_faces"]
        identity = canonical(points, faces)
        i = export["id"]
        sizes[identity.vertices, identity.faces] += 1
        rows.append({"id": i, "kind": export["kind"], "fingerprint": identity.fingerprint,
                     "vertices": identity.vertices, "faces": identity.faces, "tied_frames": identity.ties})
        if identity.fingerprint in representatives:
            previous, original = representatives[identity.fingerprint]
            duplicates.append({"reference": previous, "other": i, **encode_witness(original, identity)})
        else:
            representatives[identity.fingerprint] = (i, identity)
        print("identity", i, identity.vertices, identity.faces, identity.ties, flush=True)
    return {"by_export": rows, "groups": len(representatives), "certificates": duplicates,
            "same_size_pairs": sum(n*(n-1)//2 for n in sizes.values())}
