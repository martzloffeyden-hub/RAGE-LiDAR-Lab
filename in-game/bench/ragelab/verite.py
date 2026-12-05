"""E4b Controle de verite : la geometrie existe-t-elle aux points jamais touches depuis le centre ?"""
import json
import math

from .experiments import experiment
from .session import CONFIRMED, OPEN, REFUTED, SITES


@experiment
def verite_portee(s, reps=1, params=None):
    """E4b Verite terrain : collision presente sur place mais absente vue du centre => rayon de streaming borne."""
    p = params or {}
    site = p.get("site", "desert")
    C = SITES[site]
    radii = p.get("radii", [700, 1000])
    az = p.get("azimuths", [0, 4, 8, 12])
    out = []
    s.prepare(site)
    def ray(x, y):
        return {"from": [x, y, 600.0], "to": [x, y, -250.0], "flags": 1}
    pts = []
    for r in radii:
        for a in az:
            ang = 2 * math.pi * (a + 0.5 * (radii.index(r) % 2)) / 16
            pts.append((r, a, C[0] + r * math.cos(ang), C[1] + r * math.sin(ang)))
    centre = s.call("rays", rays=[ray(x, y) for _, _, x, y in pts], mode="sync")["results"]
    for (r, a, x, y), rc in zip(pts, centre):
        tp = s.call("teleport", pos=[x, y, 300.0], timeout_ticks=900, settle_ticks=20, snap_ground=True)
        sur = s.call("rays", rays=[ray(x, y)], mode="sync")["results"][0]
        out.append({"rayon": r, "azimut": a, "x": x, "y": y, "depuis_centre": bool(rc["hit"]), "sur_place": bool(sur["hit"]),
                    "z_sur_place": sur["pos"][2] if sur["hit"] else None, "sol_trouve": tp["ground_found"]})
    s.prepare(site)
    s.measures["verite"] = out
    exists = [o for o in out if o["sur_place"]]
    missing = [o for o in exists if not o["depuis_centre"]]
    s.hypothesis("H4.5-%s" % site, "Aux rayons %s m, une geometrie existe sur place mais n'est pas intersectee depuis le centre (collision non chargee a distance)" % radii,
                 CONFIRMED if exists and len(missing) == len(exists) else (REFUTED if exists and not missing else OPEN),
                 {"points": len(out), "geometrie_sur_place": len(exists), "absente_depuis_centre": len(missing)})
    return out
