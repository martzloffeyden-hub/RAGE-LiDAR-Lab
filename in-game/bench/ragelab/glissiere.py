"""E10b : recherche automatique d'une vraie glissiere d'autoroute (collision de carte) et frolement a haute vitesse.
Une glissiere = obstacle touche a 0,5 m du sol mais pas a 1,6 m, normale quasi horizontale, a distance laterale
stable (ecart-type < 0,35 m) sur au moins 160 m de route droite et plate."""
import math

import numpy as np

from .experiments import experiment
from .mailbox import fetch_run
from .session import CONFIRMED, OPEN, REFUTED
from . import vitesse_exp as V

# Points d'autoroute, depart de la recherche.
SITES = [(2672.80, 4915.60), (-2470.34, -217.65), (1584.56, 6410.63), (-785.07, 5483.90), (2115.15, 2671.62),
         (1465.37, 779.07), (1618.69, -957.07), (2536.28, 467.63)]


def scan(s, xy, span=100.0, step=10.0, reach=14.0):
    s.call("teleport", pos=[xy[0], xy[1], 200.0], timeout_ticks=1500, settle_ticks=20, snap_ground=True, freeze=True)
    node = s.call("road_node", pos=[xy[0], xy[1], 100.0], node_type=1)
    if not node.get("found"):
        return None
    c = np.array(node["pos"])
    s.call("teleport", pos=[c[0], c[1], c[2] + 2.0], timeout_ticks=1500, settle_ticks=20, snap_ground=True, freeze=True)
    h = node["heading"]
    d, e = V.unit(h), V.unit(h - 90)
    pts = [c + d * k for k in np.arange(-span, span + 0.1, step)]
    rays = [{"from": [p[0], p[1], p[2] + 30], "to": [p[0], p[1], p[2] - 30]} for p in pts]
    gz = s.call("rays", rays=rays, mode="sync", flags=17, timeout=60)["results"]
    ground = [r["pos"][2] if r["hit"] else float("nan") for r in gz]
    lat_rays, meta = [], []
    for i, p in enumerate(pts):
        z = ground[i]
        if z != z:
            continue
        for side in (1, -1):
            for hgt in (0.5, 1.6):
                a = np.array([p[0], p[1], z + hgt])
                lat_rays.append({"from": list(a), "to": list(a + e * side * reach)})
                meta.append((i, side, hgt))
    res = s.call("rays", rays=lat_rays, mode="sync", flags=17, timeout=60)["results"]
    hits = {}
    for (i, side, hgt), r in zip(meta, res):
        if r["hit"]:
            dist = float(np.dot(np.array(r["pos"]) - np.array([pts[i][0], pts[i][1], r["pos"][2]]), e * side))
            hits[(i, side, hgt)] = (dist, r["normal"])
    best = None
    for side in (1, -1):
        dl = []
        for i in range(len(pts)):
            lo, hi = hits.get((i, side, 0.5)), hits.get((i, side, 1.6))
            if lo and abs(lo[1][2]) < 0.35 and (not hi or hi[0] > lo[0] + 1.0):
                dl.append(lo[0])
            else:
                dl.append(float("nan"))
        ok = [x for x in dl if x == x]
        flat = np.nanmax(ground) - np.nanmin(ground) if any(g == g for g in ground) else 99
        if len(ok) >= 17 and np.std(ok) < 0.35 and flat < 3.0:
            cand = {"side": side, "dist": float(np.median(ok)), "std": float(np.std(ok)), "n": len(ok), "flat": float(flat)}
            if best is None or cand["n"] > best["n"]:
                best = cand
    return {"node": node, "heading": h, "ground_mid": ground[len(ground) // 2], "rail": best,
            "ground_span": float(np.nanmax(ground) - np.nanmin(ground))}


@experiment
def glissiere(s, reps=1, params=None):
    """E10b vraie glissiere d'autoroute : recherche automatique puis frolements A/B (Elan off/on), joueur au volant."""
    p = params or {}
    s.call("scene", lock=True, population_off=True, wanted_off=True, invincible=True, weather="EXTRASUNNY")
    found = None
    if p.get("rail"):
        # glissiere designee apres diagnostic : {"site":[x,y], "side":+-1, "dist":m, "s":m le long de la route}
        rr = p["rail"]
        node = s.call("road_node", pos=[rr["site"][0], rr["site"][1], 100.0], node_type=1)
        cc = node["pos"]
        s.call("teleport", pos=[cc[0], cc[1], cc[2] + 2.0], timeout_ticks=1500, settle_ticks=20, snap_ground=True, freeze=True)
        g0 = s.call("rays", rays=[{"from": [cc[0], cc[1], cc[2] + 30], "to": [cc[0], cc[1], cc[2] - 30]}], mode="sync", flags=17)["results"][0]
        found = {"node": node, "heading": node["heading"], "ground_mid": g0["pos"][2], "ground_span": 0.2,
                 "rail": {"side": rr["side"], "dist": rr["dist"], "s": rr.get("s", 0.0), "designee": True}}
    for xy in ([] if found else p.get("sites", SITES)):
        r = scan(s, xy)
        s.log("releve %s -> %s" % (xy, None if r is None else {k: r[k] for k in ("heading", "rail", "ground_span")}))
        if r and r["rail"]:
            found = r
            break
    if not found:
        s.hypothesis("H10.9", "Une vraie glissiere droite est trouvee automatiquement", REFUTED, {"sites": p.get("sites", SITES)})
        return {}
    h, rail = found["heading"], found["rail"]
    side = rail["side"]
    # repere : d le long de la route, e vers la glissiere
    d = V.unit(h)
    e = V.unit(h - 90) * side
    c = np.array(found["node"]["pos"]) + V.unit(h) * rail.get("s", 0.0)
    out = {"glissiere": found, "essais": {}}
    model = p.get("model", "adder")
    for rep in range(reps or 1):
        for v_kmh, th, elan in p.get("plan", [(300, 3, "off"), (300, 3, "on"), (500, 3, "off"), (500, 3, "on")]):
            v = v_kmh / 3.6
            s_c = max(60.0, v * 0.6)
            st = math.sin(math.radians(th))
            lw = V.HALF_W + V.HALF_L * st + s_c * st
            start = c - d * (s_c * math.cos(math.radians(th))) + e * (rail["dist"] - lw)
            heading = h - th * side
            mover = {"kind": "vehicle", "model": model, "pos": [start[0], start[1], found["ground_mid"] + 1.0], "rot": [0, 0, heading]}
            args = dict(entities=[mover], mover=0, speed_kmh=v_kmh, release_at=s_c - max(8.0, v * 0.12), time_scale=1.0,
                        settle_ticks=45, record_ticks=40, approach_ticks=600, player_drives=True, elan=elan,
                        tag="glissiere_%d_%d_%s_r%d" % (v_kmh, th, elan, rep))
            r = s.c.run("hs_crash", timeout=240, **args)
            dest = s.dir / "raw" / r["run_dir"].replace("\\", "/").split("/")[-1]
            fetch_run(r, dest)
            r["time_scale"] = 1.0
            geo = {"d": d, "e": e, "lw": lw}
            a = V.analyse_run(V.series(dest), geo, r, "mur")
            a.update(kmh=v_kmh, angle=th, elan=elan, raw=dest.name)
            out["essais"][args["tag"]] = a
            s.log("%s -> v=%s ret_t=%s" % (args["tag"], a.get("vitesse_avant_kmh"), a.get("retention_t")))
            s.c.run("delete", timeout=30)
            s.c.run("wait", ticks=15, timeout=30)
    s.measures["glissiere"] = out
    def r5(t):
        return ((out["essais"].get(t) or {}).get("retention_t") or {}).get(5)
    tags = out["essais"].keys()
    on = [r5(t) for t in tags if "_on_" in t and r5(t) is not None]
    off = [r5(t) for t in tags if "_off_" in t and r5(t) is not None]
    s.hypothesis("H10.9", "Sur une vraie glissiere, Elan V supprime l'arret (retention tangentielle a 5 ticks >= 0,85)",
                 CONFIRMED if on and min(on) >= 0.85 else (OPEN if not on else REFUTED), {"on": on, "off": off})
    return out
