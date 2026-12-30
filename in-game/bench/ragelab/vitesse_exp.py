"""E10 Chocs a tres haute vitesse : frolement d'un mur et choc entre voitures de 100 a 600 km/h, avec bras ralenti
(SET_TIME_SCALE) pour separer un effet de vitesse d'un effet de pas de simulation.

Borne de Coulomb genereuse : un contact ne peut retirer a la vitesse
tangentielle plus que mu (1 + e) |v_n| avec mu = 1,0 et e = 0,6, soit 1,6 |v_n|.
"""
import math
from pathlib import Path

import numpy as np

from .experiments import experiment, fnum, rows
from .mailbox import fetch_run
from .session import CONFIRMED, OPEN, REFUTED

MU_MAX, E_MAX = 1.0, 0.6
HALF_W, HALF_L = 1.0, 2.3


def unit(h):
    r = math.radians(h)
    return np.array([-math.sin(r), math.cos(r), 0.0])


def survey(s, g, max_len=700.0):
    """Choisit le cap le plus long, plat et degage autour du site (rayons synchrones horizontaux et verticaux)."""
    rays, meta = [], []
    for h in range(0, 360, 10):
        d = unit(h)
        a = np.array(g) + [0, 0, -0.2]
        rays.append({"from": list(a), "to": list(a + d * max_len)})
        meta.append(("h", h, 0))
        for k in range(1, int(max_len // 25)):
            p = np.array(g) + d * (25 * k)
            rays.append({"from": [p[0], p[1], g[2] + 40], "to": [p[0], p[1], g[2] - 40]})
            meta.append(("v", h, 25 * k))
    res = s.call("rays", rays=rays, mode="sync", timeout=120)["results"]
    free, prof = {}, {}
    for (kind, h, dist), r in zip(meta, res):
        if kind == "h":
            free[h] = math.dist(r["pos"][:2], g[:2]) if r["hit"] else max_len
        else:
            prof.setdefault(h, []).append((dist, r["pos"][2] if r["hit"] else float("nan")))
    best = None
    for h in free:
        zs = [z for dist, z in prof[h] if dist <= free[h]]
        if not zs or any(z != z for z in zs):
            continue
        flat = max(abs(z - (g[2] - 1.0)) for z in zs)
        score = free[h] if flat < 0.8 else 0
        if best is None or score > best[1]:
            best = (h, score, flat)
    return {"cap": best[0], "libre_m": best[1], "ecart_sol_m": round(best[2], 3), "tous": free}


def wall_scene(g, h, v_kmh, theta, model, ts, wall_model, zg):
    """zg = cote du sol MESUREE par rayon vertical (le pied du conteneur est a son origine)."""
    v = v_kmh / 3.6
    d, e = unit(h), unit(h - 90)
    s_c = max(60.0, v * 0.6)
    st = math.sin(math.radians(theta))
    lw = HALF_W + HALF_L * st + s_c * st
    y_c = s_c * math.cos(math.radians(theta))
    start = np.array(g) + d * (y_c - 30.0 + 6.1) + e * (lw + 1.32)  # conteneur : 12,2 x 2,64 m, long selon Y local
    mover = {"kind": "vehicle", "model": model, "pos": list(np.array(g)), "rot": [0, 0, h - theta]}
    wall = {"model": wall_model, "start": [start[0], start[1], zg], "heading": h, "count": 14, "overlap": 0.05, "along_y": True}
    return dict(entities=[mover], wall=wall, mover=0, speed_kmh=v_kmh, release_at=s_c - max(8.0, v * 0.12),
                time_scale=ts, settle_ticks=45, record_ticks=40, approach_ticks=600), {"lw": lw, "d": d, "e": e}


def ground_scene(g, h, v_kmh, model, ts):
    """Temoin sans obstacle : meme lancement, la voiture roule librement sur la piste."""
    v = v_kmh / 3.6
    mover = {"kind": "vehicle", "model": model, "pos": list(np.array(g)), "rot": [0, 0, h]}
    return dict(entities=[mover], mover=0, speed_kmh=v_kmh, release_at=max(40.0, v * 0.5), time_scale=ts,
                settle_ticks=45, record_ticks=60, approach_ticks=600), {"d": unit(h), "e": unit(h - 90)}


def analyse_ground(st, geo, res):
    """Avance par tick rapportee a v.dt : un blocage est un tick ou la voiture avance < 30 % de l'attendu."""
    d = geo["d"]
    out = {"vitesse_lacher_kmh": round(res.get("release_speed", 0) * 3.6, 1)}
    ratios, events = [], []
    for i in range(1, len(st)):
        a, b = st[i - 1], st[i]
        if a["phase"] == "approach" and b["phase"] == "approach":
            pass
        adv = (b["px"] - a["px"]) * d[0] + (b["py"] - a["py"]) * d[1]
        exp = (a["vx"] * d[0] + a["vy"] * d[1]) * b["frame_time"]
        ratio = adv / exp if abs(exp) > 0.05 else float("nan")
        ratios.append((b["phase"], ratio))
        dv = math.hypot(b["vx"], b["vy"]) - math.hypot(a["vx"], a["vy"])
        if (ratio == ratio and ratio < 0.3) or dv < -5.0:
            events.append({"t": int(b["tick"]), "ph": b["phase"][0], "avance_sur_attendu": round(ratio, 3), "dv": round(dv, 2),
                           "v_kmh": round(math.hypot(a["vx"], a["vy"]) * 3.6, 1), "n": [round(b["nx"], 2), round(b["ny"], 2), round(b["nz"], 2)],
                           "z": round(b["pz"], 2), "hag": round(b["hag"], 2), "roues": int(b["wheels"])})
    fr = [r for ph, r in ratios if ph == "free" and r == r]
    ap = [r for ph, r in ratios if ph == "approach" and r == r]
    out["avance_mediane_libre"] = round(float(np.median(fr)), 3) if fr else None
    out["avance_mediane_forcee"] = round(float(np.median(ap)), 3) if ap else None
    out["blocages"] = events
    free = [r for r in st if r["phase"] == "free"]
    if free:
        out["vitesse_fin_kmh"] = round(math.hypot(free[-1]["vx"], free[-1]["vy"]) * 3.6, 1)
    return out


def car_scene(g, h, v_kmh, kind, model, other_model, ts, frozen=False, sleep=False, driving=False):
    v = v_kmh / 3.6
    d, e = unit(h), unit(h - 90)
    lat = {"arriere": 0.0, "decale": 1.0, "frole": 1.9}[kind]
    gap = max(60.0, v * 0.6)
    o = np.array(g) + d * gap + e * lat
    mover = {"kind": "vehicle", "model": model, "pos": list(np.array(g)), "rot": [0, 0, h]}
    other = {"kind": "vehicle", "model": other_model, "pos": list(o), "rot": [0, 0, h]}
    if frozen:
        other["frozen"] = True
    args = dict(entities=[mover, other], mover=0, other=1, speed_kmh=v_kmh, release_gap=max(8.0, v * 0.12),
                time_scale=ts, settle_ticks=300 if sleep else 45, record_ticks=40, approach_ticks=600)
    if driving:
        args.update(other_driver="a_m_y_business_01", other_speed=25.0)
    return args, {"lat": lat, "d": d, "e": e}


def series(raw):
    st = rows(raw / "hs.csv")
    for r in st:
        for k in r:
            if k != "phase":
                r[k] = fnum(r[k])
    return st


def contact_index(st, r0):
    for i in range(max(r0 + 1, 1), len(st)):
        a, b = st[i - 1], st[i]
        dv = math.dist([a["vx"], a["vy"], a["vz"]], [b["vx"], b["vy"], b["vz"]])
        lateral = b["collided"] == 1 and abs(b["nz"]) < 0.7 and (b["nx"] or b["ny"])
        if dv > 3.0 or lateral:
            return i
    return None


def analyse_run(st, geo, res, kind):
    r0 = next((i for i, r in enumerate(st) if r["phase"] == "free"), None)
    out = {"vitesse_lacher_kmh": round(res.get("release_speed", 0) * 3.6, 1)}
    if r0 is None:
        out["contact"] = False
        return out
    ci = contact_index(st, r0)
    if ci is None:
        out["contact"] = False
        return out
    d, e = geo["d"], geo["e"]
    pre = st[ci - 1]
    vp = np.array([pre["vx"], pre["vy"], pre["vz"]])
    base = [math.dist([st[i - 1]["vx"], st[i - 1]["vy"]], [st[i]["vx"], st[i]["vy"]]) for i in range(r0 + 1, ci)]
    out.update(contact=True, ticks_libres_avant=ci - r0, derive_libre_ms_par_tick=round(float(np.median(base)), 3) if base else None,
               image_ms=round(st[ci]["frame_time"] * 1000, 2), vitesse_avant_kmh=round(float(np.linalg.norm(vp)) * 3.6, 1),
               dt_x_v_m=round(st[ci]["frame_time"] * float(np.linalg.norm(vp)) * res.get("time_scale", 1.0), 3))
    n_eng = np.array([st[ci]["nx"], st[ci]["ny"], st[ci]["nz"]])
    post = {}
    for k in (1, 2, 3, 5, 10, 20):
        j = ci - 1 + k
        if j < len(st):
            post[k] = np.array([st[j]["vx"], st[j]["vy"], st[j]["vz"]])
    if kind == "mur":
        nt = -e  # normale du mur vers la voiture
        vt0, vn0 = float(vp @ d), float(vp @ nt)
        bound = (1 + E_MAX) * MU_MAX * abs(min(0.0, vn0))
        out["v_t_avant"] = round(vt0, 2)
        out["v_n_avant"] = round(vn0, 2)
        out["borne_coulomb_dv_t"] = round(bound, 2)
        out["retention_t"] = {k: round(float(v @ d) / vt0, 4) for k, v in post.items()}
        out["perte_t_ms"] = {k: round(vt0 - float(v @ d), 2) for k, v in post.items()}
        out["exces_sur_borne_ms"] = {k: round(vt0 - float(v @ d) - bound, 2) for k, v in post.items()}
        out["v_n_apres"] = {k: round(float(v @ nt), 2) for k, v in post.items()}
        if np.linalg.norm(n_eng) > 0.1:
            nn = n_eng / np.linalg.norm(n_eng)
            out["normale_moteur"] = [round(float(x), 3) for x in nn]
            out["angle_normale_vraie_deg"] = round(math.degrees(math.acos(max(-1, min(1, float(nn @ nt))))), 1)
            out["normale_contre_marche"] = round(float(nn @ -d), 3)
    else:
        m1, m2 = res.get("mover_mass", -1), res.get("other_mass", -1)
        o_pre = np.array([pre["o_vx"], pre["o_vy"], pre["o_vz"]])
        p0 = m1 * float(vp @ d) + m2 * float(o_pre @ d)
        vc = p0 / (m1 + m2)
        out.update(masses=[m1, m2], v1_avant=round(float(vp @ d), 2), v2_avant=round(float(o_pre @ d), 2),
                   v_commune_inelastique=round(vc, 2), autre_dummy=int(pre["o_dummy"] or 0))
        o_post = {}
        for k in post:
            j = ci - 1 + k
            o_post[k] = np.array([st[j]["o_vx"], st[j]["o_vy"], st[j]["o_vz"]])
        out["v1_apres"] = {k: round(float(post[k] @ d), 2) for k in post}
        out["v2_apres"] = {k: round(float(o_post[k] @ d), 2) for k in post}
        out["conservation_qdm"] = {k: round((m1 * float(post[k] @ d) + m2 * float(o_post[k] @ d)) / p0, 4) for k in post} if p0 else None
        out["retention_1"] = {k: round(float(post[k] @ d) / float(vp @ d), 4) for k in post}
        out["retention_1_inelastique_ideale"] = round(vc / float(vp @ d), 4)
        if np.linalg.norm(n_eng) > 0.1:
            nn = n_eng / np.linalg.norm(n_eng)
            out["normale_moteur"] = [round(float(x), 3) for x in nn]
    out["trace"] = [{"t": int(r["tick"]), "ph": r["phase"][0], "v": round(math.hypot(r["vx"], r["vy"]) * 3.6, 1),
                     "c": int(r["collided"]), "n": [round(r["nx"], 2), round(r["ny"], 2), round(r["nz"], 2)],
                     "dt": round(r["frame_time"] * 1000, 1)} for r in st[max(0, ci - 3): ci + 8]]
    return out


DEFAULT_PLAN = (
    [("mur", v, th, 1.0) for th in (3, 10) for v in (100, 200, 300, 400, 500, 600)]
    + [("mur", 500, 3, 0.2), ("mur", 600, 3, 0.2), ("mur", 100, 3, 0.2)]
    + [("arriere", v, 0, 1.0) for v in (100, 300, 500)]
    + [("decale", v, 0, 1.0) for v in (100, 300, 500)]
    + [("frole", v, 0, 1.0) for v in (100, 300, 500)]
    + [("arriere", 500, 0, 0.2), ("arriere_fige", 300, 0, 1.0), ("arriere_dort", 500, 0, 1.0), ("arriere_roule", 500, 0, 1.0)]
)


@experiment
def vitesse_choc(s, reps=1, params=None):
    """E10 chocs a tres haute vitesse : frolement de mur et chocs entre voitures, 100-600 km/h, bras ralenti."""
    p = params or {}
    tp = s.prepare(p.get("site", "lsia"))
    g = tp["player"]["pos"]
    sv = p.get("cap")
    if sv is None:
        sv = survey(s, g)
        s.log("releve du site : %r" % {k: v for k, v in sv.items() if k != "tous"})
        h = sv["cap"]
    else:
        h = sv
    model, other_model = p.get("model", "adder"), p.get("other_model", "asea")
    gr = s.call("rays", rays=[{"from": [g[0], g[1], g[2] + 5], "to": [g[0], g[1], g[2] - 10]}], mode="sync", timeout=60)["results"][0]
    zg = gr["pos"][2] if gr["hit"] else g[2] - 1.0
    s.log("sol mesure z=%.3f (joueur z=%.3f, impact=%s)" % (zg, g[2], gr["hit"]))
    wall_model = p.get("wall_model", "prop_container_01a")
    plan = [tuple(x) for x in p.get("plan", DEFAULT_PLAN)]
    out = {"site": g, "cap": h, "releve": sv, "sol_z": zg, "essais": {}}
    for rep in range(reps or 1):
        for kind, v, th, ts in plan:
            tag = "%s_%d_%s_ts%s_r%d" % (kind, v, th, ts, rep)
            if kind == "mur":
                args, geo = wall_scene(g, h, v, th, model, ts, wall_model, zg)
            elif kind == "sol":
                args, geo = ground_scene(g, h, v, model, ts)
            else:
                base = kind.split("_")[0]
                args, geo = car_scene(g, h, v, base, model, other_model, ts, frozen=kind.endswith("fige"),
                                      sleep=kind.endswith("dort"), driving=kind.endswith("roule"))
            if p.get("max_speed"):
                args["max_speed"] = p["max_speed"]
            for key in ("fix_at_free_tick", "fix_native", "fix_on_contact", "elan", "mover_driver", "other_driver", "other_task"):
                if key in p:
                    args[key] = p[key]
            if p.get("menyoo"):
                args["menyoo"] = p["menyoo"]
            if "player_drives" in p:
                args["player_drives"] = p["player_drives"]
            args["tag"] = tag
            try:
                r = s.c.run("hs_crash", timeout=240, **args)
            except Exception as ex:  # noqa: BLE001
                s.log("%s : %r" % (tag, ex))
                out["essais"][tag] = {"erreur": repr(ex)}
                s.c.run("delete", timeout=30)
                continue
            dest = s.dir / "raw" / Path(r["run_dir"]).name
            fetch_run(r, dest)
            r["time_scale"] = ts
            a = analyse_ground(series(dest), geo, r) if kind == "sol" else analyse_run(series(dest), geo, r, "mur" if kind == "mur" else "voiture")
            a.update(type=kind, kmh=v, angle=th, time_scale=ts, raw=dest.name)
            out["essais"][tag] = a
            s.log("%s -> %s" % (tag, {k: a.get(k) for k in ("avance_mediane_libre", "avance_mediane_forcee", "vitesse_fin_kmh", "vitesse_avant_kmh", "retention_t", "retention_1", "exces_sur_borne_ms", "conservation_qdm", "angle_normale_vraie_deg")}))
            s.c.run("delete", timeout=30)
            s.c.run("wait", ticks=15, timeout=30)
    s.measures["vitesse"] = out
    verdicts(s, out["essais"])
    return out


def verdicts(s, ess):
    murs = {k: v for k, v in ess.items() if v.get("type") == "mur" and v.get("contact")}

    def ret(v, k=3):
        return (v.get("retention_t") or {}).get(k)
    tab = {k: {"kmh": v["vitesse_avant_kmh"], "ret3": ret(v), "exces3": (v.get("exces_sur_borne_ms") or {}).get(3), "dtv": v["dt_x_v_m"]} for k, v in murs.items()}
    anormal = {k: t for k, t in tab.items() if t["exces3"] is not None and t["exces3"] > 2.0}
    s.hypothesis("H10.1", "Un frolement de mur retire plus de vitesse tangentielle que la borne de Coulomb (mu=1, e=0,6) au-dela d'une certaine vitesse",
                 CONFIRMED if anormal else (REFUTED if tab else OPEN), {"essais": tab, "anormaux": sorted(anormal)})
    slow = {k: t for k, t in tab.items() if "_ts0.2_" in k}
    if slow:
        s.hypothesis("H10.2", "La perte anormale depend du deplacement par pas (v x dt), pas de la vitesse : le bras ralenti x0,2 la supprime",
                     OPEN, {"ralenti": slow, "note": "verdict pose a la lecture, voir analyse"})
    voit = {k: v for k, v in ess.items() if v.get("type") not in (None, "mur") and v.get("contact")}
    q = {k: {"kmh": v["vitesse_avant_kmh"], "qdm3": (v.get("conservation_qdm") or {}).get(3), "ret3": (v.get("retention_1") or {}).get(3),
             "ideal": v.get("retention_1_inelastique_ideale"), "dummy": v.get("autre_dummy")} for k, v in voit.items()}
    if q:
        bad = {k: t for k, t in q.items() if t["qdm3"] is not None and t["qdm3"] < 0.8 and "fige" not in k}
        s.hypothesis("H10.4", "Choc entre voitures : la quantite de mouvement totale n'est pas conservee (< 80 % trois ticks apres)",
                     CONFIRMED if bad else REFUTED, {"essais": q, "pertes": sorted(bad)})
