"""Protocoles experimentaux, analyses et verdicts.

Chaque experience prend une Session, prepare la scene, appelle l'agent, rapatrie les CSV bruts, analyse
et enregistre des hypotheses avec un verdict (CONFIRMEE / REFUTEE / NON TRANCHEE) et leurs preuves chiffrees.
"""
import csv
import json
import math
import time
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from . import game
from .session import CONFIRMED, OPEN, REFUTED, SITES, Session
from .stats import bootstrap_ci, linfit, quantiles, wilson

REGISTRY = {}


def experiment(fn):
    REGISTRY[fn.__name__] = fn
    return fn


def rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def fnum(x, default=float("nan")):
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


# ---------------------------------------------------------------------------------------------
# E0 - horloge et integrite
# ---------------------------------------------------------------------------------------------
@experiment
def horloge(s, reps=1, params=None):
    """E0 Horloge : relation tick de script / image RAGE / temps de jeu / hote."""
    p = params or {}
    out = []
    for r in range(reps or 1):
        res = s.call("clock", ticks=p.get("ticks", 600), tag="clock_%d" % r)
        R = rows(Path(res["local_dir"]) / "clock.csv")
        fr = np.array([int(x["frame"]) for x in R])
        nf = np.array([int(x["native_frame"]) for x in R])
        gm = np.array([int(x["game_ms"]) for x in R])
        q = np.array([int(x["qpc"]) for x in R], dtype=float)
        hz = float(s.env["agent_env"]["qpc_hz"]) if hasattr(s, "env") else 1e7
        dfr = np.diff(fr)
        dt_host = np.diff(q) / hz * 1000
        dt_game = np.diff(gm)
        ft = np.array([fnum(x["last_frame_time"]) for x in R]) * 1000
        out.append({
            "ticks": len(R),
            "frames_per_tick": dict(Counter(dfr.tolist())),
            "frame_eq_native": bool((fr == nf).all()),
            "host_ms": quantiles(dt_host),
            "game_ms": quantiles(dt_game),
            "last_frame_time_ms": quantiles(ft),
            "game_vs_host_ms_median_abs": float(np.median(np.abs(dt_game - dt_host))),
        })
    s.measures["horloge"] = out
    one = all(set(o["frames_per_tick"].keys()) == {1} for o in out)
    n = sum(o["ticks"] - 1 for o in out)
    s.hypothesis("H0.1", "Un tick de script SHVDN correspond exactement a une image RAGE (Game.FrameCount +1 par tick)",
                 CONFIRMED if one else REFUTED, {"ticks": n, "increments": [o["frames_per_tick"] for o in out]})
    return out


# ---------------------------------------------------------------------------------------------
# E1 - admission, latence et rejet des requetes de forme asynchrones
# ---------------------------------------------------------------------------------------------
ADMISSION_ARMS = {
    # bras : (steps, first_poll_age, poll_every, ticks, order, ray_kind)
    "rafale64": ([{"t": 0, "async": 64}], 1, 1, 1, "poll_first", "ground"),
    "rafale256": ([{"t": 0, "async": 256}], 1, 1, 1, "poll_first", "ground"),
    "rafale64_ciel": ([{"t": 0, "async": 64}], 1, 1, 1, "poll_first", "sky"),
    "dix_par_tick_sans_lecture": ([{"t": t, "async": 10} for t in range(6)], 8, 1, 6, "poll_first", "ground"),
    "dix_par_tick_lecture": ([{"t": t, "async": 10} for t in range(6)], 1, 1, 6, "poll_first", "ground"),
    "age0": ([{"t": 0, "async": 8}], 0, 1, 1, "issue_first", "ground"),
    "age1": ([{"t": 0, "async": 8}], 1, 1, 1, "poll_first", "ground"),
    "age2": ([{"t": 0, "async": 8}], 2, 1, 1, "poll_first", "ground"),
    "age3": ([{"t": 0, "async": 8}], 3, 1, 1, "poll_first", "ground"),
    "age5": ([{"t": 0, "async": 8}], 5, 1, 1, "poll_first", "ground"),
    "sync_apres_plein": ([{"t": 0, "async": 64, "sync": 8}], 1, 1, 1, "poll_first", "ground"),
    "soutenu16": ([{"t": t, "async": 16} for t in range(60)], 1, 1, 60, "poll_first", "ground"),
    "lecture_puis_emission": ([{"t": 0, "async": 64}, {"t": 1, "async": 64}, {"t": 2, "async": 64}], 1, 1, 3, "poll_first", "ground"),
    "sync_lus_64": ([{"t": 0, "sync": 64}], 1, 1, 1, "poll_first", "ground"),
    "sync_non_lus_20": ([{"t": 0, "sync": 20}], 1, 1, 1, "poll_first", "ground", False),
}


def _admission_load(d):
    req = rows(d / "requests.csv")
    fin = rows(d / "final.csv")
    polls = rows(d / "polls.csv")
    ticks = rows(d / "ticks.csv")
    return req, fin, polls, ticks


@experiment
def admission(s, reps=3, params=None):
    """E1 Admission asynchrone : plafond par image ou reserve, rejet des requetes non lues, latence."""
    p = params or {}
    s.prepare(p.get("site", "lsia"))
    arms = p.get("arms") or list(ADMISSION_ARMS)
    data = defaultdict(list)
    order = []
    for r in range(reps or 3):
        seq = arms if r % 2 == 0 else list(reversed(arms))
        for arm in seq:
            steps, fpa, pe, ticks, order_, kind = ADMISSION_ARMS[arm][:6]
            sync_read = ADMISSION_ARMS[arm][6] if len(ADMISSION_ARMS[arm]) > 6 else True
            res = s.call("shape_schedule", tag="%s_r%d" % (arm, r), steps=steps, first_poll_age=fpa, poll_every=pe,
                         ticks=ticks, order=order_, ray_kind=kind, flags=1, limit_age=40, sync_read=sync_read)
            data[arm].append(Path(res["local_dir"]))
            order.append(arm)
            s.call("wait", ticks=10)
    m = {}
    for arm, dirs in data.items():
        per = []
        for d in dirs:
            req, fin, polls, ticks = _admission_load(d)
            acc_by_tick = Counter()
            iss_by_tick = Counter()
            t_first = min(int(x["issue_tick"]) for x in req) if req else 0
            for x in req:
                if x["mode"] == "async":
                    iss_by_tick[int(x["issue_tick"]) - t_first] += 1
                    acc_by_tick[int(x["issue_tick"]) - t_first] += int(x["accepted"])
            finals = Counter((x["mode"], x["final"]) for x in fin)
            lat = [int(x["ready_age"]) for x in fin if x["mode"] == "async" and x["final"] == "ready"]
            first_status = Counter()
            seen = set()
            for x in polls:
                if x["id"] in seen:
                    continue
                seen.add(x["id"])
                first_status[(int(x["age"]), int(x["status"]))] += 1
            handles = [int(x["handle"]) for x in req if int(x["handle"]) != 0]
            per.append({
                "admis_par_tick": [acc_by_tick[t] for t in sorted(iss_by_tick)],
                "emis_par_tick": [iss_by_tick[t] for t in sorted(iss_by_tick)],
                "finals": {"%s:%s" % k: v for k, v in finals.items()},
                "latence_ready_ticks": dict(Counter(lat)),
                "premiere_lecture_(age,statut)": {"%d,%d" % k: v for k, v in first_status.items()},
                "handles_min_max": [min(handles), max(handles)] if handles else None,
                "handles_distincts": len(set(handles)),
            })
        m[arm] = per
    s.measures["admission"] = m
    s.measures["ordre"] = order

    def adm0(arm):
        return [x["admis_par_tick"][0] for x in m.get(arm, [])]

    a64, a256 = adm0("rafale64"), adm0("rafale256")
    if a64 and a256:
        cap = sorted(set(a64 + a256))
        s.hypothesis("H1.1", "Le moteur admet au plus 10 requetes asynchrones dans une meme image (rafales de 64 et 256)",
                     CONFIRMED if cap == [10] else REFUTED, {"admises_rafale64": a64, "admises_rafale256": a256})
    if "dix_par_tick_sans_lecture" in m and "dix_par_tick_lecture" in m:
        nolec = [x["admis_par_tick"] for x in m["dix_par_tick_sans_lecture"]]
        lec = [x["admis_par_tick"] for x in m["dix_par_tick_lecture"]]
        cap = max(max(v) for v in lec)
        # reserve : a t=1 les requetes de t=0 non lues occupent encore la reserve (0 admise), alors qu'avec
        # lecture la meme image admet de nouveau la capacite entiere ; quota par image : admissions egales dans les deux bras.
        pool = all(v[1] == 0 for v in nolec) and all(v[1] == cap for v in lec)
        perframe = all(v[1] == cap for v in nolec)
        verdict = CONFIRMED if pool else (REFUTED if perframe else OPEN)
        s.hypothesis("H1.2", "La limite est une reserve de requetes en vol (liberee par la lecture ou par la destruction apres une image non lue), pas un quota par image",
                     verdict, {"capacite": cap, "sans_lecture_admises_par_tick": nolec, "avec_lecture_admises_par_tick": lec})
    ages = {}
    for a in ("age0", "age1", "age2", "age3", "age5"):
        if a in m:
            c = Counter()
            for x in m[a]:
                for k, v in x["premiere_lecture_(age,statut)"].items():
                    c[k] += v
            ages[a] = dict(c)
    if ages:
        def frac(a, st):
            c = ages.get(a, {})
            tot = sum(c.values())
            k = sum(v for kk, v in c.items() if kk.endswith("," + str(st)))
            return k, tot
        k2, n2 = frac("age2", 0)
        k3, n3 = frac("age3", 0)
        k1, n1 = frac("age1", 2)
        discard = n2 > 0 and k2 == n2
        s.hypothesis("H1.3", "Une requete asynchrone non lue pendant une image est detruite (statut 0 a la premiere lecture a l'age >= 2)",
                     CONFIRMED if discard else (REFUTED if n2 and k2 == 0 else OPEN),
                     {"premieres_lectures": ages, "age1_pretes": [k1, n1], "age2_detruites": [k2, n2], "age3_detruites": [k3, n3]})
    if "sync_apres_plein" in m:
        acc = []
        for d in data["sync_apres_plein"]:
            req = rows(d / "requests.csv")
            acc.append(sum(int(x["accepted"]) for x in req if x["mode"] == "sync"))
        s.hypothesis("H1.4", "Les requetes synchrones restent admises quand la reserve asynchrone est pleine",
                     CONFIRMED if all(a == 8 for a in acc) else REFUTED, {"sync_admises_sur_8": acc})
    if "sync_lus_64" in m and "sync_non_lus_20" in m:
        lus, nonlus = [], []
        for d in data["sync_lus_64"]:
            lus.append(sum(int(x["accepted"]) for x in rows(d / "requests.csv")))
        for d in data["sync_non_lus_20"]:
            nonlus.append(sum(int(x["accepted"]) for x in rows(d / "requests.csv")))
        s.hypothesis("H1.6", "Une requete synchrone occupe la meme reserve tant qu'elle n'est pas lue (lue aussitot : pas de limite pratique)",
                     CONFIRMED if all(x == 64 for x in lus) and max(nonlus) < 20 else REFUTED,
                     {"sync_lus_admises_sur_64": lus, "sync_non_lus_admises_sur_20": nonlus})
    lat_all = Counter()
    for arm in ("rafale64", "rafale256", "soutenu16", "dix_par_tick_lecture"):
        for x in m.get(arm, []):
            for k, v in x["latence_ready_ticks"].items():
                lat_all[int(k)] += v
    if lat_all:
        n = sum(lat_all.values())
        k1 = lat_all.get(1, 0)
        s.hypothesis("H1.5", "Une requete asynchrone lue a chaque image est prete a l'age 1 (une image)",
                     CONFIRMED if k1 == n else (REFUTED if k1 / n < 0.95 else OPEN),
                     {"latences": dict(sorted(lat_all.items())), "n": n, "wilson_age1": wilson(k1, n)})
    if "soutenu16" in m:
        th = [np.mean(x["admis_par_tick"]) for x in m["soutenu16"]]
        s.measures["debit_soutenu_par_tick"] = th
    return m


# ---------------------------------------------------------------------------------------------
# E2 - age de la pose vue par les requetes de forme sur une cible en mouvement
# ---------------------------------------------------------------------------------------------
POSE_ARMS = {
    "statique": {"motion": "static"},
    "cinematique_approche": {"motion": "kinematic", "step_m": 0.25},
    "cinematique_eloigne": {"motion": "kinematic", "step_m": -0.25},
    "cinematique_sonde_avant": {"motion": "kinematic", "step_m": 0.25, "probe_before_move": True},
    "cinematique_libre": {"motion": "kinematic_free", "step_m": 0.25},
    "vitesse_8": {"motion": "velocity", "speed": 8.0},
    "vitesse_20": {"motion": "velocity", "speed": 20.0},
    "vitesse_m20": {"motion": "velocity", "speed": -20.0},
}

TARGETS = {
    "conteneur": {"kind": "prop", "model": "prop_container_01a", "dynamic": True},
    "benne": {"kind": "prop", "model": "prop_dumpster_01a", "dynamic": True},
    "voiture": {"kind": "vehicle", "model": "blista"},
    "camion": {"kind": "vehicle", "model": "mule"},
}


def analyse_pose_age(d, tol=None):
    """Pour chaque impact sur la cible pendant le mouvement, retrouve le tick dont la pose (apres
    deplacement) explique l'impact : dt = tick_pose - tick_emission (0 = pose du tick d'emission)."""
    poses = rows(d / "poses.csv")
    probes = rows(d / "probes.csv")
    meta = json.loads((d / "meta.json").read_text(encoding="utf-8"))
    S = np.array(meta["start"]); ax = np.array(meta["axis"]); target = meta["target_handle"]; st = meta["static_ticks"]
    post = {}
    for x in poses:
        if x["stage"] == "post_move":
            post[int(x["tick"]) - meta["t0"]] = float((np.array([fnum(x["px"]), fnum(x["py"]), fnum(x["pz"])]) - S) @ ax)
    written = Counter((x["status"], x["hit"], x.get("written", "?")) for x in probes)
    calib = defaultdict(list); hits = []
    for x in probes:
        if x["status"] != "2" or x["hit"] != "1" or int(x["entity"]) != target or x.get("written", "15") != "15":
            continue
        sax = float((np.array([fnum(x["hx"]), fnum(x["hy"]), fnum(x["hz"])]) - S) @ ax)
        ti = int(x["issue_tick"]); hits.append((x["mode"], x["ray"], ti, sax))
        if 2 <= ti < st - 2 and ti in post:
            calib[x["ray"]].append(sax - post[ti])
    c = {k: float(np.median(v)) for k, v in calib.items()}
    noise = max((abs(v - c[k]) for k, vs in calib.items() for v in vs), default=float("nan"))
    tolerance = tol if tol is not None else max(0.01, 3 * noise if noise == noise else 0.02)
    best = defaultdict(Counter); resid = defaultdict(list); nomatch = Counter(); ambig = Counter()
    for mode, ray, ti, sax in hits:
        if ti < st + 2 or ray not in c or ti >= max(post) - 2:
            continue
        xi = sax - c[ray]
        cand = sorted((abs(xi - post[j]), j - ti) for j in range(ti - 3, ti + 4) if j in post)
        if not cand or cand[0][0] > tolerance:
            nomatch[mode] += 1; continue
        if len(cand) > 1 and cand[1][0] <= tolerance:
            ambig[mode] += 1; continue
        best[mode][cand[0][1]] += 1; resid[mode].append(cand[0][0])
    return {"tolerance_m": tolerance, "bruit_statique_m": noise, "dt_unique": {m: dict(v) for m, v in best.items()},
            "residu_m": {m: quantiles(v, (0.5, 0.95)) for m, v in resid.items()}, "sans_pose": dict(nomatch),
            "ambigus": dict(ambig), "impacts_ecrits": len(hits),
            "statut_impact_ecrit": {"%s/%s/%s" % k: v for k, v in written.items()}}


@experiment
def age_pose(s, reps=2, params=None):
    """E2 Age de pose : quelle pose de la cible les requetes synchrones et asynchrones voient-elles ?"""
    p = params or {}
    site = p.get("site", "lsia")
    tp = s.prepare(site)
    ground = tp["player"]["pos"]
    targets = p.get("targets", ["conteneur", "voiture"])
    arms = p.get("arms") or list(POSE_ARMS)
    results = {}
    for tname in targets:
        spec = dict(TARGETS[tname])
        # cible a 40 m devant le joueur, au-dessus du sol pour eviter tout contact
        base = [ground[0] + 40.0, ground[1], ground[2] + p.get("height", 2.5)]
        spec["pos"] = base
        spec["rot"] = [0, 0, 90.0]
        spec["invincible"] = True
        spec["frozen"] = True
        for r in range(reps or 2):
            for arm in (arms if r % 2 == 0 else list(reversed(arms))):
                a = dict(POSE_ARMS[arm])
                if tname in ("voiture", "camion") and a["motion"] == "velocity":
                    spec_r = dict(spec, gravity=False)
                else:
                    spec_r = dict(spec)
                rays = p.get("rays", [[-0.4, 0.0], [0.0, 0.0], [0.4, 0.0], [0.0, 0.4]])
                res = s.call("pose_age", tag="%s_%s_r%d" % (tname, arm, r), target=spec_r, axis=[1, 0, 0],
                             static_ticks=30, move_ticks=p.get("move_ticks", 60), tail_ticks=10,
                             ray_from=p.get("ray_from", 80.0), ray_len=160.0, rays=rays, flags=p.get("flags", 511), **a)
                d = Path(res["local_dir"])
                meta = {"start": res["start"], "axis": res["axis"], "target_handle": res["target"]["handle"],
                        "static_ticks": 30, "t0": res["t0"], "arm": arm, "target": tname}
                (d / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
                an = analyse_pose_age(d)
                an["probes"] = res["probes"]
                an["hits_target"] = res["hits_target"]
                results.setdefault(tname, {}).setdefault(arm, []).append(an)
                s.call("wait", ticks=5)
    s.measures["age_pose"] = results

    def agg(arms_, mode):
        c = Counter()
        for t in results.values():
            for arm, lst in t.items():
                if arm in arms_:
                    for an in lst:
                        for k, v in an["dt_unique"].get(mode, {}).items():
                            c[int(k)] += v
        return dict(sorted(c.items()))
    kin = ["cinematique_approche", "cinematique_eloigne", "cinematique_libre"]
    vel = ["vitesse_8", "vitesse_20", "vitesse_m20"]
    for hid, txt, arms_, mode, exp in [
        ("H2.1", "Sonde synchrone emise apres SET_ENTITY_COORDS : elle voit la pose posee dans le meme tick (dt=0)", kin, "sync", 0),
        ("H2.2", "Sonde asynchrone emise apres le deplacement : le resultat (lu au tick suivant) correspond a la pose du tick d'emission (dt=0)", kin, "async", 0),
        ("H2.3", "Sonde synchrone emise AVANT le deplacement du tick : elle voit la pose precedente (dt=-1)", ["cinematique_sonde_avant"], "sync", -1),
        ("H2.4", "Sonde asynchrone emise AVANT le deplacement du tick : elle est evaluee sur l'etat de fin de tick (dt=0) et non a l'emission (dt=-1)", ["cinematique_sonde_avant"], "async", 0),
        ("H2.5", "Mouvement physique (vitesse) : la sonde synchrone voit la pose lue par le script au meme tick (dt=0)", vel, "sync", 0),
        ("H2.6", "Mouvement physique (vitesse) : la sonde asynchrone voit la pose du tick d'emission (dt=0), pas celle du tick de lecture", vel, "async", 0),
    ]:
        dist = agg(arms_, mode)
        n = sum(dist.values())
        k = dist.get(exp, 0)
        v = OPEN if n < 20 else (CONFIRMED if k / n >= 0.95 else REFUTED)
        s.hypothesis(hid, txt, v, {"dt": dist, "n": n, "wilson": wilson(k, n)})
    return results


# ---------------------------------------------------------------------------------------------
# E3 - reponse a l'impulsion native APPLY_FORCE_TO_ENTITY
# ---------------------------------------------------------------------------------------------
def pulse_plan(J, period=40, start=40):
    """Sequence : simulacres, impulsions au centre, decalages miroirs, types et echelle de masse."""
    plan = []
    t = start

    def add(**k):
        nonlocal t
        k["t"] = t
        plan.append(k)
        t += period
    add(type=1, f=[0, 0, 0], label="simulacre")
    add(type=1, f=[0, J, 0], off=[0, 0, 0], label="impulsion_y_centre")
    add(type=1, f=[0, 2 * J, 0], off=[0, 0, 0], label="impulsion_2y_centre")
    add(type=1, f=[0, 0, J], off=[0, 0, 0], label="impulsion_z_centre")
    add(type=1, f=[0, J, 0], off=[1.0, 0, 0], label="impulsion_y_off+x")
    add(type=1, f=[0, J, 0], off=[-1.0, 0, 0], label="impulsion_y_off-x")
    add(type=1, f=[0, 1.0, 0], off=[0, 0, 0], scale_by_mass=True, label="impulsion_y_echelle_masse")
    add(type=3, f=[0, J, 0], off=[0, 0, 0], label="type3_y")
    add(type=0, f=[0, J, 0], off=[0, 0, 0], label="force0_y_1tick")
    add(type=0, f=[0, J, 0], off=[0, 0, 0], repeat=10, label="force0_y_10ticks")
    add(type=2, f=[0, J, 0], off=[0, 0, 0], label="type2_y")
    add(type=1, f=[0, 0, 0], label="simulacre_fin")
    return plan, t + 20


def analyse_impulse(d, plan, mass):
    st = rows(d / "state.csv")
    pre = [x for x in st if x["stage"] == "pre"]
    by_tick = {int(x["tick"]): x for x in pre}
    post = {int(x["tick"]): x for x in st if x["stage"] == "post"}
    ticks = sorted(by_tick)
    t0 = ticks[0]
    V = {t - t0: np.array([fnum(by_tick[t]["vx"]), fnum(by_tick[t]["vy"]), fnum(by_tick[t]["vz"])]) for t in ticks}
    W = {t - t0: np.array([fnum(by_tick[t]["wwx"]), fnum(by_tick[t]["wwy"]), fnum(by_tick[t]["wwz"])]) for t in ticks}
    WN = {t - t0: np.array([fnum(by_tick[t]["wnx"]), fnum(by_tick[t]["wny"]), fnum(by_tick[t]["wnz"])]) for t in ticks}
    FT = {t - t0: fnum(by_tick[t]["frame_time"]) for t in ticks}
    out = []
    for k, pl in enumerate(plan):
        t = pl["t"]
        rep = pl.get("repeat", 1)
        base = V.get(t)
        if base is None:
            continue
        same = post.get(t + t0)
        same_v = np.array([fnum(same["vx"]), fnum(same["vy"]), fnum(same["vz"])]) if same else None
        dv = {i: (V[t + i] - base).tolist() for i in range(1, rep + 4) if t + i in V}
        dw = {i: (W[t + i] - W[t]).tolist() for i in range(1, rep + 4) if t + i in W}
        dwn = {i: (WN[t + i] - WN[t]).tolist() for i in range(1, rep + 4) if t + i in WN}
        f = np.array(pl["f"], float)
        settled = V.get(t + rep + 2, None)
        dvs = (settled - base) if settled is not None else None
        rec = {"label": pl["label"], "t": t, "type": pl["type"], "f": pl["f"], "off": pl.get("off", [0, 0, 0]),
               "scale_by_mass": pl.get("scale_by_mass", False), "repeat": rep,
               "dv_meme_tick": (same_v - base).tolist() if same_v is not None else None,
               "dv": dv, "dw_monde": dw, "dw_natif": dwn, "dv_stable": dvs.tolist() if dvs is not None else None,
               "frame_time_s": [FT.get(t + i) for i in range(0, rep + 1)]}
        if dvs is not None and np.linalg.norm(f) > 0:
            u = f / np.linalg.norm(f)
            rec["dv_axe"] = float(dvs @ u)
            rec["gain_m_dv_sur_f"] = float(mass * (dvs @ u) / np.linalg.norm(f)) if mass == mass else None
            rec["dv_sur_f"] = float((dvs @ u) / np.linalg.norm(f))
        out.append(rec)
    return out


@experiment
def impulsion(s, reps=2, params=None):
    """E3 Impulsion native : unites, delai, gain, effet des decalages et de l'echelle de masse."""
    p = params or {}
    tp = s.prepare(p.get("site", "lsia2"))
    g = tp["player"]["pos"]
    targets = p.get("targets", [("voiture", 2000.0), ("camion", 6000.0)])
    allres = {}
    for tname, J in targets:
        spec = dict(TARGETS[tname])
        spec.update(pos=[g[0] + 25.0, g[1] + 25.0, g[2] + 40.0], rot=[0, 0, 0], gravity=False, frozen=False, invincible=True)
        plan, ticks = pulse_plan(J)
        for r in range(reps or 2):
            res = s.call("impulse", tag="%s_r%d" % (tname, r), target=spec, pulses=plan, ticks=ticks, zero_lead=15, free_lead=5,
                         timeout=600)
            d = Path(res["local_dir"])
            mass = res.get("mass_handling", float("nan"))
            an = analyse_impulse(d, plan, mass)
            (d / "analyse.json").write_text(json.dumps({"mass": mass, "pulses": an}, indent=1, default=float), encoding="utf-8")
            allres.setdefault(tname, []).append({"mass": mass, "pulses": an})
            s.call("wait", ticks=5)
    s.measures["impulsion"] = allres
    imp, sbm, lag, mir, forces, sham, center_rot = [], [], [], [], [], [], {}
    for tname, runs in allres.items():
        for run in runs:
            P = {p["label"]: p for p in run["pulses"]}
            for p in run["pulses"]:
                if p["type"] in (1, 3) and not p["scale_by_mass"] and np.linalg.norm(p["f"]) > 0:
                    imp.append(p["gain_m_dv_sur_f"])
                if p["scale_by_mass"]:
                    sbm.append(p["dv_sur_f"])
                if np.linalg.norm(p["f"]) > 0 and p["dv_meme_tick"] is not None:
                    lag.append((float(np.linalg.norm(p["dv_meme_tick"])), float(np.linalg.norm(p["dv"][1]))))
                if p["type"] in (0, 2):
                    ft = [x for x in p["frame_time_s"] if x]
                    dte = p["dv_stable"][1] * run["mass"] / abs(p["f"][1]) / p["repeat"]
                    forces.append({"cible": tname, "label": p["label"], "dt_effectif_s": dte, "duree_image_s": float(np.mean(ft)), "rapport": dte / float(np.mean(ft))})
                if np.linalg.norm(p["f"]) == 0:
                    sham.append(float(np.linalg.norm(p["dv_stable"])))
            a, b = P["impulsion_y_off+x"]["dw_monde"][1][2], P["impulsion_y_off-x"]["dw_monde"][1][2]
            mir.append({"cible": tname, "lacet_plus": a, "lacet_moins": b})
            center_rot[tname] = P["impulsion_y_centre"]["dw_monde"][1]
    tol = 0.02
    s.hypothesis("H3.1", "Impulsion native (types 1 et 3, scaleByMass faux) : dv = J/m avec m = masse de handling (J en kg.m/s)",
                 CONFIRMED if imp and all(abs(g - 1) < tol for g in imp) else REFUTED, {"m_dv_sur_J": quantiles(imp), "n": len(imp)})
    s.hypothesis("H3.2", "scaleByMass vrai : dv = valeur passee (m/s), independamment de la masse",
                 CONFIRMED if sbm and all(abs(g - 1) < tol for g in sbm) else REFUTED, {"dv_sur_valeur": sbm})
    s.hypothesis("H3.3", "La reponse n'est pas visible dans le tick de l'appel mais entierement au tick suivant",
                 CONFIRMED if lag and all(x < 1e-6 and y > 0 for x, y in lag) else REFUTED, {"(dv_meme_tick, dv_tick_suivant)": lag[:6], "n": len(lag)})
    s.hypothesis("H3.4", "Des decalages miroirs (+x/-x) produisent des vitesses de lacet opposees et egales ; les simulacres ne bougent pas",
                 CONFIRMED if mir and all(abs(m_["lacet_plus"] + m_["lacet_moins"]) < 0.05 * abs(m_["lacet_plus"]) for m_ in mir) and max(sham) < 1e-4 else REFUTED,
                 {"miroirs": mir, "dv_simulacres_max": max(sham) if sham else None})
    s.hypothesis("H3.5", "Une force (types 0 et 2) est integree sur toute la duree de l'image (dv = F*dt_image/m)",
                 REFUTED if forces and all(f["rapport"] < 0.8 for f in forces) else (CONFIRMED if forces and all(abs(f["rapport"] - 1) < 0.1 for f in forces) else OPEN),
                 {"forces": forces})
    s.hypothesis("H3.6", "Une impulsion appliquee a l'origine de l'entite ne cree pas de rotation (origine = centre de masse)",
                 REFUTED if any(np.linalg.norm(v) > 0.01 for v in center_rot.values()) else CONFIRMED, {"rotation_monde_apres_impulsion_centre": center_rot})
    return allres


@experiment
def impulsion_fps(s, reps=1, params=None):
    """E3b Impulsion et duree d'image : la reponse depend-elle du nombre de sous-pas physiques de l'image ?"""
    p = params or {}
    tp = s.prepare(p.get("site", "lsia2"))
    g = tp["player"]["pos"]
    J = p.get("J", 6000.0)
    n = p.get("pulses", 40)
    period = 20
    comp = bool(p.get("compensate", False))
    plan = [{"t": 30 + period * i, "type": 1, "f": [0, J, 0], "off": [0, 0, 0], "label": "imp%d" % i, "compensate": comp} for i in range(n)]
    ticks = 30 + period * n + 10
    pts = []
    for r in range(reps or 1):
        for view in p.get("views", ["ciel", "sol"]):
            spec = dict(TARGETS["camion"], pos=[g[0] + 25.0, g[1] + 25.0, g[2] + 40.0], rot=[0, 0, 0], gravity=False, frozen=False, invincible=True)
            cam = {"pos": [g[0], g[1], g[2] + 2], "look": [g[0] + 1, g[1], g[2] + 400] if view == "ciel" else [g[0] + 25, g[1] + 25, g[2] + 40], "fov": 50}
            res = s.call("impulse", tag="fps_%s_r%d" % (view, r), target=spec, pulses=plan, ticks=ticks, zero_lead=12, free_lead=4, camera=cam, timeout=900)
            d = Path(res["local_dir"])
            mass = res["mass_handling"]
            st = {int(x["tick"]): x for x in rows(d / "state.csv") if x["stage"] == "pre"}
            for pl in plan:
                t = pl["t"]
                if t + 2 not in st:
                    continue
                v0 = fnum(st[t]["vy"]); v1 = fnum(st[t + 1]["vy"]); v2 = fnum(st[t + 2]["vy"])
                pts.append({"vue": view, "t": t, "gain": (v2 - v0) * mass / J, "gain_t1": (v1 - v0) * mass / J,
                            "ft_t": fnum(st[t]["frame_time"]), "ft_t1": fnum(st[t + 1]["frame_time"]),
                            "nft_t": fnum(st[t]["native_frame_time"]), "nft_t1": fnum(st[t + 1]["native_frame_time"])})
    s.measures["impulsion_fps"] = pts
    gains = np.array([x["gain"] for x in pts]); ft = np.array([x["nft_t1"] for x in pts])
    short = gains[ft < 0.0167]; longf = gains[ft >= 0.0167]
    s.measures["resume"] = {"n": len(pts), "images_courtes": int(short.size), "gain_courtes": quantiles(short), "gain_longues": quantiles(longf),
                            "frame_time_s": quantiles(ft)}
    if comp:
        k = int(np.sum(np.abs(gains - 1.0) < 0.02))
        s.hypothesis("H3.8", "Correction : doubler J quand GET_FRAME_TIME <= 1/60 s rend dv = J/m quelle que soit la duree d'image",
                     CONFIRMED if k == gains.size and gains.size >= 20 else REFUTED,
                     dict(s.measures["resume"], conformes=[k, int(gains.size)], wilson=wilson(k, int(gains.size))))
        return pts
    thr = 1.0 / 60.0
    lo_ = gains[np.array([x["nft_t"] for x in pts]) <= thr]; hi_ = gains[np.array([x["nft_t"] for x in pts]) > thr]
    s.measures["seuil_1_60"] = {"gain_dt_le_1_60": quantiles(lo_), "gain_dt_gt_1_60": quantiles(hi_)}
    sep = lo_.size and hi_.size and np.all(np.abs(lo_ - 0.5) < 0.02) and np.all(np.abs(hi_ - 1.0) < 0.02)
    s.hypothesis("H3.7b", "Le gain d'impulsion vaut exactement 0,5 si GET_FRAME_TIME du tick <= 1/60 s et 1,0 au-dela",
                 CONFIRMED if sep else REFUTED, s.measures["seuil_1_60"])
    if short.size >= 5 and longf.size >= 5:
        ok = abs(np.median(short) - 0.5) < 0.05 and abs(np.median(longf) - 1.0) < 0.05
        s.hypothesis("H3.7", "Une impulsion native ne transmet que la moitie de J/m quand l'image dure moins de 16,7 ms (un seul sous-pas physique)",
                     CONFIRMED if ok else REFUTED, s.measures["resume"])
    else:
        s.hypothesis("H3.7", "Une impulsion native ne transmet que la moitie de J/m quand l'image dure moins de 16,7 ms (un seul sous-pas physique)",
                     OPEN, dict(s.measures["resume"], raison="pas assez d'images courtes ou longues"))
    return pts


# ---------------------------------------------------------------------------------------------
# E4 - portee de la collision statique chargee (streaming) autour du joueur et du point de focus
# ---------------------------------------------------------------------------------------------
RADII = [25, 50, 100, 150, 200, 250, 300, 400, 500, 700, 1000, 1500]


def analyse_stream(d):
    R = rows(d / "samples.csv")
    by = defaultdict(lambda: defaultdict(list))
    for x in R:
        by[int(x["sample"])][float(x["radius"])].append((int(x["azimuth"]), x["hit"] == "1", x["ground_found"] == "1"))
    return by


@experiment
def portee_collision(s, reps=1, params=None):
    """E4 Streaming : rayon de la collision statique disponible autour du joueur et effet du point de focus."""
    p = params or {}
    sites = p.get("sites", ["city", "desert"])
    radii = p.get("radii", RADII)
    res_all = {}
    for site in sites:
        C = SITES[site]
        for r in range(reps or 1):
            # 1) froid : on vide le streaming loin, puis teleportation instantanee au centre et suivi temporel
            s.prepare("far")
            a = s.call("stream_range", tag="%s_froid_r%d" % (site, r), center=C, radii=radii, azimuths=16,
                       player_pos=[C[0], C[1], C[2] + 2], ticks=p.get("ticks", 600), sample_every=15, flags=1, timeout=900)
            # 2) chaud : meme position, collision deja chargee
            b = s.call("stream_range", tag="%s_chaud_r%d" % (site, r), center=C, radii=radii, azimuths=16,
                       ticks=120, sample_every=30, flags=1, timeout=600)
            # 3) focus : le joueur reste loin (far), le focus de streaming est place au centre
            s.prepare("far")
            c = s.call("stream_range", tag="%s_focus_r%d" % (site, r), center=C, radii=radii, azimuths=16,
                       focus=C, ticks=p.get("ticks", 600), sample_every=15, flags=1, timeout=900)
            # 4) temoin : joueur loin, sans focus
            d = s.call("stream_range", tag="%s_loin_r%d" % (site, r), center=C, radii=radii, azimuths=16,
                       ticks=120, sample_every=30, flags=1, timeout=600)
            res_all.setdefault(site, []).append({k: v["local_dir"] for k, v in (("froid", a), ("chaud", b), ("focus", c), ("loin", d))})
    s.measures["portee_collision_dirs"] = res_all
    summary = {}
    for site, runs in res_all.items():
        for run in runs:
            prof = {}
            ever = defaultdict(set)
            loaded = {}
            for cond, dd in run.items():
                by = analyse_stream(Path(dd))
                loaded[cond] = by
                for smp, rr in by.items():
                    for rad, lst in rr.items():
                        for az, hit, gf in lst:
                            if hit:
                                ever[rad].add(az)
            for cond, by in loaded.items():
                last = max(by)
                first = min(by)
                prof[cond] = {}
                for rad in sorted(by[last]):
                    tot = len(ever[rad])
                    hl = sum(1 for az, hit, gf in by[last][rad] if hit and az in ever[rad])
                    hf = sum(1 for az, hit, gf in by[first][rad] if hit and az in ever[rad])
                    gl = sum(1 for az, hit, gf in by[last][rad] if gf and az in ever[rad])
                    tl = None
                    for smp in sorted(by):
                        h = sum(1 for az, hit, gf in by[smp][rad] if hit and az in ever[rad])
                        if tot and h >= 0.9 * tot:
                            tl = smp
                            break
                    prof[cond][rad] = {"reference": tot, "fin": hl, "debut": hf, "sol_fin": gl, "echantillon_90pc": tl}
            summary.setdefault(site, []).append(prof)
    s.measures["portee_collision"] = summary
    for site, profs in summary.items():
        prof = profs[0]

        def frac(cond, rad):
            v = prof.get(cond, {}).get(rad)
            return (v["fin"] / v["reference"]) if v and v["reference"] else float("nan")
        rads = sorted(prof["chaud"])
        warm = {r: round(frac("chaud", r), 3) for r in rads}
        r90 = max([r for r in rads if warm[r] >= 0.9] or [0])
        far_r = [r for r in rads if r >= 1000]
        s.hypothesis("H4.1-%s" % site, "La collision statique n'est disponible que dans un rayon borne autour du joueur (chaud, joueur au centre)",
                     CONFIRMED if far_r and warm[max(far_r)] < 0.5 and warm[min(rads)] >= 0.9 else REFUTED,
                     {"fraction_touchee_par_rayon_m": warm, "R90_m": r90})
        cold = {r: prof["froid"][r]["echantillon_90pc"] for r in rads}
        s.hypothesis("H4.2-%s" % site, "Apres teleportation, la collision proche (<=100 m) atteint 90 % en moins de 2 s (echantillons de 15 ticks)",
                     CONFIRMED if all(cold[r] is not None and cold[r] * 15 * 0.035 < 2.0 for r in rads if r <= 100) else REFUTED,
                     {"echantillon_90pc_par_rayon (x15 ticks)": cold, "debut": {r: prof["froid"][r]["debut"] for r in rads}})
        foc = {r: round(frac("focus", r), 3) for r in rads}
        loin = {r: round(frac("loin", r), 3) for r in rads}
        near = [r for r in rads if r <= 200]
        s.hypothesis("H4.3-%s" % site, "SET_FOCUS_POS_AND_VEL deplace le centre de streaming de la collision (joueur a l'ecart)",
                     CONFIRMED if all(foc[r] >= 0.9 for r in near) and all(loin[r] < 0.5 for r in near) else
                     (REFUTED if all(foc[r] < 0.5 for r in near) else OPEN), {"focus": foc, "sans_focus": loin})
        agree = [(prof["chaud"][r]["sol_fin"], prof["chaud"][r]["fin"]) for r in rads]
        s.hypothesis("H4.4-%s" % site, "GET_GROUND_Z_FOR_3D_COORD reussit exactement la ou un rayon vertical touche (meme collision)",
                     CONFIRMED if all(a == b for a, b in agree) else REFUTED, {"(sol, rayon) par rayon": dict(zip(rads, agree))})
    return summary


# ---------------------------------------------------------------------------------------------
# E5 - pose d'os par instance (actionneur de rendu SoftBody)
# ---------------------------------------------------------------------------------------------
def grab(path):
    from PIL import ImageGrab
    w = game.game_window()
    if not w:
        return None
    img = ImageGrab.grab(bbox=game.window_rect(w[0]), all_screens=True)
    img.save(path)
    return path


@experiment
def pose_os(s, reps=1, params=None):
    """E5 Pose d'os : effet par instance, persistance, collision et rendu d'un os deplace."""
    p = params or {}
    tp = s.prepare(p.get("site", "lsia2"))
    g = tp["player"]["pos"]
    model = p.get("model", "blista")
    bone = p.get("bone", "bonnet")
    out = {}
    for mode in p.get("modes", ["every_tick", "once"]):
        for r in range(reps or 1):
            v1 = {"kind": "vehicle", "model": model, "pos": [g[0] + 12, g[1] + 3, g[2]], "rot": [0, 0, 90], "invincible": True}
            v2 = {"kind": "vehicle", "model": model, "pos": [g[0] + 12, g[1] - 3, g[2]], "rot": [0, 0, 90], "invincible": True}
            cam = {"pos": [g[0] + 4, g[1], g[2] + 4.5], "look": [g[0] + 12, g[1], g[2] + 0.5], "fov": 55}
            tag = "%s_%s_r%d" % (bone, mode, r)
            shots = {}
            import threading
            done = {}

            def runner():
                try:
                    done["res"] = s.c.run("bone_pose", timeout=300, tag=tag, vehicles=[v1, v2], bone=bone,
                                          offset=p.get("offset", [0, 0, 0.45]), mode=mode, phase_ticks=p.get("phase_ticks", 150),
                                          settle_ticks=60, camera=cam,
                                          probe_offsets=[[0, 0, 0], [0.3, 0, 0], [-0.3, 0, 0], [0, 0.3, 0], [0, -0.3, 0]])
                except Exception as e:  # noqa: BLE001
                    done["err"] = e
            th = threading.Thread(target=runner)
            th.start()
            last = None
            while th.is_alive():
                hb = game.heartbeat() or {}
                stt = hb.get("status", "")
                if stt.startswith("bone_pose:") and stt != last:
                    time.sleep(1.2)
                    ph = stt.split(":", 1)[1]
                    pth = s.dir / ("%s_%s.png" % (tag, ph))
                    if grab(pth):
                        shots[ph] = str(pth)
                    last = stt
                time.sleep(0.1)
            th.join()
            if "err" in done:
                raise done["err"]
            res = done["res"]
            from .mailbox import fetch_run
            dest = s.dir / "raw" / Path(res["run_dir"]).name
            fetch_run(res, dest)
            out.setdefault(mode, []).append({"dir": str(dest), "shots": shots, "bone_index": res.get("bone_index")})
    s.measures["pose_os"] = out
    return out


# ---------------------------------------------------------------------------------------------
def run_one(name, reps=None, params=None, root=None):
    from . import verite, lidar_exp, softbody_exp, vitesse_exp, glissiere  # noqa: F401  (enregistre E4b, E6, E7, E10 et E10b)
    fn = REGISTRY[name]
    if not game.running():
        raise SystemExit("GTA V n'est pas lance (python ragelab.py launch)")
    game.focus()
    s = Session(name, root=root)
    s.fingerprint()
    t0 = time.time()
    try:
        fn(s, reps=reps, params=params or {})
    finally:
        try:
            s.call("delete")
            s.call("scene", lock=False)
        except Exception as e:  # noqa: BLE001
            s.log("cleanup failed: %s" % e)
    s.measures["duree_s"] = time.time() - t0
    out = s.finish()
    print("-> %s" % s.dir)
    return out


def run_campaign(path):
    spec = json.loads(Path(path).read_text(encoding="utf-8"))
    root = Path(spec.get("root", "")) if spec.get("root") else None
    stamp = time.strftime("%Y%m%d-%H%M%S")
    from . import config
    base = Path(config()["results_dir"]) / ("campagne_%s_%s" % (stamp, spec.get("name", Path(path).stem)))
    base.mkdir(parents=True)
    summary = []
    for item in spec["experiences"]:
        try:
            out = run_one(item["name"], reps=item.get("reps"), params=item.get("params"), root=base)
            summary.append({"name": item["name"], "dir": out["dossier"], "hypotheses": out["hypotheses"]})
        except Exception as e:  # noqa: BLE001
            summary.append({"name": item["name"], "error": repr(e)})
            print("ERREUR", item["name"], e)
    (base / "campagne.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print("-> %s" % base)
