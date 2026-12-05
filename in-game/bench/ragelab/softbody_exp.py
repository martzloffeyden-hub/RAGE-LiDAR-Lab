"""E7 SoftBody V (softbody-v/ in this repository) : chocs controles, deformation lue sur les os, persistance, vibration et cout par image."""
import math
import threading
import time
from pathlib import Path

import numpy as np

from . import game
from .experiments import experiment, fnum, grab, rows
from .mailbox import fetch_run
from .session import CONFIRMED, OPEN, REFUTED
from .stats import quantiles

BONES = ["bonnet", "boot", "door_dside_f", "door_pside_f", "door_dside_r", "door_pside_r", "bumper_f", "bumper_r"]
SCENARIOS = {
    # nom : (type, vitesse km/h, requete au mod)
    "frontal_50_sans_mod": ("front", 50, "off"),
    "frontal_15": ("front", 15, "reset"),
    "frontal_30": ("front", 30, "reset"),
    "frontal_50": ("front", 50, "reset"),
    "lateral_40": ("side", 40, "reset"),
    "arriere_30": ("rear", 30, "reset"),
}


def scene(kind, g, model, speed, request, tag):
    x, y, z = g[0] + 20, g[1] + 5, g[2]
    mover = {"kind": "vehicle", "model": model, "pos": [x, y, z], "rot": [0, 0, 0]}
    if kind == "front":
        other = {"kind": "prop", "model": "prop_container_01a", "pos": [x, y + 14, z - 1.0], "rot": [0, 0, 90], "frozen": True}
        watch, hit = [0], [x, y + 12, z]
    elif kind == "side":
        other = {"kind": "vehicle", "model": model, "pos": [x, y + 10, z], "rot": [0, 0, 90]}
        watch, hit = [1, 0], [x, y + 9, z]
    else:
        other = {"kind": "vehicle", "model": model, "pos": [x, y + 10, z], "rot": [0, 0, 0]}
        watch, hit = [1, 0], [x, y + 8, z]
    cam = {"pos": [hit[0] + 8, hit[1] - 4, z + 2.5], "look": [hit[0], hit[1], z], "fov": 50}
    return dict(tag=tag, entities=[mover, other], mover=0, watch=watch, speed_kmh=speed, request=request,
                settle_ticks=60, idle_ticks=60, approach_ticks=200, record_ticks=240, camera=cam)


def angle_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = float(np.dot(a, b) / max(1e-12, np.linalg.norm(a) * np.linalg.norm(b)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def analyse(raw):
    st = rows(raw / "state.csv")
    bo = rows(raw / "bones.csv")
    out = {"ticks": len(st)}
    crash = [r for r in st if r["phase"] == "crash"]
    idle = [r for r in st if r["phase"] == "idle"]
    if not crash:
        out["impact"] = False
        return out
    t_imp = int(crash[0]["tick"])
    out["impact"] = True
    out["vitesse_contact_kmh"] = round(fnum(crash[0]["speed"]) * 3.6, 1)
    imp = [fnum(r["sb_impacts"]) for r in st]
    out["chocs_detectes"] = int(max(imp) - min(imp)) if imp and min(imp) >= 0 else -1
    out["mod_actif"] = fnum(crash[-1]["sb_enabled"]) == 1
    for name, sel in (("crash", crash), ("idle", idle)):
        c = [fnum(r["sb_cost"]) for r in sel if fnum(r["sb_cost"]) >= 0]
        ft = [fnum(r["frame_time"]) * 1000 for r in sel]
        out["cout_ms_" + name] = quantiles(c, (0.5, 0.95, 1.0)) if c else None
        out["image_ms_" + name] = quantiles(ft, (0.5, 0.95)) if ft else None
    out["reecritures"] = int(fnum(crash[-1]["sb_overwrites"]) - fnum(crash[0]["sb_overwrites"])) if fnum(crash[0]["sb_overwrites"]) >= 0 else -1
    out["couplages"] = int(fnum(crash[-1]["sb_couplings"]) - fnum(crash[0]["sb_couplings"])) if fnum(crash[0]["sb_couplings"]) >= 0 else -1
    out["images_courtes"] = sum(1 for r in crash if fnum(r["frame_time"]) <= 1 / 60)
    if "sb_cage" in st[0]:
        last = st[-1]
        out["v2"] = {k: fnum(last[k]) - fnum(st[0][k]) if k in ("sb_cage", "sb_probes", "sb_dents", "sb_breaks") else fnum(last[k])
                     for k in ("sb_cage", "sb_probes", "sb_dents", "sb_breaks", "sb_front", "sb_rear")}
    per = {}
    for r in bo:
        per.setdefault((r["veh"], r["bone"]), []).append(r)
    bones = {}
    for (veh, bone), rs in per.items():
        before = [r for r in rs if int(r["tick"]) < t_imp]
        after = [r for r in rs if int(r["tick"]) >= t_imp]
        if not before or not after:
            continue
        p0 = np.array([fnum(before[-1][k]) for k in ("px", "py", "pz")])
        f0 = [fnum(before[-1][k]) for k in ("fx", "fy", "fz")]
        u0 = [fnum(before[-1][k]) for k in ("ux", "uy", "uz")]
        pa = np.array([[fnum(r[k]) for k in ("px", "py", "pz")] for r in after])
        d = np.linalg.norm(pa - p0, axis=1)
        ang = [max(angle_deg(f0, [fnum(r[k]) for k in ("fx", "fy", "fz")]), angle_deg(u0, [fnum(r[k]) for k in ("ux", "uy", "uz")])) for r in after]
        tail = pa[-60:]
        # vibration : changements de signe de l'ecart a la position finale, projete sur l'axe principal du mouvement, 40 premiers ticks
        fin = pa[-1]
        dev = pa[:40] - fin
        axis = dev[np.argmax(np.linalg.norm(dev, axis=1))]
        proj = dev @ (axis / max(1e-9, np.linalg.norm(axis)))
        sig = proj[np.abs(proj) > 0.002]
        flips = int(np.sum(np.diff(np.sign(sig)) != 0)) if len(sig) > 1 else 0
        pre = np.array([[fnum(r[k]) for k in ("px", "py", "pz")] for r in before])
        bones["%s:%s" % (veh, bone)] = {
            "repos_stable_mm": round(float(np.max(np.linalg.norm(pre - p0, axis=1))) * 1000, 2),
            "crete_m": round(float(d.max()), 4), "finale_m": round(float(d[-1]), 4),
            "angle_final_deg": round(ang[-1], 2), "angle_crete_deg": round(max(ang), 2),
            "derive_fin_mm": round(float(np.max(np.linalg.norm(tail - tail.mean(axis=0), axis=1))) * 1000, 3),
            "oscillations": flips,
        }
    out["os"] = bones
    return out


def amount(b, key):
    """Deformation d'un os : translation finale (m) + 1 cm par degre de rotation finale, pour comparer pieces a charniere et pare-chocs."""
    return b["finale_m"] + 0.01 * b["angle_final_deg"] if b else 0.0


@experiment
def softbody_choc(s, reps=1, params=None):
    """E7 SoftBody V : chocs controles (frontal 15/30/50 km/h, lateral, arriere, temoin sans mod) mesures sur les os."""
    p = params or {}
    tp = s.prepare(p.get("site", "lsia2"))
    g = tp["player"]["pos"]
    model = p.get("model", "blista")
    names = p.get("scenarios", list(SCENARIOS))
    res = {}
    for name in names:
        kind, speed, request = SCENARIOS[name]
        args = scene(kind, g, model, speed, request, name)
        if p.get("grille"):
            args["grid"] = True
        done = {}

        def runner():
            try:
                done["res"] = s.c.run("softbody_crash", timeout=240, **args)
            except Exception as e:  # noqa: BLE001
                done["err"] = e
        th = threading.Thread(target=runner)
        th.start()
        shot = None
        while th.is_alive():
            hb = game.heartbeat() or {}
            if not shot and hb.get("status", "") == "softbody:%s:apres" % name:
                shot = grab(s.dir / ("%s.png" % name))
            time.sleep(0.1)
        th.join()
        if "err" in done:
            s.log("%s : %r" % (name, done["err"]))
            res[name] = {"erreur": repr(done["err"])}
            continue
        r = done["res"]
        dest = s.dir / "raw" / Path(r["run_dir"]).name
        fetch_run(r, dest)
        a = analyse(dest)
        if (dest / "deform.csv").exists():
            dr = deform_rows(dest / "deform.csv")
            a["deformation_native"] = {v: summarize_dent(deform_delta(dr[("avant", v)], dr[("apres", v)])) for v in sorted({k[1] for k in dr}) if ("apres", v) in dr}
        a["os_presents"] = r.get("bones")
        a["mod_charge"] = r.get("softbody_loaded")
        a["capture"] = str(shot) if shot else None
        res[name] = a
        s.c.run("delete", timeout=30)
        s.c.run("wait", ticks=20, timeout=30)
    s.measures["softbody"] = res
    if any((r.get("v2") or {}).get("sb_cage", 0) > 0 for r in res.values()):
        verdicts_v2(s, res)
    else:
        verdicts(s, res)
    return res


def bone(res, name, key):
    return (res.get(name) or {}).get("os", {}).get(key)


def verdicts(s, res):
    ok = [n for n, r in res.items() if r.get("impact")]
    det = {n: res[n].get("chocs_detectes") for n in ok if SCENARIOS[n][2] != "off"}
    s.hypothesis("H7.1", "SoftBody V detecte chaque choc controle (compteur de chocs publie en hausse)",
                 CONFIRMED if det and all(v >= 1 for v in det.values()) else (REFUTED if det else OPEN), det)

    off = res.get("frontal_50_sans_mod", {})
    if off.get("impact"):
        moved = {k: v["finale_m"] for k, v in off.get("os", {}).items()}
        s.hypothesis("H7.0", "Temoin sans mod : le moteur ne deplace pas lui-meme les os de carrosserie (< 5 mm)",
                     CONFIRMED if moved and max(moved.values()) < 0.005 else REFUTED, moved)

    front = {n: res[n] for n in ("frontal_15", "frontal_30", "frontal_50") if res.get(n, {}).get("impact")}
    if front:
        avant = {n: max(amount(bone(res, n, "0:bumper_f"), 0), amount(bone(res, n, "0:bonnet"), 0)) for n in front}
        arriere = {n: max([amount(bone(res, n, "0:" + b), 0) for b in ("boot", "bumper_r", "door_dside_r", "door_pside_r")]) for n in front}
        s.hypothesis("H7.2a", "Choc frontal : l'avant (pare-chocs AV, capot) se deforme plus que l'arriere et les portes AR",
                     CONFIRMED if all(avant[n] > arriere[n] for n in front if avant[n] > 0.005) and any(avant[n] > 0.005 for n in front) else REFUTED,
                     {"avant": avant, "arriere": arriere})
        seq = [avant.get(n) for n in ("frontal_15", "frontal_30", "frontal_50") if n in avant]
        s.hypothesis("H7.3", "La deformation frontale croit avec la vitesse (15 < 30 < 50 km/h)",
                     CONFIRMED if len(seq) == 3 and seq[0] < seq[1] < seq[2] else (OPEN if len(seq) < 3 else REFUTED), avant)
    side = res.get("lateral_40", {})
    if side.get("impact"):
        g = max(amount(bone(res, "lateral_40", "0:door_dside_f"), 0), amount(bone(res, "lateral_40", "0:door_dside_r"), 0))
        d = max(amount(bone(res, "lateral_40", "0:door_pside_f"), 0), amount(bone(res, "lateral_40", "0:door_pside_r"), 0))
        s.hypothesis("H7.2b", "Choc lateral : les portes du cote heurte (conducteur) se deforment plus que celles de l'autre cote",
                     CONFIRMED if g > d and g > 0.005 else REFUTED, {"cote_heurte": g, "autre_cote": d})
    rear = res.get("arriere_30", {})
    if rear.get("impact"):
        ar = max(amount(bone(res, "arriere_30", "0:bumper_r"), 0), amount(bone(res, "arriere_30", "0:boot"), 0))
        av = max(amount(bone(res, "arriere_30", "0:bumper_f"), 0), amount(bone(res, "arriere_30", "0:bonnet"), 0))
        s.hypothesis("H7.2c", "Choc arriere : pare-chocs AR et coffre du vehicule heurte plus deformes que son avant",
                     CONFIRMED if ar > av and ar > 0.005 else REFUTED, {"arriere": ar, "avant": av})
    on = [n for n in ok if SCENARIOS[n][2] != "off"]
    drift = {n: max([b["derive_fin_mm"] for b in res[n].get("os", {}).values()] or [0]) for n in on}
    rew = {n: res[n].get("reecritures") for n in on}
    s.hypothesis("H7.4", "La deformation tient apres le choc : derive < 1 mm sur les 60 derniers ticks (os ecrases par le jeu rendus au jeu)",
                 CONFIRMED if drift and all(v < 1.0 for v in drift.values()) else REFUTED,
                 {"derive_mm": drift, "poses_ecrasees_par_le_jeu": rew})
    # Vehicule lance (indice 0 contre l'obstacle fige, indice 1 contre une voiture) : la voiture heurtee ne recoit que la moitie
    # du dv environ (masses egales), soit l'equivalent d'un mur a demi-vitesse ; elle est rapportee a part.
    mover = {n: ("0:" if SCENARIOS[n][0] == "front" else "1:") for n in on}
    plast = {n: max([amount(b, 0) for k, b in res[n].get("os", {}).items() if k.startswith(mover[n])] or [0]) for n in on}
    struck = {n: max([amount(b, 0) for k, b in res[n].get("os", {}).items() if k.startswith("0:")] or [0]) for n in on if SCENARIOS[n][0] != "front"}
    s.hypothesis("H7.7", "Deformation plastique visible : le vehicule lance a >= 30 km/h garde au moins 1 cm (ou 1 deg) de deformation",
                 CONFIRMED if all(plast[n] >= 0.01 for n in on if SCENARIOS[n][1] >= 30) else REFUTED, {"vehicule_lance": plast, "vehicule_heurte": struck})
    osc = {n: max([b["oscillations"] for b in res[n].get("os", {}).values()] or [0]) for n in on}
    s.hypothesis("H7.5", "Vibration amortie visible : au moins un os oscille (>= 2 changements de sens) apres le choc",
                 CONFIRMED if osc and any(v >= 2 for v in osc.values()) else REFUTED, osc)
    cost = {n: res[n].get("cout_ms_crash") for n in on}
    p95 = [c["p95"] for c in cost.values() if c and c.get("n")]
    mx = [c["max"] for c in cost.values() if c and c.get("n")]
    s.hypothesis("H7.6", "Budget : cout du mod par image p95 < 0,5 ms et max < 2 ms pendant les chocs",
                 CONFIRMED if p95 and max(p95) < 0.5 and max(mx) < 2.0 else (REFUTED if p95 else OPEN), cost)


# ---------------------------------------------------------------------------------------------
# E8 - deformation native : reponse de SET_VEHICLE_DAMAGE et carte de deformation d'un vrai choc
# ---------------------------------------------------------------------------------------------
def deform_rows(path):
    out = {}
    for r in rows(path):
        out.setdefault((r["op"], r["veh"]), []).append(r)
    return out


def deform_delta(before, after):
    """Par point : position locale et deplacement (m) entre deux echantillons de GET_VEHICLE_DEFORMATION_AT_POS."""
    pts = []
    for a, b in zip(before, after):
        p = np.array([fnum(a[k]) for k in ("x", "y", "z")])
        d = np.array([fnum(b[k]) - fnum(a[k]) for k in ("dx", "dy", "dz")])
        pts.append((p, d, np.array([fnum(b[k]) for k in ("dx", "dy", "dz")])))
    return pts


def summarize_dent(pts, at=None):
    mags = np.array([np.linalg.norm(d) for _, d, _ in pts])
    if not len(mags):
        return {}
    i = int(np.argmax(mags))
    out = {"max_m": round(float(mags[i]), 4), "point_max": [round(float(v), 2) for v in pts[i][0]],
           "vecteur_max": [round(float(v), 4) for v in pts[i][1]], "points_1cm": int((mags > 0.01).sum()), "points": len(mags)}
    if at is not None:
        at = np.array(at, float)
        dist = np.array([np.linalg.norm(p - at) for p, _, _ in pts])
        near = int(np.argmin(dist))
        out["au_point_m"] = round(float(mags[near]), 4)
        big = mags > 0.2 * mags.max() if mags.max() > 0 else mags > 1
        out["rayon_empreinte_m"] = round(float(dist[big].max()), 2) if big.any() else 0.0
    return out


@experiment
def degats_natifs(s, reps=1, params=None):
    """E8 Deformation native : reponse de SET_VEHICLE_DAMAGE lue par GET_VEHICLE_DEFORMATION_AT_POS."""
    p = params or {}
    tp = s.prepare(p.get("site", "lsia2"))
    g = tp["player"]["pos"]
    model = p.get("model", "blista")
    front, bonnet, side, roof = [0, 2.0, 0.0], [0, 1.4, 0.6], [-0.9, 0.3, 0.2], [0, -0.3, 1.0]
    ops = []
    for d in (25, 50, 100, 200, 400, 800, 1600):
        ops.append({"damage": d, "radius": 0.6, "at": front})
    for r in (0.3, 1.2):
        ops.append({"damage": 400, "radius": r, "at": front})
    for at in (bonnet, side, roof):
        ops.append({"damage": 400, "radius": 0.6, "at": at})
    ops.append({"damage": 400, "radius": 0.6, "at": front, "focus": False})
    ops.append({"damage": 200, "radius": 0.6, "at": front, "repeat": 2})
    ops.append({"damage": 400, "radius": 0.6, "at": front, "mult": 0.0})
    ops.append({"damage": 400, "radius": 0.6, "at": front, "mult": 1.0})
    if p.get("variantes"):
        ops = [dict(damage=800, radius=0.6, at=front, **{k: True for k in v}) for v in ([], ["visible"], ["wake"], ["unpersist"], ["visible", "wake", "unpersist"])]
    if p.get("ops"):
        ops = p["ops"]
    ops = ops[: p.get("max_ops", len(ops))]
    veh = {"kind": "vehicle", "model": model, "pos": [g[0] + 15, g[1] + 5, g[2]], "rot": [0, 0, 0]}
    r = s.c.run("deform_probe", timeout=600, vehicle=veh, ops=ops, step=p.get("step", 0.35), settle_ticks=20, wait_ticks=10)
    dest = s.dir / "raw" / Path(r["run_dir"]).name
    fetch_run(r, dest)
    dr = deform_rows(dest / "deform.csv")
    opl = rows(dest / "ops.csv")
    res = []
    for o in opl:
        n = o["op"]
        pts = deform_delta(dr[("avant_" + n, "0")], dr[("apres_" + n, "0")])
        at = [fnum(o[k]) for k in ("ax", "ay", "az")]
        e = summarize_dent(pts, at)
        e.update({"op": int(n), "degat": fnum(o["damage"]), "rayon": fnum(o["radius"]), "point": at, "focus": o["focus"] == "1",
                  "mult": round(fnum(o["mult"]), 3), "mult_modele": round(fnum(o["model_mult"]), 3), "repetitions": int(fnum(o["repeat"])),
                  "sante_caisse": [fnum(o["body_before"]), fnum(o["body_after"])], "options": [k for k in ("visible", "wake", "unpersist") if ops[int(n)].get(k)]})
        res.append(e)
    s.measures["degats_natifs"] = res
    sweep = [(e["degat"], e["max_m"]) for e in res if e["rayon"] == 0.6 and e["point"] == front and e["focus"] and e["mult"] == e["mult_modele"] and e["repetitions"] == 1]
    sweep.sort()
    mono = all(b[1] >= a[1] - 1e-4 for a, b in zip(sweep, sweep[1:]))
    big = max([e["max_m"] for e in res] or [0])
    s.hypothesis("H8.0", "SET_VEHICLE_DAMAGE deforme un vehicule immobile neuf (>= 1 cm lu par GET_VEHICLE_DEFORMATION_AT_POS)",
                 CONFIRMED if big >= 0.01 else REFUTED, {"max_m": big})
    s.hypothesis("H8.1", "La profondeur de deformation croit avec le degat de SET_VEHICLE_DAMAGE",
                 (CONFIRMED if mono and sweep[-1][1] > sweep[0][1] + 0.005 else REFUTED) if big >= 0.01 and len(sweep) > 1 else OPEN, sweep)
    z = [e for e in res if e["mult"] == 0.0]
    if z:
        s.hypothesis("H8.2", "Avec DeformationDamageMultiplier = 0, SET_VEHICLE_DAMAGE ne deforme plus (le multiplicateur s'applique)",
                     (CONFIRMED if z[0]["max_m"] < 0.005 else REFUTED) if big >= 0.01 else OPEN, z[0])
    return res


def verdicts_v2(s, res):
    """E9 SoftBody V 2 (cage facon BeamNG) : crash virtuel, Campbell, tole, os, casses, cout."""
    on = [n for n, r in res.items() if r.get("impact") and SCENARIOS[n][2] != "off"]
    v2 = {n: res[n].get("v2") or {} for n in on}
    s.hypothesis("H9.1", "Chaque choc controle lance un crash virtuel de la cage, avec sondes d'empreinte",
                 CONFIRMED if on and all(v2[n].get("sb_cage", 0) >= 1 and v2[n].get("sb_probes", 0) >= 1 for n in on) else REFUTED,
                 {n: (v2[n].get("sb_cage"), v2[n].get("sb_probes")) for n in on})
    fr = {n: v2[n].get("sb_front") for n in ("frontal_15", "frontal_30", "frontal_50") if n in v2}
    ok = len(fr) == 3 and fr["frontal_15"] < fr["frontal_30"] < fr["frontal_50"] and 0.25 <= fr["frontal_50"] <= 0.7
    s.hypothesis("H9.2", "Ecrasement avant de la cage croissant et dans la bande de Campbell a 50 km/h (0,25-0,70 m ; contact reel ~44-49 km/h)",
                 CONFIRMED if ok else (OPEN if len(fr) < 3 else REFUTED), fr)
    off = (res.get("frontal_50_sans_mod") or {}).get("deformation_native", {}).get("0", {})
    onn = (res.get("frontal_50") or {}).get("deformation_native", {}).get("0", {})
    if off and onn:
        s.hypothesis("H9.3", "Tole : deformation lue par GET_VEHICLE_DEFORMATION_AT_POS nettement plus profonde avec le mod (>= 1,5x, >= 15 cm) a 50 km/h",
                     CONFIRMED if onn.get("max_m", 0) >= max(0.15, 1.5 * off.get("max_m", 0)) else REFUTED,
                     {"sans_mod": off, "avec_mod": onn, "appels_bosses": v2.get("frontal_50", {}).get("sb_dents")})
    b = bone(res, "frontal_50", "0:bumper_f")
    s.hypothesis("H9.4", "Os : le pare-chocs avant recule avec la cage (>= 15 cm a 50 km/h)", CONFIRMED if b and b["finale_m"] >= 0.15 else REFUTED, b)
    br = {n: v2[n].get("sb_breaks") for n in on}
    s.hypothesis("H9.5", "Casses facon BeamNG a 50 km/h (vitre, serrure ou charniere), aucune a 15 km/h",
                 CONFIRMED if br.get("frontal_50", 0) >= 1 and br.get("frontal_15", 0) == 0 else REFUTED, br)
    cost = {n: res[n].get("cout_ms_crash") for n in on}
    p95 = [c["p95"] for c in cost.values() if c and c.get("n")]
    mx = [c["max"] for c in cost.values() if c and c.get("n")]
    s.hypothesis("H9.6", "Budget v2 : cout du mod p95 < 0,6 ms et max < 3 ms par image pendant les chocs",
                 CONFIRMED if p95 and max(p95) < 0.6 and max(mx) < 3.0 else (REFUTED if p95 else OPEN), cost)
    # Capot et portes exclus : une serrure lachee (casse voulue) les laisse battre sous la physique de GTA.
    drift = {n: max([bb["derive_fin_mm"] for k, bb in res[n].get("os", {}).items() if "bumper" in k or "boot" in k] or [0]) for n in on}
    s.hypothesis("H9.7", "La deformation tient apres le choc (derive des pare-chocs et du coffre < 1 mm sur les 60 derniers ticks)",
                 CONFIRMED if drift and all(v < 1.0 for v in drift.values()) else REFUTED, drift)
