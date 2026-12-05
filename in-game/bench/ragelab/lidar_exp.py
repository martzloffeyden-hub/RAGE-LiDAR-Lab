"""E6 Revision LiDAR V du 3 decembre : deploiement, autotest en jeu et comparaison a l'execution historique."""
import re
import shutil
import time
from pathlib import Path

import numpy as np

from . import BENCH, game, game_dir, install
from .experiments import experiment
from .session import CONFIRMED, OPEN, REFUTED
from .stats import quantiles

LIDAR = BENCH / "lidar"
STATS = re.compile(r"AUTOTEST (\S+) \| STATS (\S+) .*?tirs/s=(\d+) pts/s=(\d+) sans_retour=([\d.]+)% sondes_ok=(\d+)%.*?IPS=(\d+)")


def parse(text):
    steps = {m.group(1): {"capteur": m.group(2), "tirs_s": int(m.group(3)), "pts_s": int(m.group(4)), "sans_retour": float(m.group(5)),
                          "sondes_ok": int(m.group(6)), "ips": int(m.group(7))} for m in STATS.finditer(text)}
    bench2 = [l for l in text.splitlines() if "BENCH2" in l or "BENCH " in l]
    return steps, bench2


def historical():
    """Derniere execution d'autotest de l'ancienne version (24 novembre), conservee dans le journal installe."""
    t = (game_dir() / "scripts" / "LidarV.log").read_text(encoding="utf-8", errors="replace")
    end = t.rfind("AUTOTEST FIN")
    first = t.rfind("AUTOTEST debut 01", 0, end)
    if first < 0:
        first = t.rfind("AUTOTEST debut", 0, end)
    start = t.rfind("BENCH options", 0, first)
    start = t.rfind(chr(10), 0, start) + 1 if start >= 0 else first
    return t[start:t.find(chr(10), end) + 1]


@experiment
def lidar_autotest(s, reps=1, params=None):
    """E6 Autotest en jeu de la revision LiDAR V (deploiement reversible, comparaison historique)."""
    p = params or {}
    log = game_dir() / "scripts" / "LidarV.log"
    hist = historical()
    (s.dir / "raw" / "historique_20261124.log").write_text(hist, encoding="utf-8")
    dll = LIDAR / "LidarV.dll"
    if p.get("deploy_dll", True):
        s.log("deploy %s" % install.deploy([(dll, r"scripts\LidarV.dll")], "lidarv-rev20261203", allow_running=True))
    ini_src = game_dir() / "scripts" / "LidarV.ini"
    txt = ini_src.read_text(encoding="utf-8", errors="replace")
    sec = txt.index("[TestAuto]")
    nxt = txt.find("\n[", sec + 1)
    nxt = len(txt) if nxt < 0 else nxt
    block = re.sub(r"(?m)^Actif\s*=\s*false", "Actif = true", txt[sec:nxt])
    tmp = LIDAR / "LidarV.testauto.ini"
    tmp.write_text(txt[:sec] + block + txt[nxt:], encoding="utf-8")
    ini_dep = install.deploy([(tmp, r"scripts\LidarV.ini")], "lidarv-ini-testauto", allow_running=True)
    offset = log.stat().st_size
    try:
        try:
            s.c.send("reload", timeout=20)
        except Exception as e:  # noqa: BLE001  le rechargement coupe parfois la reponse
            s.log("reload: %s" % e)
        time.sleep(4)
        game.wait_agent(timeout=120)
        t0 = time.time()
        while time.time() - t0 < p.get("timeout", 900):
            with open(log, "rb") as f:
                f.seek(offset)
                new = f.read().decode("utf-8", errors="replace")
            if "AUTOTEST FIN" in new:
                break
            if not game.is_foreground():
                game.focus()
            time.sleep(2)
        else:
            s.log("autotest timeout")
    finally:
        s.log("restore ini: %s" % install.rollback(ini_dep, allow_running=True))
    (s.dir / "raw" / "revision_20261205.log").write_text(new, encoding="utf-8")
    cur, b_cur = parse(new)
    old, b_old = parse(hist)
    s.measures["etapes_revision"] = cur
    s.measures["etapes_historique"] = old
    s.measures["bench_revision"] = b_cur
    s.measures["bench_historique"] = [l for l in b_old if "BENCH2" in l]
    done = "AUTOTEST FIN" in new
    errs = [l for l in new.splitlines() if re.search(r"ERREUR|Exception|BENCH : ", l)]
    s.hypothesis("H6.1", "La revision du 3 decembre se charge en jeu et termine les 18 etapes de l'autotest sans exception",
                 CONFIRMED if done and len(cur) >= 18 and not errs else REFUTED, {"etapes": len(cur), "fin": done, "erreurs": errs[:5]})
    ok = [v["sondes_ok"] for k, v in cur.items() if not k.endswith("fin")]
    s.hypothesis("H6.2", "Chaque etape active de la revision a 100 % de sondes valides (lots synchrones complets)",
                 CONFIRMED if ok and min(ok) == 100 else REFUTED, {"sondes_ok_min": min(ok) if ok else None, "n": len(ok)})
    asyncl = [l for l in b_cur if "BENCH2 async :" in l]
    nums = [re.search(r"(\d+)/256 lances.*?valides=(\d+), invalides=(\d+), non resolus=(\d+)", l) for l in asyncl]
    nums = [tuple(int(x) for x in m.groups()) for m in nums if m]
    s.measures["bench2_async"] = nums
    s.hypothesis("H6.3", "Le benchmark asynchrone revise ne compte plus de resultat detruit comme pret : lances = valides, invalides = 0",
                 CONFIRMED if nums and all(a == v and i == 0 and u == 0 for a, v, i, u in nums) else (OPEN if not nums else REFUTED),
                 {"(lances, valides, invalides, non_resolus)": nums, "historique": s.measures["bench_historique"][:4]})
    common = sorted(set(cur) & set(old))
    ratio = [cur[k]["tirs_s"] / old[k]["tirs_s"] for k in common if old[k]["tirs_s"] > 0 and cur[k]["tirs_s"] > 0]
    s.measures["rapport_tirs_s_revision_sur_historique"] = quantiles(ratio)
    s.hypothesis("H6.4", "Pas de regression de debit : mediane du rapport tirs/s (revision / 24 novembre) >= 0,8 sur les etapes communes",
                 CONFIRMED if ratio and np.median(ratio) >= 0.8 else (OPEN if not ratio else REFUTED),
                 {"rapport": quantiles(ratio), "etapes_communes": len(common),
                  "ips_revision": quantiles([cur[k]["ips"] for k in common]), "ips_historique": quantiles([old[k]["ips"] for k in common])})
    return cur
