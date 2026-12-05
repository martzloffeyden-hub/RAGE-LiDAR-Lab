"""Session d'experience : dossier de resultats, empreinte de l'environnement, journal, verdicts."""
import hashlib
import json
import re
import time
from pathlib import Path

from . import BENCH, agent_root, config, game, game_dir
from .install import sha256
from .mailbox import Client, fetch_run

CONFIRMED, REFUTED, OPEN = "CONFIRMEE", "REFUTEE", "NON TRANCHEE"

SITES = {
    # piste de l'aeroport LSIA : plat, degage, sans trafic
    "lsia": [-1336.0, -3044.0, 13.9],
    "lsia2": [-1450.0, -2900.0, 13.9],
    # centre-ville (Legion Square) : geometrie dense
    "city": [195.0, -935.0, 30.7],
    # campagne / desert de Grand Senora
    "desert": [1700.0, 3300.0, 41.0],
    # loin de tout, pour vider le streaming
    "far": [-200.0, 6400.0, 31.0],
}


class Session:
    def __init__(self, name, root=None, client=None):
        self.name = name
        stamp = time.strftime("%Y%m%d-%H%M%S")
        base = Path(root) if root else Path(config()["results_dir"])
        self.dir = base / ("%s_%s" % (stamp, name))
        self.dir.mkdir(parents=True, exist_ok=False)
        (self.dir / "raw").mkdir()
        self.logf = open(self.dir / "journal.txt", "a", encoding="utf-8")
        self.c = client or Client(log=self.log)
        self.hypotheses = []
        self.measures = {}
        self.calls = []

    def log(self, msg):
        line = time.strftime("%H:%M:%S ") + msg
        print(line, flush=True)
        self.logf.write(line + "\n")
        self.logf.flush()

    def call(self, cmd, timeout=300, **args):
        t0 = time.time()
        r = self.c.send(cmd, timeout=timeout, **args)
        res = r["result"]
        entry = {"cmd": cmd, "args": args, "ticks": r.get("ticks"), "wall_ms": r.get("wall_ms"),
                 "start_frame": r.get("start_frame"), "end_frame": r.get("end_frame")}
        if "run_dir" in res:
            dest = self.dir / "raw" / Path(res["run_dir"]).name
            fetch_run(res, dest)
            res["local_dir"] = str(dest)
            entry["local_dir"] = dest.name
        entry["result_keys"] = sorted(res.keys())
        self.calls.append(entry)
        self.log("%s %s ok (%d ticks, %.0f ms)" % (cmd, args.get("tag", ""), r.get("ticks") or 0, (time.time() - t0) * 1000))
        return res

    def hypothesis(self, hid, statement, verdict, evidence, scope="en jeu"):
        self.hypotheses.append({"id": hid, "enonce": statement, "verdict": verdict, "preuves": evidence, "portee": scope})
        self.log("[%s] %s -> %s" % (hid, statement, verdict))

    def fingerprint(self):
        g = game_dir()
        env = {}
        try:
            env["agent_env"] = self.c.run("env", timeout=30)
        except Exception as e:  # noqa: BLE001
            env["agent_env_error"] = str(e)
        files = {}
        for rel in ["GTA5.exe", "ScriptHookV.dll", "ScriptHookVDotNet.asi", "ScriptHookVDotNet3.dll", r"scripts\RageLabAgent.dll", r"scripts\LidarV.dll"]:
            p = g / rel
            if p.exists():
                files[rel] = {"sha256": sha256(p), "size": p.stat().st_size, "mtime": p.stat().st_mtime}
        env["files"] = files
        try:
            s = (Path.home() / "Documents" / "Rockstar Games" / "GTA V" / "settings.xml").read_text(encoding="utf-8", errors="replace")
            keys = ["LodScale", "PedLodBias", "VehicleLodBias", "ScreenWidth", "ScreenHeight", "RefreshRate", "Windowed", "VSync",
                    "PauseOnFocusLoss", "CityDensity", "PedVarietyMultiplier", "VehicleVarietyMultiplier", "TextureQuality", "ShaderQuality"]
            env["settings"] = {k: (re.search(r"<%s value=\"([^\"]*)\"" % k, s) or [None, None])[1] for k in keys}
        except OSError as e:
            env["settings_error"] = str(e)
        try:
            env["profile"] = Path("profil_actif.txt").read_text(encoding="utf-8-sig").strip()
        except OSError:
            pass
        scripts = sorted(p.name for p in (g / "scripts").glob("*.dll"))
        env["scripts_dll"] = scripts
        env["asi"] = sorted(p.name for p in g.glob("*.asi"))
        self.env = env
        (self.dir / "environnement.json").write_text(json.dumps(env, indent=2), encoding="utf-8")
        return env

    def prepare(self, site, clear=150.0, heading=0.0, extra_z=0.0):
        pos = list(SITES[site]) if isinstance(site, str) else list(site)
        pos[2] += extra_z
        self.call("scene", lock=True, population_off=True, wanted_off=True, invincible=True, weather="EXTRASUNNY")
        r = self.call("teleport", pos=pos, heading=heading, timeout_ticks=1200, settle_ticks=30, snap_ground=True)
        self.call("scene", clear_radius=clear, clear_at=r["player"]["pos"])
        return r

    def finish(self, measures=None, notes=None):
        out = {"experience": self.name, "dossier": str(self.dir), "hypotheses": self.hypotheses,
               "mesures": measures if measures is not None else self.measures, "appels": self.calls, "notes": notes or []}
        (self.dir / "analyse.json").write_text(json.dumps(out, indent=2, ensure_ascii=False, default=float), encoding="utf-8")
        lines = ["# %s" % self.name, "", "Dossier : `%s`" % self.dir.name, ""]
        lines.append("| Hypothese | Verdict | Portee |")
        lines.append("|---|---|---|")
        for h in self.hypotheses:
            lines.append("| **%s** %s | %s | %s |" % (h["id"], h["enonce"], h["verdict"], h["portee"]))
        lines.append("")
        for h in self.hypotheses:
            lines.append("- **%s** : %s" % (h["id"], json.dumps(h["preuves"], ensure_ascii=False, default=float)))
        if notes:
            lines += ["", "## Notes", ""] + ["- " + n for n in notes]
        (self.dir / "rapport.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
        self.logf.close()
        return out
