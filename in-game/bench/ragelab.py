"""Point d'entree du banc RAGE-LiDAR-Lab.

    python ragelab.py status                 etat du jeu, de l'agent et des deploiements
    python ragelab.py build                  compile l'agent (zero avertissement)
    python ragelab.py install                deploie l'agent dans le jeu (manifeste + sauvegarde)
    python ragelab.py hot                    redeploie l'agent pendant que le jeu tourne puis recharge SHVDN
    python ragelab.py rollback [--all]       annule le dernier deploiement (ou tous)
    python ragelab.py launch                 lance GTA V et attend l'agent
    python ragelab.py ping                   interroge l'agent
    python ragelab.py run EXP [--reps N]     execute une experience (voir --list)
    python ragelab.py campaign FICHIER.json  execute une campagne complete et produit le rapport
    python ragelab.py synthese               regroupe tous les verdicts dans resultats/SYNTHESE.md
"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from ragelab import BENCH, agent_root, config, game, install  # noqa: E402
from ragelab.mailbox import Client  # noqa: E402

AGENT_DLL = HERE / "agent" / "bin" / "RageLabAgent.dll"
AGENT_REL = r"scripts\RageLabAgent.dll"


def build():
    r = subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(HERE / "agent" / "build.ps1")],
                       capture_output=True, text=True)
    log = HERE / "agent" / "bin" / "build.log"
    log.parent.mkdir(exist_ok=True)
    log.write_text(r.stdout + r.stderr + "\nexit=%d\n" % r.returncode, encoding="utf-8")
    if r.returncode:
        print(r.stdout[-3000:], r.stderr[-3000:])
        raise SystemExit("build failed, see %s" % log)
    print(r.stdout.strip())


def status():
    hb = game.heartbeat()
    w = game.game_window()
    print(json.dumps({
        "gta_running": game.running(),
        "window": w[1] if w else None,
        "foreground": game.is_foreground(),
        "heartbeat": hb,
        "deployments": [p.name for p in install.manifests()],
    }, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("build")
    sub.add_parser("install")
    sub.add_parser("hot")
    rb = sub.add_parser("rollback")
    rb.add_argument("--all", action="store_true")
    sub.add_parser("launch")
    sub.add_parser("focus")
    sub.add_parser("ping")
    r = sub.add_parser("run")
    r.add_argument("experiment", nargs="?")
    r.add_argument("--reps", type=int, default=None)
    r.add_argument("--list", action="store_true")
    r.add_argument("--param", action="append", default=[], help="cle=valeur JSON")
    c = sub.add_parser("campaign")
    c.add_argument("file")
    sub.add_parser("synthese")
    a = ap.parse_args()

    if a.cmd == "status":
        status()
    elif a.cmd == "build":
        build()
    elif a.cmd == "install":
        build()
        print(install.deploy([(AGENT_DLL, AGENT_REL)], "agent"))
        (agent_root() / "mailbox").mkdir(parents=True, exist_ok=True)
    elif a.cmd == "hot":
        build()
        print(install.deploy([(AGENT_DLL, AGENT_REL)], "agent-hot", allow_running=True))
        cl = Client()
        try:
            cl.send("reload", timeout=20)
        except Exception as e:  # le rechargement peut couper la reponse
            print("reload:", e)
        time.sleep(3)
        print(game.wait_agent(timeout=120))
    elif a.cmd == "rollback":
        while True:
            acts = install.rollback()
            print(acts)
            if not a.all or not acts:
                break
    elif a.cmd == "launch":
        print("launched" if game.launch() else "already running")
        print(game.wait_agent(timeout=900))
    elif a.cmd == "focus":
        print(game.focus())
    elif a.cmd == "ping":
        print(json.dumps(Client().run("ping", timeout=30), indent=2))
    elif a.cmd == "run":
        from ragelab import experiments
        if a.list or not a.experiment:
            for k, v in experiments.REGISTRY.items():
                print("%-16s %s" % (k, (v.__doc__ or "").strip().splitlines()[0]))
            return
        params = {}
        for kv in a.param:
            k, v = kv.split("=", 1)
            params[k] = json.loads(v)
        experiments.run_one(a.experiment, reps=a.reps, params=params)
    elif a.cmd == "synthese":
        out = ["# Synthese automatique des essais en jeu", "", "| Essai | Hypothese | Verdict |", "|---|---|---|"]
        for f in sorted((HERE / "resultats").rglob("analyse.json")):
            if "_echecs" in str(f):
                continue
            d = json.loads(f.read_text(encoding="utf-8"))
            for h in d.get("hypotheses", []):
                out.append("| `%s` | **%s** %s | %s |" % (f.parent.name, h["id"], h["enonce"], h["verdict"]))
        (HERE / "resultats" / "SYNTHESE.md").write_text(chr(10).join(out) + chr(10), encoding="utf-8")
        print(chr(10).join(out[-60:]))
    elif a.cmd == "campaign":
        from ragelab import experiments
        experiments.run_campaign(Path(a.file))


if __name__ == "__main__":
    main()
