"""Deploiement reversible dans le dossier du jeu.

Chaque deploiement ecrit installations/<horodatage>/manifest.json : pour chaque fichier, l'etat avant
(absent ou empreinte SHA-256 + copie de sauvegarde) et l'empreinte installee. rollback() rejoue le
manifeste a l'envers. L'installation de secours (MAIN SAFE) n'est jamais une cible.
"""
import hashlib
import json
import shutil
import time
from pathlib import Path

from . import BENCH, config, game_dir

INSTALLS = BENCH / "installations"


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _guard(dest):
    g = game_dir().resolve()
    safe = Path(config()["backup_dir"]).resolve()
    d = Path(dest).resolve()
    if str(d).lower().startswith(str(safe).lower()):
        raise PermissionError("refusing to touch the backup installation: %s" % d)
    if not str(d).lower().startswith(str(g).lower() + "\\"):
        raise PermissionError("destination outside the game folder: %s" % d)
    return d


def deploy(pairs, label, allow_running=False):
    """pairs: liste (source, chemin relatif au dossier du jeu)."""
    from . import game
    if game.running() and not allow_running:
        raise RuntimeError("GTA5.exe is running; close it or use a hot deploy")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    folder = INSTALLS / ("%s_%s" % (stamp, label))
    folder.mkdir(parents=True)
    entries = []
    for src, rel in pairs:
        src = Path(src)
        dest = _guard(game_dir() / rel)
        e = {"rel": rel, "source": str(src), "existed": dest.exists()}
        if dest.exists():
            e["before_sha256"] = sha256(dest)
            bk = folder / "backup" / rel
            bk.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(dest, bk)
            e["backup"] = str(bk)
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dest)
        e["installed_sha256"] = sha256(dest)
        entries.append(e)
    manifest = {"label": label, "time": stamp, "game_dir": str(game_dir()), "entries": entries}
    (folder / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return folder


def manifests():
    if not INSTALLS.exists():
        return []
    return sorted(p for p in INSTALLS.iterdir() if (p / "manifest.json").exists() and not (p / "ROLLED_BACK").exists())


def rollback(folder=None, allow_running=False):
    """Annule un deploiement (le plus recent par defaut). Retourne la liste des actions."""
    from . import game
    if game.running() and not allow_running:
        raise RuntimeError("GTA5.exe is running; close it first")
    if folder is None:
        ms = manifests()
        if not ms:
            return []
        folder = ms[-1]
    folder = Path(folder)
    m = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    actions = []
    for e in reversed(m["entries"]):
        dest = _guard(game_dir() / e["rel"])
        current = sha256(dest) if dest.exists() else None
        if current is not None and current != e["installed_sha256"]:
            keep = folder / "modified-after-install" / e["rel"]
            keep.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(dest, keep)
            actions.append(("kept-modified-copy", e["rel"], str(keep)))
        if e["existed"]:
            shutil.copy2(e["backup"], dest)
            ok = sha256(dest) == e["before_sha256"]
            actions.append(("restored" if ok else "RESTORE-MISMATCH", e["rel"]))
        elif dest.exists():
            dest.unlink()
            actions.append(("removed", e["rel"]))
    (folder / "ROLLED_BACK").write_text(time.strftime("%Y-%m-%d %H:%M:%S"), encoding="utf-8")
    return actions
