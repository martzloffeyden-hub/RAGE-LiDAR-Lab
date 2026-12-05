"""RAGE-LiDAR-Lab - banc d'experimentation en jeu pilote depuis Python.

Composants :
- game      : processus GTA V, fenetre, lancement par Steam, focus.
- mailbox   : client de la boite aux lettres de l'agent SHVDN (scripts/RageLab/mailbox).
- install   : deploiement reversible (manifeste + sauvegarde) dans le dossier du jeu.
- stats     : outils statistiques (quantiles, intervalles de Wilson, bootstrap).
- experiments : protocoles, collecte, analyse et verdicts.
"""
import json
import os
from pathlib import Path

BENCH = Path(__file__).resolve().parent.parent
LAB = BENCH.parent
CONFIG_PATH = BENCH / "config.json"

DEFAULT_CONFIG = {
    # Override in config.json next to ragelab.py (game_dir, backup_dir, results_dir).
    "game_dir": r"C:\Program Files (x86)\Steam\steamapps\common\Grand Theft Auto V",
    # A clean backup install the bench must never write to.
    "backup_dir": r"C:\Program Files (x86)\Steam\steamapps\common\Grand Theft Auto V - MAIN SAFE",
    "steam_app": "271590",
    "results_dir": str(BENCH / "resultats"),
}


def config():
    cfg = dict(DEFAULT_CONFIG)
    if CONFIG_PATH.exists():
        cfg.update(json.loads(CONFIG_PATH.read_text(encoding="utf-8")))
    return cfg


def game_dir():
    return Path(config()["game_dir"])


def agent_root():
    return game_dir() / "scripts" / "RageLab"
