"""Client de la boite aux lettres de l'agent : cmd_<id>.json -> res_<id>.json (ecritures atomiques)."""
import json
import os
import shutil
import time
from pathlib import Path

from . import agent_root, game


class AgentError(RuntimeError):
    pass


class AgentDown(AgentError):
    pass


class Client:
    def __init__(self, keep_focus=True, log=None):
        self.box = agent_root() / "mailbox"
        self.box.mkdir(parents=True, exist_ok=True)
        self.keep_focus = keep_focus
        self.log = log or (lambda s: None)
        self._id = int(time.time() * 1000) % 10 ** 8

    def _next(self):
        self._id = (self._id + 1) % 10 ** 8
        return self._id

    def send(self, cmd, timeout=120.0, **args):
        cid = self._next()
        body = json.dumps({"id": cid, "cmd": cmd, "args": args})
        tmp = self.box / ("tmp_%08d.json" % cid)
        final = self.box / ("cmd_%08d.json" % cid)
        res = self.box / ("res_%08d.json" % cid)
        tmp.write_text(body, encoding="utf-8")
        os.replace(tmp, final)
        t0 = time.time()
        last_tick, last_tick_t = None, time.time()
        while True:
            if res.exists():
                try:
                    r = json.loads(res.read_text(encoding="utf-8"))
                    res.unlink()
                except (ValueError, OSError):
                    time.sleep(0.02)
                    continue
                if not r.get("ok"):
                    raise AgentError("%s failed: %s" % (cmd, r.get("error")))
                r["result"] = r.get("result") or {}
                return r
            now = time.time()
            if now - t0 > timeout:
                raise AgentError("%s timed out after %.0fs" % (cmd, timeout))
            hb = game.heartbeat()
            if hb is not None:
                if hb.get("tick") != last_tick:
                    last_tick, last_tick_t = hb.get("tick"), now
                elif now - last_tick_t > 4:
                    if not game.running():
                        raise AgentDown("GTA5.exe is not running")
                    if self.keep_focus:
                        self.log("ticks stalled; refocusing game window")
                        game.focus()
                        last_tick_t = now
            time.sleep(0.02)

    def run(self, cmd, timeout=300.0, **args):
        return self.send(cmd, timeout=timeout, **args)["result"]


def fetch_run(result, dest):
    """Copie le dossier de donnees produit par l'agent dans le dossier de resultats du labo."""
    src = Path(result["run_dir"])
    dest = Path(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(src, dest)
    return dest
