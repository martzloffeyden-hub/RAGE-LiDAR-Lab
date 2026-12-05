"""Processus GTA V : detection, lancement en mode histoire via Steam, fenetre et focus."""
import ctypes
import ctypes.wintypes as wt
import json
import os
import time

import psutil

from . import agent_root, config

user32 = ctypes.WinDLL("user32", use_last_error=True)
EnumWindowsProc = ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)


def processes(name="GTA5.exe"):
    out = []
    for p in psutil.process_iter(["name", "pid", "exe"]):
        if (p.info.get("name") or "").lower() == name.lower():
            out.append(p)
    return out


def running():
    return bool(processes())


def windows_of(pid):
    found = []

    def cb(hwnd, _):
        p = wt.DWORD()
        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(p))
        if p.value == pid and user32.IsWindowVisible(hwnd):
            n = user32.GetWindowTextLengthW(hwnd)
            buf = ctypes.create_unicode_buffer(n + 1)
            user32.GetWindowTextW(hwnd, buf, n + 1)
            found.append((hwnd, buf.value))
        return True

    user32.EnumWindows(EnumWindowsProc(cb), 0)
    return found


def game_window():
    for p in processes():
        for hwnd, title in windows_of(p.pid):
            if title:
                return hwnd, title, p.pid
    return None


def window_rect(hwnd):
    r = wt.RECT()
    user32.GetWindowRect(hwnd, ctypes.byref(r))
    return r.left, r.top, r.right, r.bottom


def is_foreground():
    w = game_window()
    return bool(w) and user32.GetForegroundWindow() == w[0]


def focus():
    """Met la fenetre du jeu au premier plan (le jeu se met en pause s'il perd le focus)."""
    w = game_window()
    if not w:
        return False
    hwnd = w[0]
    if user32.GetForegroundWindow() == hwnd:
        return True
    user32.ShowWindow(hwnd, 9)  # SW_RESTORE
    # Astuce documentee : une frappe ALT autorise SetForegroundWindow depuis un processus d'arriere-plan.
    user32.keybd_event(0x12, 0, 0, 0)
    user32.keybd_event(0x12, 0, 2, 0)
    user32.SetForegroundWindow(hwnd)
    time.sleep(0.3)
    return user32.GetForegroundWindow() == hwnd


def heartbeat():
    p = agent_root() / "heartbeat.json"
    try:
        d = json.loads(p.read_text(encoding="utf-8"))
        d["_age_s"] = time.time() - p.stat().st_mtime
        return d
    except (OSError, ValueError):
        return None


def launch():
    """Lance GTA V (Legacy, Steam). Le jeu demarre en mode histoire si le profil le permet."""
    if running():
        return False
    os.startfile("steam://rungameid/" + config()["steam_app"])
    return True


def wait_agent(timeout=600, fresh=5.0, refocus=True):
    """Attend un battement de coeur recent de l'agent issu du processus GTA5 courant."""
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout:
        hb = heartbeat()
        procs = processes()
        if hb and procs and hb.get("pid") in [p.pid for p in procs] and hb["_age_s"] < fresh and hb.get("status") != "unloaded":
            return hb
        if refocus and procs and time.time() - (last or 0) > 10:
            focus()
            last = time.time()
        time.sleep(1.0)
    raise TimeoutError("agent heartbeat not seen within %ss" % timeout)
