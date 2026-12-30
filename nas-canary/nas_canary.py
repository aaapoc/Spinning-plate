#!/usr/bin/env python3
"""
NAS ransomware canary (v1)
--------------------------
Two layers of early warning, alerting you through ntfy:

1. CANARY FILES (fast, run every ~15 minutes)
   --setup puts a small tripwire file in a folder named _NAS_CANARY at the top of each
   shared folder. Ransomware that encrypts, renames, deletes or drops notes in folders
   will disturb it. --canary checks every canary's contents (SHA-256), whether it still
   exists, and whether any unexpected file has appeared beside it. This catches
   variants nobody has named yet.

2. KNOWN-INDICATOR SCAN (slower, run once a day)
   --scan walks the shared folders looking for file names tied to the C3RB3R / Lock3D
   campaign: *.L0CK3D, *.LOCK3D and read-me3.txt (plus any patterns you add).

Alerts are urgent-priority. A silent weekly "canary OK" heartbeat tells you the watcher
is alive. This is a tripwire, not protection: it tells you early so you can unplug the
NAS. Backups and snapshots are what let you recover.

  python3 nas_canary.py --setup [--force]   create canary files (safe to re-run)
  python3 nas_canary.py --canary            fast check + weekly heartbeat (schedule: every 15 min)
  python3 nas_canary.py --scan              full indicator scan (schedule: daily)
  python3 nas_canary.py --status            show what is watched and what would alert
  python3 nas_canary.py --forget PATH       stop watching one canary (e.g. a deleted share)
  python3 nas_canary.py --test              send a test notification

Env:
  NTFY_TOPIC=your-topic                 where alerts go
  CANARY_ROOTS=/volume2/backups,/volume1/x   optional: watch only these shared folders
  SCAN_EXCLUDE=surveillance             shared-folder names to skip in the daily scan
  CANARY_EXTRA_PATTERNS=*.encrypted     extra file-name patterns for the daily scan
  MAX_SCAN_MINUTES=240                  stop the daily scan after this long
"""
import socket
_orig_gai = socket.getaddrinfo
socket.getaddrinfo = lambda h, p, f=0, *a, **k: _orig_gai(h, p, socket.AF_INET, *a, **k)  # force IPv4 (Synology)

import argparse, fnmatch, glob, hashlib, json, os, secrets, sys, time
import urllib.request
from pathlib import Path

CANARY_DIR = "_NAS_CANARY"
CANARY_FILE = "canary_do_not_edit_or_delete.txt"
KNOWN_EXTENSIONS = (".l0ck3d", ".lock3d")
KNOWN_NOTES = ("read-me3.txt",)
EXTRA_PATTERNS = [p.strip().lower() for p in os.environ.get("CANARY_EXTRA_PATTERNS", "").split(",") if p.strip()]
SCAN_EXCLUDE = {s.strip().lower() for s in os.environ.get("SCAN_EXCLUDE", "surveillance").split(",") if s.strip()}
MAX_SCAN_MINUTES = float(os.environ.get("MAX_SCAN_MINUTES", "240"))
VOLUME_GLOB = "/volume[0-9]*"                 # internal volumes only (USB cold drives are not matched)
HARMLESS_NEIGHBOURS = {".ds_store", "thumbs.db", "desktop.ini"}   # created by Finder/Explorer

CRITICAL_REALERT_SECONDS = 3600               # repeat an urgent alert hourly while the problem persists
WARNING_AFTER_RUNS = 3                        # a non-ransomware problem must persist this many runs
WARNING_REALERT_SECONDS = 12 * 3600
HEARTBEAT_EVERY_DAYS = 7

STATE_FILE = Path(__file__).with_name("canary_state.json")
NTFY_TOPIC = os.environ.get("NTFY_TOPIC", "")
HOST = socket.gethostname()


# --- notifications and state -------------------------------------------------
def notify(title, message, priority="urgent", tags="rotating_light"):
    """True when delivered. Callers only record an alert as sent after a True."""
    print(f"[ALERT] {title} — {message}")
    if not NTFY_TOPIC:
        print("  (NTFY_TOPIC not set — console only)")
        return False
    req = urllib.request.Request(
        f"https://ntfy.sh/{NTFY_TOPIC}", data=message.encode("utf-8")[:3500],
        headers={"Title": title.encode("ascii", "ignore").decode(), "Priority": priority, "Tags": tags})
    try:
        urllib.request.urlopen(req, timeout=15).read()
        return True
    except Exception as e:
        print(f"  ntfy failed, will retry next run: {e}")
        return False


def load_state():
    try:
        return json.loads(STATE_FILE.read_text())
    except Exception:
        return {}


def save_state(s):
    STATE_FILE.write_text(json.dumps(s, indent=2))


def sha(data):
    return hashlib.sha256(data).hexdigest()


# --- which folders are watched -----------------------------------------------
def discover_roots():
    env = os.environ.get("CANARY_ROOTS", "").strip()
    if env:
        return [Path(p.strip()) for p in env.split(",") if p.strip()]
    roots = []
    for vol in sorted(glob.glob(VOLUME_GLOB)):
        try:
            for name in sorted(os.listdir(vol)):
                if name[0] in "@#." or name.lower() == "lost+found":
                    continue
                p = os.path.join(vol, name)
                if os.path.isdir(p) and not os.path.islink(p):
                    roots.append(Path(p))
        except OSError:
            pass
    return roots


def canary_path(root):
    return Path(root) / CANARY_DIR / CANARY_FILE


# --- layer 1: canary files ---------------------------------------------------
def setup(force=False):
    state = load_state()
    can = state.setdefault("canaries", {})
    for root in discover_roots():
        key = str(canary_path(root))
        if key in can and not force:
            print(f"already watching {key}")
            continue
        if not root.is_dir():
            print(f"skip (not a folder): {root}")
            continue
        p = Path(key)
        try:
            p.parent.mkdir(exist_ok=True)
            if p.exists() and not force:
                data = p.read_bytes()          # adopt an existing file (e.g. one synced from another NAS)
                action = "adopted existing"
            else:
                data = (f"NAS canary file. Do not edit, rename or delete.\n"
                        f"id: {secrets.token_hex(16)}\ncreated: {time.strftime('%Y-%m-%d %H:%M:%S')}\n").encode()
                p.write_bytes(data)
                action = "created"
            can[key] = {"sha256": sha(data), "size": len(data)}
            print(f"{action}: {key}")
        except OSError as e:
            print(f"could not set up {root}: {e}")
    save_state(state)


def check_canaries(state):
    """Return a list of (severity, key, text). 'critical' = looks like tampering."""
    problems = []
    for key, info in state.get("canaries", {}).items():
        p = Path(key)
        folder, root = p.parent, p.parent.parent
        if not root.is_dir():
            problems.append(("warn", key, f"shared folder not found or not mounted: {root}"))
            continue
        if not folder.is_dir():
            problems.append(("critical", key, f"canary folder missing in {root.name}"))
            continue
        try:
            names = [e.name for e in os.scandir(folder)]
        except OSError as e:
            problems.append(("warn", key, f"cannot list canary folder in {root.name}: {e}"))
            continue
        if CANARY_FILE not in names:
            others = [n for n in names if n[0] not in "@#."][:5]
            problems.append(("critical", key, f"canary file missing or renamed in {root.name}"
                             + (f" (found instead: {', '.join(others)})" if others else "")))
        else:
            try:
                if sha(p.read_bytes()) != info.get("sha256"):
                    problems.append(("critical", key, f"canary file changed in {root.name}"))
            except OSError as e:
                problems.append(("warn", key, f"cannot read canary in {root.name}: {e}"))
        extras = [n for n in names if n != CANARY_FILE and n[0] not in "@#"
                  and n.lower() not in HARMLESS_NEIGHBOURS]
        if extras:
            problems.append(("critical", key, f"unexpected files beside canary in {root.name}: {', '.join(extras[:5])}"))
    return problems


def alert_problems(problems, state, now):
    alerts = state.setdefault("alert_log", {})
    streaks = state.setdefault("streaks", {})
    current = set()
    crit, warn, crit_keys, warn_keys = [], [], [], []
    for sev, key, text in problems:
        pk = f"{sev}|{key}|{text}"
        current.add(pk)
        if sev == "critical":
            if now - alerts.get(pk, 0) >= CRITICAL_REALERT_SECONDS:
                crit.append(text)
                crit_keys.append(pk)
        else:
            streaks[pk] = streaks.get(pk, 0) + 1
            if streaks[pk] >= WARNING_AFTER_RUNS and now - alerts.get(pk, 0) >= WARNING_REALERT_SECONDS:
                warn.append(text)
                warn_keys.append(pk)
    for pk in list(alerts):                    # forget conditions that have cleared
        if pk not in current:
            alerts.pop(pk, None)
    for pk in list(streaks):
        if pk not in current:
            streaks.pop(pk, None)
    if crit:
        sent = notify(f"RANSOMWARE ALERT: {HOST}",
               f"{len(crit)} canary problem(s) on {HOST}:\n- " + "\n- ".join(crit)
               + "\n\nUnplug this NAS's network cable now. Do not reboot or delete anything. "
                 "If it syncs with another NAS, tell that NAS's owner.",
               "urgent", "rotating_light,skull")
        if sent:
            alerts.update({pk: now for pk in crit_keys})
    if warn and notify(f"Canary warning: {HOST}", "\n".join(warn), "high", "warning"):
        alerts.update({pk: now for pk in warn_keys})
    return bool(crit)


def canary_run():
    state = load_state()
    now = time.time()
    if not state.get("canaries"):
        print("no canaries set up yet — run --setup first")
        return
    problems = check_canaries(state)
    for sev, _k, text in problems:
        print(f"{sev.upper()}: {text}")
    alert_problems(problems, state, now)
    if not problems:
        print(time.strftime("%H:%M:%S"), f"{len(state['canaries'])} canaries intact")
    if HEARTBEAT_EVERY_DAYS and now - state.get("last_heartbeat", 0) > HEARTBEAT_EVERY_DAYS * 86400:
        scan = state.get("last_scan")
        scan_txt = (f"last full scan {time.strftime('%Y-%m-%d', time.localtime(scan['when']))}: "
                    f"{scan['files']} files, {scan['hits']} hits") if scan else "no full scan run yet"
        if notify(f"Canary OK: {HOST}", f"{len(state['canaries'])} canaries intact; {scan_txt}.", "min", "white_check_mark"):
            state["last_heartbeat"] = now
    save_state(state)


# --- layer 2: known-indicator scan ------------------------------------------
def is_hit(name):
    low = name.lower()
    return (low.endswith(KNOWN_EXTENSIONS) or low in KNOWN_NOTES
            or any(fnmatch.fnmatch(low, pat) for pat in EXTRA_PATTERNS))


def scan_tree(roots, deadline):
    hits, files, truncated = [], 0, False
    stack = [str(r) for r in roots]
    while stack:
        if time.time() > deadline:
            truncated = True
            break
        d = stack.pop()
        try:
            with os.scandir(d) as it:
                for e in it:
                    try:
                        is_dir = e.is_dir(follow_symlinks=False)
                    except OSError:
                        continue
                    if is_dir:
                        if e.name[0] in "@#" or e.name == ".SynologyWorkingDirectory":
                            continue           # system, snapshot and recycle-bin folders
                        stack.append(e.path)
                    else:
                        files += 1
                        if is_hit(e.name):
                            hits.append(e.path)
        except OSError:
            continue
    return hits, files, truncated


def scan_run():
    state = load_state()
    now = time.time()
    roots = [r for r in discover_roots() if r.name.lower() not in SCAN_EXCLUDE and r.is_dir()]
    if not roots:
        print("nothing to scan")
        return
    started = time.time()
    hits, files, truncated = scan_tree(roots, started + MAX_SCAN_MINUTES * 60)
    minutes = (time.time() - started) / 60
    print(f"scanned {files} files in {len(roots)} shared folders in {minutes:.1f} min"
          + (" (stopped at the time limit)" if truncated else "") + f"; {len(hits)} suspicious")
    state["last_scan"] = {"when": now, "files": files, "hits": len(hits), "minutes": round(minutes, 1),
                          "truncated": truncated}
    if hits:
        key = "scan_hits"
        if now - state.setdefault("alert_log", {}).get(key, 0) >= CRITICAL_REALERT_SECONDS:
            sample = "\n".join(f"- {h}" for h in hits[:10])
            sent = notify(f"RANSOMWARE ALERT: {HOST}",
                   f"{len(hits)} file(s) on {HOST} match known C3RB3R/Lock3D indicators:\n{sample}"
                   + ("\n..." if len(hits) > 10 else "")
                   + "\n\nUnplug this NAS's network cable now. Do not reboot or delete anything. "
                     "If it syncs with another NAS, tell that NAS's owner.",
                   "urgent", "rotating_light,skull")
            if sent:
                state["alert_log"][key] = now
    else:
        state.setdefault("alert_log", {}).pop("scan_hits", None)
    save_state(state)


# --- misc modes ---------------------------------------------------------------
def status():
    state = load_state()
    print(f"host        : {HOST}")
    print("watching    :", ", ".join(str(r) for r in discover_roots()) or "(nothing found)")
    print("scan skips  :", ", ".join(sorted(SCAN_EXCLUDE)) or "(none)")
    print(f"canaries    : {len(state.get('canaries', {}))} recorded")
    for sev, _k, text in check_canaries(state):
        print(f"  {sev.upper()}: {text}")
    if state.get("last_scan"):
        s = state["last_scan"]
        print(f"last scan   : {time.strftime('%Y-%m-%d %H:%M', time.localtime(s['when']))}, "
              f"{s['files']} files, {s['hits']} hits, {s['minutes']} min")


def forget(path):
    state = load_state()
    n = 0
    for key in list(state.get("canaries", {})):
        if key == path or str(Path(key).parent.parent) == path.rstrip("/"):
            state["canaries"].pop(key)
            n += 1
    save_state(state)
    print(f"stopped watching {n} canary(ies)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--setup", action="store_true")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--canary", action="store_true")
    ap.add_argument("--scan", action="store_true")
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--forget", metavar="PATH")
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    if a.test:
        notify(f"Canary test: {HOST}", "If you see this, canary alerts work.", "default", "white_check_mark")
    elif a.setup:
        setup(a.force)
    elif a.canary:
        canary_run()
    elif a.scan:
        scan_run()
    elif a.status:
        status()
    elif a.forget:
        forget(a.forget)
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
