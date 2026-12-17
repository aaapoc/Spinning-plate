#!/usr/bin/env python3
"""
Prompter sync server
====================

Lets several devices on the same network drive one teleprompter session:
the iPad in the camera hood shows the text, your phone in your pocket
scrolls it, the laptop keeps the script. It also takes commands over plain
HTTP, so Bitfocus Companion (Stream Deck) can drive the operator console.

Nothing to install. Python 3.7 or newer, standard library only.

    python3 prompter_server.py

Then open the address it prints. Keep teleprompter.html in the same folder.

    --port 8080     change the port
    --dir  .        folder to serve teleprompter.html from
    --verbose       log every request

Companion / HTTP control
------------------------
    GET or POST /cmd/<action>          e.g. /cmd/roll, /cmd/next_cue
    GET or POST /cmd/<action>=<N>      e.g. /cmd/set_wpm=160, /cmd/goto_cue=3
    GET         /cmd/state             JSON for button feedback
    GET         /cmd/state/<key>       one value as plain text, e.g. /cmd/state/wpm
    GET         /cmd                   list of actions

A command is executed by exactly one operator console and waits for it to
answer. With no operator connected it fails with HTTP 503, and with an
operator that does not answer in time it fails with HTTP 504.
"""

import argparse
import errno
import json
import mimetypes
import os
import queue
import select
import socket
import socketserver
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlsplit

# ─────────────────────────────────────────────────────────────
# session state
# ─────────────────────────────────────────────────────────────

LOCK = threading.RLock()
CLIENTS = []              # one Client per open event stream
CACHE = {}                # last message of each type, replayed to new arrivals
# Viewport first, so a console that joins mid-session knows the talent screen's
# size before it lays out the script; transport last, so the place it adopts
# is measured against that layout.
REPLAY = ("viewport", "script", "style", "transport")

TRANSPORT = {}            # latest transport, for /cmd/state
VIEWPORT = {}             # latest talent-screen report
STATUS = {}               # operator id -> cue map, pace, type size (from /cmd/status)
LEADIN_UNTIL = [0]        # server ms when a running lead-in finishes
CLAIM = [None]            # operator id that asked to take the deck
PENDING = {}              # command id -> {"event", "reply"}

CMD_TIMEOUT = 2.5         # seconds to wait for the operator to answer

# action -> value rule: None (no value), "opt" (optional number), "req" (number required)
ACTIONS = {
    "roll": None, "hold": None, "toggle": None,
    "nudge_up": "opt", "nudge_down": "opt",
    "next_cue": None, "prev_cue": None, "top": None,
    "faster": "opt", "slower": "opt", "set_wpm": "req",
    "font_up": "opt", "font_down": "opt",
    "mirror_toggle": None, "goto_cue": "req",
}
ALIASES = {
    "play": "roll", "pause": "hold", "stop": "hold",
    "next": "next_cue", "prev": "prev_cue", "previous": "prev_cue",
    "home": "top", "mirror": "mirror_toggle",
}
ACTION_HELP = {
    "roll": "start scrolling (with the lead-in when at the top)",
    "hold": "stop scrolling; also cancels a lead-in",
    "toggle": "roll / hold",
    "nudge_up": "back one line; =N for N lines",
    "nudge_down": "forward one line; =N for N lines",
    "next_cue": "jump to the next paragraph",
    "prev_cue": "back to the top of this paragraph, or the previous one",
    "top": "back to the top and hold",
    "faster": "+5 wpm; =N for +N",
    "slower": "-5 wpm; =N for -N",
    "set_wpm": "=N sets the pace to N words per minute (40-400)",
    "font_up": "+4 px; =N for +N",
    "font_down": "-4 px; =N for -N",
    "mirror_toggle": "flip the talent screen left-right",
    "goto_cue": "=N jumps to cue N, the numbers in the cue list",
}


def now_ms():
    return int(time.time() * 1000)


class Client(object):
    def __init__(self, cid, role, local):
        self.id = cid
        self.role = role
        self.local = local
        self.since = time.time()
        self.q = queue.Queue(maxsize=256)


def operators():
    return [c for c in CLIENTS if c.role == "operator"]


def primary_operator():
    """The console that executes HTTP commands: the one that claimed the deck,
    else one on this machine (where Companion runs), newest first."""
    ops = operators()
    if not ops:
        return None
    if CLAIM[0]:
        for c in ops:
            if c.id == CLAIM[0]:
                return c
    return max(ops, key=lambda c: (c.local, c.since))


def roster():
    with LOCK:
        p = primary_operator()
        return {
            "type": "roster",
            "primary": p.id if p else None,
            "operators": len({c.id for c in operators()}),
            "displays": len({c.id for c in CLIENTS if c.role == "display"}),
        }


def broadcast(msg):
    """Push a message to every connected device."""
    msg["__t"] = now_ms()
    data = json.dumps(msg, separators=(",", ":"))
    kind = msg.get("type")
    with LOCK:
        if kind in REPLAY:
            CACHE[kind] = data
        if kind == "transport" and isinstance(msg.get("t"), dict):
            TRANSPORT.clear()
            TRANSPORT.update(msg["t"])
        elif kind == "viewport":
            VIEWPORT.clear()
            VIEWPORT.update({k: msg.get(k) for k in ("w", "h", "contentH")})
        elif kind == "leadin":
            n = msg.get("n") or 0
            LEADIN_UNTIL[0] = now_ms() + int(float(n) * 1000) if n else 0
        dead = []
        for c in CLIENTS:
            try:
                c.q.put_nowait(data)
            except queue.Full:
                dead.append(c)
        for c in dead:
            CLIENTS.remove(c)


def heartbeat():
    """Comment frames keep the stream open through sleepy WiFi."""
    while True:
        time.sleep(15)
        with LOCK:
            for c in CLIENTS:
                try:
                    c.q.put_nowait(None)
                except queue.Full:
                    pass


# ─────────────────────────────────────────────────────────────
# command state, computed here from the relayed transport so it
# stays live even while the operator's browser tab is asleep
# ─────────────────────────────────────────────────────────────

def mmss(s):
    s = max(0, int(round(s)))
    return "%d:%02d" % (s // 60, s % 60)


def compute_state():
    with LOCK:
        prim = primary_operator()
        t = dict(TRANSPORT)
        st = STATUS.get(prim.id) if prim else None
        if st is None and STATUS:
            st = max(STATUS.values(), key=lambda s: s.get("_at", 0))
        st = dict(st or {})
        vp = dict(VIEWPORT)
        n_ops = len({c.id for c in operators()})
        n_disp = len({c.id for c in CLIENTS if c.role == "display"})
        leadin = now_ms() < LEADIN_UNTIL[0]

    content_h = float(st.get("contentH") or vp.get("contentH") or 1)
    content_h = max(1.0, content_h)
    playing = bool(t.get("playing"))
    speed = float(t.get("speed") or 0)
    anchor = float(t.get("anchor") or 0)
    pos = anchor
    if playing and speed:
        pos += speed * (now_ms() - float(t.get("anchorTime") or now_ms())) / 1000.0
    pos = min(max(pos, 0.0), content_h)
    at_end = content_h > 1 and pos >= content_h - 1

    # current paragraph, using the same rule as the operator's cue list
    tops = st.get("tops") or []
    kinds = st.get("kinds") or []
    labels = st.get("labels") or []
    cur = -1
    for i, top in enumerate(tops):
        if top is None:
            continue
        if top <= pos + 2:
            cur = i
        else:
            break
    numbers, n = {}, 0
    for i, k in enumerate(kinds):
        if k == "p":
            n += 1
            numbers[i] = n
    cue_i = cur
    if cue_i < 0 or cue_i not in numbers:          # on a heading, or above the first paragraph
        later = [i for i in sorted(numbers) if i > cue_i]
        earlier = [i for i in sorted(numbers) if i <= cue_i]
        cue_i = later[0] if later else (earlier[-1] if earlier else -1)
    section = ""
    for i in range(min(max(cur, cue_i), len(kinds) - 1), -1, -1):
        if kinds[i] == "s":
            section = labels[i] if i < len(labels) else ""
            break

    if not prim:
        mode = "no operator"
    elif playing and not at_end:
        mode = "rolling"
    elif leadin:
        mode = "lead-in"
    elif at_end:
        mode = "end"
    else:
        mode = "held"

    wpm = t.get("wpm") or st.get("wpm") or 0
    clock = (lambda px: mmss(px / speed)) if speed > 0 else (lambda px: "0:00")
    return {
        "ok": True,
        "operator": prim is not None,
        "operators": n_ops,
        "displays": n_disp,
        "mode": mode,
        "playing": playing and not at_end,
        "leadin": leadin,
        "position": int(round(pos)),
        "progress": round(pos / content_h * 100, 1),
        "wpm": int(round(float(wpm))),
        "cue": numbers.get(cue_i, 0),
        "cues": n,
        "cue_text": labels[cue_i] if 0 <= cue_i < len(labels) else "",
        "section": section,
        "elapsed": clock(pos),
        "remaining": clock(content_h - pos),
        "length": clock(content_h),
        "font": st.get("font"),
        "mirror": bool(st.get("mirror")),
        "script": st.get("name") or "",
    }


def parse_number(raw):
    if raw is None:
        return None
    if isinstance(raw, bool):
        raise ValueError
    if isinstance(raw, (int, float)):
        return raw
    s = str(raw).strip()
    if s == "":
        return None
    v = float(s)
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError
    return int(v) if v == int(v) else v


def run_command(action, raw_value):
    """Validate, hand to one operator console, wait for its answer.
    Returns (http status, json body)."""
    name = ALIASES.get(action, action)
    if name not in ACTIONS:
        return 404, {"ok": False, "action": action, "error": "Unknown action '%s'." % action,
                     "actions": sorted(ACTIONS)}
    rule = ACTIONS[name]
    try:
        value = parse_number(raw_value) if rule else None
    except (TypeError, ValueError):
        return 400, {"ok": False, "action": name,
                     "error": "%s needs a number, got '%s'." % (name, raw_value)}
    if rule == "req" and value is None:
        return 400, {"ok": False, "action": name,
                     "error": "%s needs a value, e.g. /cmd/%s=%s" % (
                         name, name, "160" if name == "set_wpm" else "3")}

    with LOCK:
        target = primary_operator()
        if target is None:
            return 503, {"ok": False, "action": name, "value": value,
                         "error": "No operator console is connected. Open "
                                  "/?role=operator on this server first."}
        cid = uuid.uuid4().hex[:12]
        slot = {"event": threading.Event(), "reply": None}
        PENDING[cid] = slot

    broadcast({"type": "cmd", "action": name, "value": value, "id": cid, "to": target.id})
    answered = slot["event"].wait(CMD_TIMEOUT)
    with LOCK:
        PENDING.pop(cid, None)
    if not answered:
        return 504, {"ok": False, "action": name, "value": value,
                     "error": "The operator console did not answer. Is its browser "
                              "tab open and awake?"}
    reply = slot["reply"] or {}
    body = {"ok": bool(reply.get("ok")), "action": name, "value": value}
    if reply.get("error"):
        body["error"] = reply["error"]
    if reply.get("note"):
        body["note"] = reply["note"]
    body["state"] = compute_state()
    return (200 if body["ok"] else 409), body


def log_command(code, body):
    action = body.get("action") or "?"
    if body.get("value") is not None:
        action += "=%s" % body["value"]
    if body.get("ok"):
        s = body.get("state") or {}
        detail = "%s · cue %s/%s · %s wpm" % (s.get("mode"), s.get("cue"), s.get("cues"), s.get("wpm"))
        print("  ▸ %-16s %s" % (action, detail))
    else:
        print("  ! %-16s %d  %s" % (action, code, body.get("error", "")))
    sys.stdout.flush()


# ─────────────────────────────────────────────────────────────
# http
# ─────────────────────────────────────────────────────────────

class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "Prompter/1.1"

    def log_message(self, fmt, *args):
        if "--verbose" in sys.argv:
            sys.stderr.write("  %s\n" % (fmt % args))

    # -- helpers ------------------------------------------------
    def cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")

    def json_out(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.cors()
        self.end_headers()
        self.wfile.write(body)

    def text_out(self, text, code=200):
        body = text.encode()
        self.send_response(code)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.cors()
        self.end_headers()
        self.wfile.write(body)

    def read_body(self):
        try:
            n = int(self.headers.get("Content-Length", 0) or 0)
        except ValueError:
            n = 0
        return self.rfile.read(n) if n > 0 else b""

    def read_json(self):
        raw = self.read_body()
        return json.loads(raw.decode("utf-8") or "{}")

    def is_local(self):
        """True when the browser runs on this machine (loopback, or our own LAN address)."""
        addr = self.client_address[0]
        if addr in ("127.0.0.1", "::1") or addr.startswith("::ffff:127."):
            return True
        try:
            return self.connection.getsockname()[0] == addr
        except OSError:
            return False

    def do_OPTIONS(self):
        self.send_response(204)
        self.cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    # -- routes -------------------------------------------------
    def do_GET(self):
        url = urlsplit(self.path)
        path = url.path

        if path == "/sync/hello":
            with LOCK:
                r = roster()
                hello = {"ok": True, "t": now_ms(), "clients": len(CLIENTS),
                         "session": "script" in CACHE,
                         "operators": r["operators"], "displays": r["displays"]}
            self.json_out(hello)
            return

        if path == "/sync/events":
            self.stream(parse_qs(url.query))
            return

        if path.startswith("/cmd"):
            self.cmd_route(path, parse_qs(url.query), None)
            return

        self.static(path)

    def do_POST(self):
        url = urlsplit(self.path)
        path = url.path

        if path == "/sync/send":
            try:
                msg = self.read_json()
                if not isinstance(msg, dict):
                    raise ValueError
            except Exception:
                self.json_out({"error": "bad json"}, 400)
                return
            broadcast(msg)
            self.json_out({"ok": True})
            return

        if path in ("/cmd/ack", "/cmd/status", "/cmd/claim"):
            try:
                msg = self.read_json()
                if not isinstance(msg, dict):
                    raise ValueError
            except Exception:
                self.json_out({"error": "bad json"}, 400)
                return
            self.operator_post(path, msg)
            return

        if path.startswith("/cmd/"):
            self.cmd_route(path, parse_qs(url.query), self.read_body())
            return

        self.json_out({"error": "unknown endpoint"}, 404)

    # -- companion commands -------------------------------------
    def cmd_route(self, path, query, body):
        rest = unquote(path[len("/cmd"):]).strip("/")

        if rest == "":
            self.json_out({
                "ok": True,
                "usage": "GET or POST /cmd/<action>, or /cmd/<action>=<number>",
                "actions": ACTION_HELP,
                "aliases": ALIASES,
                "state": "/cmd/state",
            })
            return

        if rest == "state" or rest.startswith("state/"):
            st = compute_state()
            key = rest[len("state/"):] if rest.startswith("state/") else ""
            if not key:
                self.json_out(st)
            elif key in st:
                v = st[key]
                self.text_out("" if v is None else
                              ("true" if v is True else "false" if v is False else str(v)))
            else:
                self.json_out({"ok": False, "error": "No state key '%s'." % key,
                               "keys": sorted(st)}, 404)
            return

        # /cmd/set_wpm=160, /cmd/set_wpm/160, ?value=160, or a request body
        if "=" in rest:
            action, _, value = rest.partition("=")
        elif "/" in rest:
            action, _, value = rest.partition("/")
        else:
            action, value = rest, None
        if value is None and query:
            for k in ("value", "v", "n"):
                if k in query:
                    value = query[k][0]
                    break
        if value is None and body:
            value = self.body_value(body)

        code, out = run_command(action.strip().lower(), value)
        log_command(code, out)
        self.json_out(out, code)

    def body_value(self, body):
        text = body.decode("utf-8", "replace").strip()
        if not text:
            return None
        try:
            j = json.loads(text)
            if isinstance(j, dict):
                return j.get("value")
            return j
        except ValueError:
            pass
        form = parse_qs(text)
        if "value" in form:
            return form["value"][0]
        return text

    def operator_post(self, path, msg):
        if path == "/cmd/ack":
            with LOCK:
                slot = PENDING.get(msg.get("id"))
                if slot is not None:
                    if isinstance(msg.get("t"), dict):
                        TRANSPORT.clear()
                        TRANSPORT.update(msg["t"])
                    if isinstance(msg.get("status"), dict) and msg["status"].get("id"):
                        s = dict(msg["status"])
                        s["_at"] = time.time()
                        STATUS[s["id"]] = s
                    # the lead-in message may still be on its way: take the count from the answer
                    lead = msg.get("leadin") or 0
                    if lead and LEADIN_UNTIL[0] < now_ms():
                        LEADIN_UNTIL[0] = now_ms() + int(float(lead) * 1000)
                    elif not lead:
                        LEADIN_UNTIL[0] = 0
                    slot["reply"] = msg
                    slot["event"].set()
            self.json_out({"ok": slot is not None})
            return

        if path == "/cmd/status":
            sid = msg.get("id")
            if sid:
                msg["_at"] = time.time()
                with LOCK:
                    STATUS[sid] = msg
            self.json_out({"ok": bool(sid)})
            return

        # /cmd/claim: this console takes the deck
        with LOCK:
            CLAIM[0] = msg.get("id") or None
        broadcast(roster())
        self.json_out({"ok": True})

    # -- server-sent events -------------------------------------
    def stream(self, query):
        cid = (query.get("id") or [""])[0][:40] or uuid.uuid4().hex[:8]
        role = (query.get("role") or [""])[0]
        role = role if role in ("operator", "display") else "viewer"
        client = Client(cid, role, self.is_local())
        with LOCK:
            CLIENTS.append(client)
            # mark replayed messages, so a console that joins late adopts the
            # session quietly instead of answering it with changes of its own
            backlog = ['{"__replay":1,' + CACHE[k][1:] for k in REPLAY if k in CACHE]

        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache, no-transform")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.cors()
        self.end_headers()

        broadcast(roster())

        try:
            self.wfile.write(b"retry: 1500\n\n")
            for data in backlog:
                self.wfile.write(b"data: " + data.encode() + b"\n\n")
            self.wfile.flush()

            while True:
                try:
                    item = client.q.get(timeout=1.0)
                except queue.Empty:
                    if self.client_gone():
                        break
                    continue
                if item is None:
                    self.wfile.write(b": ping\n\n")
                else:
                    self.wfile.write(b"data: " + item.encode() + b"\n\n")
                self.wfile.flush()
        except Exception:
            pass
        finally:
            with LOCK:
                if client in CLIENTS:
                    CLIENTS.remove(client)
                if not any(c.id == cid for c in CLIENTS):
                    STATUS.pop(cid, None)
            broadcast(roster())

    def client_gone(self):
        """An event stream never sends anything after its request, so a readable
        socket with nothing to read means the browser hung up."""
        try:
            readable, _, _ = select.select([self.connection], [], [], 0)
            if not readable:
                return False
            return self.connection.recv(1, socket.MSG_PEEK) == b""
        except (OSError, ValueError):
            return True

    # -- static files -------------------------------------------
    def static(self, path):
        root = os.path.realpath(self.server.root)
        rel = "teleprompter.html" if path in ("/", "") else unquote(path).lstrip("/")
        full = os.path.realpath(os.path.join(root, rel))
        try:
            inside = os.path.commonpath([root, full]) == root
        except ValueError:
            inside = False
        if not inside or not os.path.isfile(full):
            body = b"Not found. Put teleprompter.html next to prompter_server.py."
            self.send_response(404)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        ctype = mimetypes.guess_type(full)[0] or "application/octet-stream"
        with open(full, "rb") as f:
            body = f.read()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.cors()
        self.end_headers()
        self.wfile.write(body)


# ─────────────────────────────────────────────────────────────
# start up
# ─────────────────────────────────────────────────────────────

class Server(ThreadingHTTPServer):
    daemon_threads = True

    def server_bind(self):
        # HTTPServer would look up our hostname here, which can hang for
        # seconds on venue WiFi with no working DNS. We never need it.
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = self.server_address[:2]


class DualStackServer(Server):
    """Listens on IPv6 and IPv4 at once, so http://localhost works whichever
    address the client resolves it to."""
    address_family = socket.AF_INET6

    def server_bind(self):
        self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        super().server_bind()


def make_server(port):
    try:
        return DualStackServer(("::", port), Handler)
    except OSError as e:
        if e.errno == errno.EADDRINUSE:
            raise
    except (AttributeError, ValueError):
        pass
    return Server(("0.0.0.0", port), Handler)


def lan_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--dir", default=os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    try:
        srv = make_server(args.port)
    except OSError as e:
        if e.errno == errno.EADDRINUSE:
            print("")
            print("  ! Port %d is already in use." % args.port)
            print("    If Prompter is already running, open http://localhost:%d/?role=operator" % args.port)
            print("    Otherwise start on another port:  python3 prompter_server.py --port %d" % (args.port + 1))
            print("")
            sys.exit(1)
        raise
    srv.root = args.dir

    threading.Thread(target=heartbeat, daemon=True).start()

    ip = lan_ip()
    base = "http://%s:%d" % (ip, args.port)
    line = "─" * 52
    print("")
    print("  ▮ PROMPTER")
    print("  " + line)
    print("  Operator      %s/?role=operator" % base)
    print("  Talent screen %s/?role=display" % base)
    print("  Companion     http://localhost:%d/cmd/<action>" % args.port)
    print("  " + line)
    print("  Serving from  %s" % args.dir)
    print("  Stop with     Ctrl-C")
    print("")
    sys.stdout.flush()

    if not os.path.isfile(os.path.join(args.dir, "teleprompter.html")):
        print("  ! teleprompter.html is not in that folder yet.\n")

    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n  Stopped.\n")


if __name__ == "__main__":
    main()
