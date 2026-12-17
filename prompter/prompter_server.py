#!/usr/bin/env python3
"""
Prompter sync server
====================

Lets several devices on the same network drive one teleprompter session:
the iPad in the camera hood shows the text, your phone in your pocket
scrolls it, the laptop keeps the script.

Nothing to install. Python 3.7 or newer, standard library only.

    python3 prompter_server.py

Then open the address it prints. Keep teleprompter.html in the same folder.

    --port 8080     change the port
    --dir  .        folder to serve teleprompter.html from
"""

import argparse
import json
import mimetypes
import os
import queue
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ─────────────────────────────────────────────────────────────
# session state
# ─────────────────────────────────────────────────────────────

LOCK = threading.Lock()
CLIENTS = []              # list of queue.Queue, one per connected device
CACHE = {}                # last message of each type, replayed to new arrivals
REPLAY = ("script", "style", "transport", "viewport")


def broadcast(msg):
    """Push a message to every connected device."""
    msg["__t"] = int(time.time() * 1000)
    data = json.dumps(msg, separators=(",", ":"))
    with LOCK:
        if msg.get("type") in REPLAY:
            CACHE[msg["type"]] = data
        dead = []
        for q in CLIENTS:
            try:
                q.put_nowait(data)
            except queue.Full:
                dead.append(q)
        for q in dead:
            CLIENTS.remove(q)


def heartbeat():
    """Comment frames keep the stream open through sleepy WiFi."""
    while True:
        time.sleep(15)
        with LOCK:
            for q in CLIENTS:
                try:
                    q.put_nowait(None)
                except queue.Full:
                    pass


# ─────────────────────────────────────────────────────────────
# http
# ─────────────────────────────────────────────────────────────

class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "Prompter/1.0"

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

    def do_OPTIONS(self):
        self.send_response(204)
        self.cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    # -- routes -------------------------------------------------
    def do_GET(self):
        path = self.path.split("?", 1)[0]

        if path == "/sync/hello":
            self.json_out({"ok": True, "t": int(time.time() * 1000),
                           "clients": len(CLIENTS)})
            return

        if path == "/sync/events":
            self.stream()
            return

        self.static(path)

    def do_POST(self):
        if self.path.split("?", 1)[0] != "/sync/send":
            self.json_out({"error": "unknown endpoint"}, 404)
            return
        try:
            n = int(self.headers.get("Content-Length", 0))
            msg = json.loads(self.rfile.read(n) or b"{}")
        except Exception:
            self.json_out({"error": "bad json"}, 400)
            return
        broadcast(msg)
        self.json_out({"ok": True})

    # -- server-sent events -------------------------------------
    def stream(self):
        q = queue.Queue(maxsize=256)
        with LOCK:
            CLIENTS.append(q)
            backlog = [CACHE[k] for k in REPLAY if k in CACHE]

        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache, no-transform")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.cors()
        self.end_headers()

        try:
            self.wfile.write(b"retry: 1500\n\n")
            for data in backlog:
                self.wfile.write(b"data: " + data.encode() + b"\n\n")
            self.wfile.flush()

            while True:
                item = q.get()
                if item is None:
                    self.wfile.write(b": ping\n\n")
                else:
                    self.wfile.write(b"data: " + item.encode() + b"\n\n")
                self.wfile.flush()
        except Exception:
            pass
        finally:
            with LOCK:
                if q in CLIENTS:
                    CLIENTS.remove(q)

    # -- static files -------------------------------------------
    def static(self, path):
        root = self.server.root
        rel = "teleprompter.html" if path in ("/", "") else path.lstrip("/")
        full = os.path.realpath(os.path.join(root, rel))
        if not full.startswith(os.path.realpath(root)) or not os.path.isfile(full):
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

    srv = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    srv.root = args.dir
    srv.daemon_threads = True

    threading.Thread(target=heartbeat, daemon=True).start()

    ip = lan_ip()
    base = "http://%s:%d" % (ip, args.port)
    line = "─" * 52
    print("")
    print("  ▮ PROMPTER")
    print("  " + line)
    print("  Operator      %s/?role=operator" % base)
    print("  Talent screen %s/?role=display" % base)
    print("  " + line)
    print("  Serving from  %s" % args.dir)
    print("  Stop with     Ctrl-C")
    print("")

    if not os.path.isfile(os.path.join(args.dir, "teleprompter.html")):
        print("  ! teleprompter.html is not in that folder yet.\n")

    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n  Stopped.\n")


if __name__ == "__main__":
    main()
