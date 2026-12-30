#!/usr/bin/env python3
"""
RAV4 watch for Bronte Auto Services (Burlington).

Reads the dealer's vehicle sitemap, which lists only unsold cars, and sends an
ntfy push when a Toyota SUV (RAV4, Highlander, etc.) appears or changes price.
Standard library only. Forces IPv4, because this NAS times out over IPv6.

  NTFY_TOPIC=your-topic /bin/python3 rav4_watch.py --once    one check (Task Scheduler)
  NTFY_TOPIC=your-topic /bin/python3 rav4_watch.py --test    send a test push
  /bin/python3 rav4_watch.py --probe                         list what it sees, send nothing
"""
import argparse
import html
import json
import os
import re
import socket
import sys
import time
import urllib.request
from html.parser import HTMLParser

# ---------------------------------------------------------------- settings
MAX_PRICE = 15000        # "in budget" ceiling, before HST
HST = 0.13

# Any Toyota SUV: loud alert at any price. Over-budget ones are labelled as such.
PRIMARY = [r"\brav[\s-]?4\b", r"\bhighlander\b", r"\bvenza\b", r"\b4[\s-]?runner\b",
           r"\bc-?hr\b", r"\bcorolla[\s-]cross\b", r"\bsequoia\b", r"\bfj[\s-]?cruiser\b",
           r"\bland[\s-]?cruiser\b", r"\bbz4x\b", r"\bcrown signia\b"]

# Normal alert, only when in budget or when no price is posted.
# Add other makes here if you like, e.g. r"\bcr-?v\b", r"\bforester\b"
SECONDARY = []

HEARTBEAT_DAYS = 7       # silent "still running" message
FAILS_BEFORE_ALERT = 8   # about 2 hours at one check per 15 minutes
# -------------------------------------------------------------------------

BASE = os.environ.get("WATCH_BASE",
                      "https://bronte-auto-services-inc.autodealerswebsite.com")
SITEMAP = BASE + "/sitemap-vehicles.xml"
# For tapping through from a general alert. Not scraped: it needs JavaScript.
INVENTORY = BASE + "/all-inventory?sort=make-asc&perPage=100"
NTFY = os.environ.get("NTFY_SERVER", "https://ntfy.sh")
TOPIC = os.environ.get("NTFY_TOPIC", "").strip()
STATE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "rav4_state.json")
PHONE = "(647) 409-6177"
UA = "Mozilla/5.0 (compatible; personal-rav4-watch/1.0)"

_getaddrinfo = socket.getaddrinfo


def _ipv4_only(host, port, family=0, type=0, proto=0, flags=0):
    return _getaddrinfo(host, port, socket.AF_INET, type, proto, flags)


socket.getaddrinfo = _ipv4_only


def log(msg):
    print(time.strftime("%Y-%m-%d %H:%M:%S"), msg, flush=True)


def fetch(url):
    req = urllib.request.Request(url, headers={"User-Agent": UA, "Cache-Control": "no-cache"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return r.read().decode("utf-8", "replace")


def push(title, message, priority=3, click=None, tags=None):
    """True when delivered. Callers only record state after a True."""
    log("[ALERT] %s | %s" % (title, message.replace("\n", " / ")))
    if not TOPIC:
        log("  NTFY_TOPIC not set, console only")
        return False
    body = {"topic": TOPIC, "title": title, "message": message, "priority": priority}
    if click:
        body["click"] = click
    if tags:
        body["tags"] = tags
    req = urllib.request.Request(NTFY, data=json.dumps(body).encode("utf-8"),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=30):
            return True
    except Exception as e:
        log("  ntfy failed, will retry next run: %s" % e)
        return False


def read_sitemap():
    """{url: title} for every unsold car. Raises if the page looks wrong."""
    xml = fetch(SITEMAP)
    if "<urlset" not in xml:
        raise RuntimeError("vehicle sitemap is not in the expected format")
    cars = {}
    for block in re.findall(r"<url>(.*?)</url>", xml, re.S):
        loc = re.search(r"<loc>\s*(.*?)\s*</loc>", block, re.S)
        if not loc or "/vehicle/" not in loc.group(1):
            continue
        name = re.search(r"<!--\s*(.*?)\s*-->", block, re.S)
        cars[html.unescape(loc.group(1))] = html.unescape(name.group(1)) if name else ""
    if not cars:
        raise RuntimeError("vehicle sitemap lists no cars")
    return cars


class Page(HTMLParser):
    """Collects <title>, the first <h1> and the meta description."""

    def __init__(self):
        HTMLParser.__init__(self, convert_charrefs=True)
        self.title = self.h1 = self.desc = ""
        self._in = None
        self._skip = 0
        self._h1_done = False

    def handle_starttag(self, tag, attrs):
        a = dict(attrs)
        if tag in ("script", "style"):
            self._skip += 1
        elif tag == "meta" and (a.get("name") or "").lower() == "description":
            self.desc = a.get("content") or ""
        elif tag == "title" and not self.title:
            self._in = "title"
        elif tag == "h1" and not self._h1_done:
            self._in = "h1"

    def handle_endtag(self, tag):
        if tag in ("script", "style") and self._skip:
            self._skip -= 1
        elif tag == self._in:
            self._h1_done = self._h1_done or tag == "h1"
            self._in = None

    def handle_data(self, data):
        if self._skip:
            return
        if self._in == "title":
            self.title += data
            return
        if self._in == "h1":
            self.h1 += data


def read_vehicle(url):
    p = Page()
    p.feed(fetch(url))
    price = km = None
    # Meta description only: page text also lists similar cars, so a car with
    # no posted price would otherwise pick up another car's price.
    for m in re.findall(r"\$\s?(\d{1,3}(?:,\d{3})+|\d{4,6})", p.desc):
        value = int(m.replace(",", ""))
        if value >= 1500:
            price = value
            break
    m = re.search(r"(\d{1,3}(?:,\d{3})+|\d{4,6})\s?km\b", p.desc, re.I)
    if m:
        km = int(m.group(1).replace(",", ""))
    return {"page_title": " ".join(p.title.split()), "h1": " ".join(p.h1.split()),
            "price": price, "km": km}


def classify(*names):
    # Names only. Descriptions and "similar vehicles" could mention a RAV4.
    text = " ".join(n for n in names if n)
    if any(re.search(p, text, re.I) for p in PRIMARY):
        return "primary"
    if any(re.search(p, text, re.I) for p in SECONDARY):
        return "secondary"
    return "other"


def money(n):
    return "${:,}".format(n)


def details(car):
    out = []
    if car["price"]:
        note = "" if car["price"] <= MAX_PRICE else " (over your %s cap)" % money(MAX_PRICE)
        out.append("%s + HST = about %s%s" % (
            money(car["price"]), money(int(round(car["price"] * (1 + HST)))), note))
    else:
        out.append("No price posted")
    if car["km"]:
        out.append("{:,} km".format(car["km"]))
    out.append("Bronte Auto: " + PHONE)
    return "\n".join(out)


def load_state():
    try:
        with open(STATE) as f:
            return json.load(f)
    except (IOError, OSError, ValueError):
        return {"cars": {}, "fails": 0, "heartbeat": 0}


def save_state(state):
    tmp = STATE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(state, f, indent=1, sort_keys=True)
    os.replace(tmp, STATE)


def check():
    state = load_state()
    cars = state["cars"]
    try:
        listed = read_sitemap()
    except Exception as e:
        state["fails"] = state.get("fails", 0) + 1
        log("check failed (%d in a row): %s" % (state["fails"], e))
        if state["fails"] >= FAILS_BEFORE_ALERT and not state.get("fail_sent"):
            state["fail_sent"] = push("RAV4 watch can't read the dealer site",
                                      "%s\nCheck the site by hand for now." % e,
                                      3, INVENTORY, ["warning"])
        save_state(state)
        return 1
    state["fails"] = 0
    state["fail_sent"] = False

    for url, name in listed.items():
        old = cars.get(url)
        if old and old["kind"] == "other":
            continue                      # already looked at, not of interest
        try:
            info = read_vehicle(url)
        except Exception as e:
            log("could not open %s: %s" % (url, e))
            if old or classify(name) == "other":
                continue                  # try again next run
            info = {"page_title": "", "h1": "", "price": None, "km": None}
        time.sleep(0.5)

        name = name or info["h1"] or info["page_title"] or "Unnamed listing"
        car = {"name": name, "price": info["price"], "km": info["km"],
               "kind": classify(name, info["h1"], info["page_title"]), "alerted": False}
        in_budget = car["price"] is None or car["price"] <= MAX_PRICE
        wanted = car["kind"] == "primary" or (car["kind"] == "secondary" and in_budget)

        if old and old.get("alerted"):
            car["alerted"] = True
            if car["price"] is None:
                car["price"] = old["price"]        # ignore a one-off misread
            elif car["price"] != old["price"]:
                if old["price"] is None:
                    head = "Price posted: "
                else:
                    head = "Price drop: " if car["price"] < old["price"] else "Price up: "
                was = "" if old["price"] is None else "Was %s\n" % money(old["price"])
                if not push(head + name, was + details(car),
                            4 if head != "Price up: " else 2, url, ["red_car"]):
                    car["price"] = old["price"]    # retry next run
        elif wanted:
            loud = car["kind"] == "primary"
            car["alerted"] = push(("Toyota SUV at Bronte: " if loud else "Car at Bronte: ") + name,
                                  details(car), 5 if loud and in_budget else 4 if loud else 3,
                                  url, ["red_car"])
        cars[url] = car

    for url in [u for u in cars if u not in listed]:
        gone = cars[url]
        if gone.get("alerted") and not push("Sold or removed: " + gone["name"],
                                            "No longer in Bronte's available list.",
                                            2, url, ["wave"]):
            continue
        del cars[url]

    matches = [c for c in cars.values() if c["kind"] == "primary"]
    log("OK: %d cars available, %d Toyota SUV" % (len(listed), len(matches)))
    if time.time() - state.get("heartbeat", 0) > HEARTBEAT_DAYS * 86400:
        if push("RAV4 watch is running",
                "%d cars available at Bronte, %d Toyota SUV." % (len(listed), len(matches)), 1):
            state["heartbeat"] = time.time()
    save_state(state)
    return 0


def probe():
    listed = read_sitemap()
    print("%d cars available:" % len(listed))
    for url, name in listed.items():
        info = read_vehicle(url)
        kind = classify(name, info["h1"], info["page_title"])
        print("  %-9s %-9s %-11s %s" % (
            {"primary": "TOYOTASUV", "secondary": "OTHERSUV", "other": "-"}[kind],
            money(info["price"]) if info["price"] else "no price",
            "{:,} km".format(info["km"]) if info["km"] else "? km", name or info["h1"]))
        time.sleep(0.5)
    return 0


def main():
    ap = argparse.ArgumentParser(description="RAV4 watch for Bronte Auto Services")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--once", action="store_true", help="run one check")
    g.add_argument("--test", action="store_true", help="send a test push")
    g.add_argument("--probe", action="store_true", help="list current cars, send nothing")
    a = ap.parse_args()
    if a.test:
        return 0 if push("RAV4 watch test", "Alerts from the NAS are working.", 4,
                         INVENTORY, ["red_car"]) else 1
    return probe() if a.probe else check()


if __name__ == "__main__":
    sys.exit(main())
