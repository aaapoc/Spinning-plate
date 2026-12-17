#!/usr/bin/env node
/*
 * Teleprompter server — run this on the MacBook.
 *
 *   node server.js            start on port 7070
 *   node server.js --open     start and open the editor in your browser
 *   PORT=8080 node server.js  use another port
 *
 * It serves the pages to every device on the same network and keeps them in
 * sync over WebSockets. No internet connection and no npm packages are needed:
 * everything here is built into Node.js.
 */
'use strict';

const http = require('http');
const fs = require('fs');
const path = require('path');
const crypto = require('crypto');
const os = require('os');
const { execFile, execFileSync } = require('child_process');
const S = require('./public/js/shared.js');

const PORT = Number(process.env.PORT) || 7070;
const HOST = process.env.HOST || '0.0.0.0';
const PUBLIC = path.join(__dirname, 'public');
const DATA_DIR = process.env.TP_DATA_DIR || path.join(__dirname, 'data');
const DATA_FILE = path.join(DATA_DIR, 'library.json');
const OPEN_BROWSER = process.argv.includes('--open');

const MAX_MESSAGE = 8 * 1024 * 1024; // largest WebSocket message accepted
const MAX_SCRIPT = 2 * 1024 * 1024; // largest script, in characters
const REANCHOR_MS = 3000; // while playing, resync every screen this often

const now = () => performance.now();

/* ------------------------------------------------------------------------ */
/* Script library (saved to data/library.json)                               */
/* ------------------------------------------------------------------------ */

const SAMPLE_SCRIPT = `# Welcome
Welcome to your teleprompter.
This is a sample script, so you can try everything before the shoot.
[Lines in square brackets are notes for the talent. They're shown, but not counted as words.]

# The remote
Press play on the remote, and the text starts to scroll.
Tap faster or slower until the scroll matches the talent's pace.
If a take goes wrong, tap *Retake*. The script jumps back to where you pressed play, and waits.

# Cue points
Any line that starts with a hash sign and a space becomes a cue point.
Cue points appear on the remote, so you can jump straight to any section.
Turn on "Stop at cues" and the prompter pauses by itself at the end of each section.

# Live edits
Change the script on the MacBook at any time.
The prompter updates instantly, and keeps the talent on the same line.

# Wrap
That's it. Delete this script, paste in your own, and have a great shoot.
`;

function newId() {
  return crypto.randomBytes(6).toString('hex');
}

function makeScript(title, text) {
  const t = S.normalizeText(text || '').slice(0, MAX_SCRIPT);
  return {
    id: newId(),
    title: String(title || 'Untitled script').slice(0, 200),
    text: t,
    words: S.parseScript(t).totalWords,
    updatedAt: Date.now(),
    lastPos: 0,
  };
}

function loadStore() {
  try {
    const raw = JSON.parse(fs.readFileSync(DATA_FILE, 'utf8'));
    const scripts = Array.isArray(raw.scripts)
      ? raw.scripts
          .filter((s) => s && typeof s.text === 'string')
          .map((s) => ({
            id: typeof s.id === 'string' ? s.id : newId(),
            title: String(s.title || 'Untitled script').slice(0, 200),
            text: S.normalizeText(s.text),
            words: S.parseScript(s.text).totalWords,
            updatedAt: Number(s.updatedAt) || Date.now(),
            lastPos: Number(s.lastPos) || 0,
          }))
      : [];
    if (scripts.length) {
      return {
        scripts,
        activeId: scripts.some((s) => s.id === raw.activeId) ? raw.activeId : scripts[0].id,
        settings: S.sanitizeSettings(raw.settings),
        wpm: S.clamp(Number(raw.wpm) || S.SPEED.default, S.SPEED.min, S.SPEED.max),
      };
    }
  } catch (err) {
    if (err.code !== 'ENOENT') {
      const backup = DATA_FILE + '.broken-' + Date.now();
      try {
        fs.renameSync(DATA_FILE, backup);
        console.warn(`Could not read ${DATA_FILE} (${err.message}). Saved a copy as ${backup}.`);
      } catch (_) {
        console.warn(`Could not read ${DATA_FILE}: ${err.message}`);
      }
    }
  }
  const first = makeScript('Welcome: how this works', SAMPLE_SCRIPT);
  return { scripts: [first], activeId: first.id, settings: S.sanitizeSettings({}), wpm: S.SPEED.default };
}

const store = loadStore();
let saveTimer = null;

function scheduleSave() {
  clearTimeout(saveTimer);
  saveTimer = setTimeout(saveNow, 400);
}

function saveNow() {
  clearTimeout(saveTimer);
  saveTimer = null;
  try {
    const active = activeScript();
    if (active) active.lastPos = currentP(now());
    store.wpm = T.wpm;
    fs.mkdirSync(DATA_DIR, { recursive: true });
    const tmp = DATA_FILE + '.tmp';
    fs.writeFileSync(tmp, JSON.stringify(store, null, 2));
    fs.renameSync(tmp, DATA_FILE);
  } catch (err) {
    console.error('Could not save the script library:', err.message);
  }
}

function activeScript() {
  return store.scripts.find((s) => s.id === store.activeId) || null;
}

function libraryList() {
  return store.scripts.map((s) => ({
    id: s.id,
    title: s.title,
    words: s.words,
    updatedAt: s.updatedAt,
  }));
}

/* ------------------------------------------------------------------------ */
/* Playback state                                                            */
/* ------------------------------------------------------------------------ */

let parsed = S.parseScript(activeScript().text);
let rev = 1;

const T = {
  playing: false,
  wpm: store.wpm,
  anchor: S.clamp(activeScript().lastPos || 0, 0, parsed.blocks.length),
  t0: 0,
  stopAt: null,
  takeStart: null,
  seq: 1,
};

let stopTimer = null;
let lastMetrics = null;
let estimateCache = null;

function scriptPayload() {
  const s = activeScript();
  return { id: s.id, title: s.title, text: s.text, rev };
}

function transportPayload() {
  return {
    playing: T.playing,
    wpm: T.wpm,
    anchor: T.anchor,
    t0: T.t0,
    stopAt: T.stopAt,
    takeStart: T.takeStart,
    seq: T.seq,
  };
}

/** Layout used for server-side timing: the prompter's, else any screen's. */
function M() {
  const n = parsed.blocks.length;
  let best = null;
  let bestRank = Infinity;
  for (const c of conns) {
    if (!c.metrics || c.metrics.tops.length !== n) continue;
    const rank = ROLE_RANK[c.role] ?? 9;
    if (rank < bestRank) {
      best = c.metrics;
      bestRank = rank;
    }
  }
  if (best) {
    lastMetrics = best;
    return best;
  }
  if (lastMetrics && lastMetrics.tops.length === n) return lastMetrics;
  const key = rev + '|' + JSON.stringify(store.settings);
  if (!estimateCache || estimateCache.key !== key) {
    estimateCache = { key, m: S.estimateMetrics(parsed, store.settings) };
  }
  return estimateCache.m;
}

function currentP(t) {
  return T.playing ? S.posAt(t, T, M()) : T.anchor;
}

/** Fold elapsed scrolling into the anchor so later changes start from "now". */
function reanchor(t) {
  if (T.playing && t >= T.t0) {
    T.anchor = S.posAt(t, T, M());
    T.t0 = t;
  }
}

function computeStop(t) {
  if (!T.playing || !store.settings.autoStop) {
    T.stopAt = null;
    return;
  }
  const m = M();
  const cur = S.emAt(Math.max(t, T.t0), Object.assign({}, T, { stopAt: null }), m);
  const next = parsed.cues.find((c) => S.toEm(c.pos, m) > cur + 0.05);
  T.stopAt = next ? next.pos : null;
}

function schedule(t) {
  clearTimeout(stopTimer);
  stopTimer = null;
  if (!T.playing) return;
  const m = M();
  const target = T.stopAt != null ? S.toEm(T.stopAt, m) : m.docLen;
  const start = S.emAt(Math.max(t, T.t0), T, m);
  const v = S.emPerSec(T.wpm, m);
  const wait = Math.max(0, T.t0 - t) + Math.max(0, ((target - start) / v) * 1000);
  stopTimer = setTimeout(onStopTimer, Math.min(wait + 15, 2 ** 31 - 1));
}

function onStopTimer() {
  const t = now();
  const m = M();
  const target = T.stopAt != null ? S.toEm(T.stopAt, m) : m.docLen;
  if (S.emAt(t, T, m) >= target - 0.02) {
    T.anchor = T.stopAt != null ? T.stopAt : parsed.blocks.length;
    T.playing = false;
    T.stopAt = null;
    T.seq++;
    broadcast({ type: 'transport', transport: transportPayload(), reason: 'autostop' });
    scheduleSave();
  } else {
    schedule(t);
  }
}

function play(t) {
  if (T.playing) return;
  T.playing = true;
  T.t0 = t + (store.settings.countdown || 0) * 1000;
  T.takeStart = T.anchor;
  computeStop(t);
  schedule(t);
}

function pause(t) {
  if (!T.playing) return;
  T.anchor = currentP(t);
  T.playing = false;
  T.stopAt = null;
  schedule(t);
}

function setSpeed(t, wpm) {
  if (!Number.isFinite(wpm)) return;
  reanchor(t);
  T.wpm = Math.round(S.clamp(wpm, S.SPEED.min, S.SPEED.max));
  schedule(t);
}

function seek(t, P, opts) {
  if (!Number.isFinite(P)) return;
  T.anchor = S.clamp(P, 0, parsed.blocks.length);
  if (opts && opts.pause) {
    T.playing = false;
    T.stopAt = null;
  } else if (T.playing && t >= T.t0) {
    T.t0 = t;
  }
  computeStop(t);
  schedule(t);
}

function nudge(t, deltaEm) {
  if (!Number.isFinite(deltaEm)) return;
  const m = M();
  const em = S.clamp(S.emAt(t, T, m) + S.clamp(deltaEm, -1000, 1000), 0, m.docLen);
  seek(t, S.fromEm(em, m));
}

function prevCue(t) {
  const m = M();
  const curEm = S.emAt(t, T, m);
  const tolerance = (m.lineEm || 1.35) * 1.5;
  let target = 0;
  for (const c of parsed.cues) {
    const e = S.toEm(c.pos, m);
    if (e < curEm - tolerance) target = c.pos;
    else break;
  }
  seek(t, target, { pause: true });
}

function nextCue(t) {
  const m = M();
  const curEm = S.emAt(t, T, m);
  const next = parsed.cues.find((c) => S.toEm(c.pos, m) > curEm + 0.05);
  if (next) seek(t, next.pos, { pause: true });
}

function retake(t) {
  let target = T.takeStart;
  if (target == null) {
    const sec = S.sectionAt(currentP(t), parsed.cues);
    target = sec >= 0 ? parsed.cues[sec].pos : 0;
  }
  seek(t, target, { pause: true });
}

/* Periodic resync while scrolling, so previews converge on the prompter. */
setInterval(() => {
  if (!T.playing) return;
  const t = now();
  if (t < T.t0) return;
  reanchor(t);
  T.seq++;
  broadcast({ type: 'transport', transport: transportPayload() });
}, REANCHOR_MS);

/* ------------------------------------------------------------------------ */
/* Client messages                                                           */
/* ------------------------------------------------------------------------ */

const ROLES = ['editor', 'prompter', 'remote', 'home'];
const ROLE_RANK = { prompter: 0, editor: 1, remote: 2, home: 3 };
const conns = new Set();
let connCounter = 0;

function clientList() {
  return [...conns]
    .filter((c) => c.role !== 'unknown')
    .map((c) => ({ id: c.id, role: c.role, device: c.device, viewport: c.viewport || null }));
}

function broadcast(msg, except) {
  const data = Buffer.from(JSON.stringify(msg));
  for (const c of conns) if (c !== except && c.ready) c.sendRaw(data);
}

let clientsTimer = null;
function broadcastClients() {
  clearTimeout(clientsTimer);
  clientsTimer = setTimeout(() => broadcast({ type: 'clients', clients: clientList() }), 60);
}

function handle(conn, msg) {
  if (!msg || typeof msg.type !== 'string') return;
  const t = now();
  switch (msg.type) {
    case 'hello': {
      conn.role = ROLES.includes(msg.role) ? msg.role : 'home';
      conn.device = String(msg.device || 'Device').slice(0, 40);
      conn.clientId = String(msg.id || conn.id).slice(0, 64);
      conn.ready = true;
      conn.send({
        type: 'hello',
        you: conn.id,
        serverTime: t,
        settings: store.settings,
        script: scriptPayload(),
        transport: transportPayload(),
        library: libraryList(),
        activeId: store.activeId,
        clients: clientList(),
      });
      broadcastClients();
      return;
    }
    case 'ping':
      conn.send({ type: 'pong', c: msg.c, s: now() });
      return;
    case 'cmd':
      return runCommand(conn, msg, t);
    case 'metrics':
      return onMetrics(conn, msg, t);
    case 'settings':
      return onSettings(conn, msg, t);
    case 'script:update':
      return onScriptUpdate(conn, msg, t);
    case 'script:create': {
      const s = makeScript(msg.title, msg.text);
      store.scripts.unshift(s);
      selectScript(s.id, t, conn);
      return;
    }
    case 'script:select':
      return selectScript(String(msg.id), t, conn);
    case 'script:delete':
      return deleteScript(String(msg.id), t, conn);
    default:
  }
}

function runCommand(conn, msg, t) {
  const v = Number(msg.value);
  switch (msg.action) {
    case 'play':
      play(t);
      break;
    case 'pause':
      pause(t);
      break;
    case 'toggle':
      if (T.playing) pause(t);
      else play(t);
      break;
    case 'speed':
      setSpeed(t, v);
      break;
    case 'speedBy':
      setSpeed(t, T.wpm + v);
      break;
    case 'nudge':
      nudge(t, v);
      break;
    case 'seek':
      seek(t, v, { pause: !!msg.pause });
      break;
    case 'cue': {
      const c = parsed.cues[v | 0];
      if (c) seek(t, c.pos, { pause: true });
      break;
    }
    case 'prevCue':
      prevCue(t);
      break;
    case 'nextCue':
      nextCue(t);
      break;
    case 'retake':
      retake(t);
      break;
    case 'top':
      seek(t, 0, { pause: true });
      break;
    default:
      return;
  }
  T.seq++;
  broadcast({ type: 'transport', transport: transportPayload(), by: conn.clientId, n: msg.n });
  scheduleSave();
}

function onMetrics(conn, msg, t) {
  const tops = Array.isArray(msg.tops) ? msg.tops : null;
  const docLen = Number(msg.docLen);
  if (!tops || tops.length > 200000 || !Number.isFinite(docLen)) return;
  for (let i = 0; i < tops.length; i++) if (!Number.isFinite(tops[i])) return;
  const before = M();
  conn.metrics = {
    tops,
    docLen,
    lineEm: Number(msg.lineEm) || 1.35,
    wordsPerEm: S.clamp(Number(msg.wordsPerEm) || S.DEFAULT_WORDS_PER_EM, 0.05, 3),
  };
  const vp = msg.viewport;
  if (vp && Number.isFinite(vp.w) && Number.isFinite(vp.h)) {
    const next = { w: Math.round(vp.w), h: Math.round(vp.h) };
    if (!conn.viewport || conn.viewport.w !== next.w || conn.viewport.h !== next.h) {
      conn.viewport = next;
      broadcastClients();
    }
  }
  if (M() !== before && T.playing) schedule(t);
}

function onSettings(conn, msg, t) {
  reanchor(t);
  const patch = msg.patch || {};
  store.settings = S.sanitizeSettings(patch, store.settings);
  estimateCache = null;
  if ('autoStop' in patch) computeStop(t);
  schedule(t);
  T.seq++;
  broadcast({ type: 'settings', settings: store.settings, transport: transportPayload(), by: conn.clientId });
  scheduleSave();
}

function onScriptUpdate(conn, msg, t) {
  const s = activeScript();
  if (!s || msg.id !== s.id) return;
  let libChanged = false;
  if (typeof msg.title === 'string') {
    const title = msg.title.slice(0, 200);
    if (title !== s.title) {
      s.title = title;
      libChanged = true;
    }
  }
  if (typeof msg.text === 'string') {
    const text = S.normalizeText(msg.text).slice(0, MAX_SCRIPT);
    if (text !== s.text) {
      const cur = currentP(t);
      const take = T.takeStart;
      T.anchor = S.remapPos(cur, s.text, text);
      if (take != null) T.takeStart = S.remapPos(take, s.text, text);
      if (T.playing && t >= T.t0) T.t0 = t;
      s.text = text;
      parsed = S.parseScript(text);
      s.words = parsed.totalWords;
      rev++;
      computeStop(t);
      schedule(t);
      T.seq++;
      libChanged = true;
    }
  }
  s.updatedAt = Date.now();
  broadcast({ type: 'script', script: scriptPayload(), transport: transportPayload(), by: conn.clientId });
  if (libChanged) broadcast({ type: 'library', library: libraryList(), activeId: store.activeId });
  scheduleSave();
}

function selectScript(id, t, conn) {
  const next = store.scripts.find((s) => s.id === id);
  if (!next) return;
  const prev = activeScript();
  if (prev) prev.lastPos = currentP(t);
  T.playing = false;
  T.stopAt = null;
  store.activeId = next.id;
  parsed = S.parseScript(next.text);
  rev++;
  T.anchor = S.clamp(next.lastPos || 0, 0, parsed.blocks.length);
  T.takeStart = null;
  T.seq++;
  schedule(t);
  broadcast({
    type: 'script',
    script: scriptPayload(),
    transport: transportPayload(),
    by: conn ? conn.clientId : null,
  });
  broadcast({ type: 'library', library: libraryList(), activeId: store.activeId });
  scheduleSave();
}

function deleteScript(id, t, conn) {
  const idx = store.scripts.findIndex((s) => s.id === id);
  if (idx < 0) return;
  store.scripts.splice(idx, 1);
  if (!store.scripts.length) store.scripts.push(makeScript('Untitled script', ''));
  if (store.activeId === id) {
    store.activeId = null;
    selectScript(store.scripts[Math.min(idx, store.scripts.length - 1)].id, t, conn);
  } else {
    broadcast({ type: 'library', library: libraryList(), activeId: store.activeId });
    scheduleSave();
  }
}

/* ------------------------------------------------------------------------ */
/* Minimal WebSocket server (RFC 6455), so no npm install is needed           */
/* ------------------------------------------------------------------------ */

const WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11';

class Conn {
  constructor(socket) {
    this.socket = socket;
    this.id = ++connCounter;
    this.role = 'unknown';
    this.device = 'Device';
    this.clientId = String(this.id);
    this.ready = false;
    this.closed = false;
    this.metrics = null;
    this.viewport = null;
    this.buf = Buffer.alloc(0);
    this.frags = [];
    this.fragOp = 0;
    this.fragLen = 0;
    this.lastSeen = Date.now();
    socket.setNoDelay(true);
    socket.on('data', (d) => this.onData(d));
    socket.on('close', () => this.destroy());
    socket.on('error', () => this.destroy());
  }

  onData(chunk) {
    this.lastSeen = Date.now();
    this.buf = this.buf.length ? Buffer.concat([this.buf, chunk]) : chunk;
    while (!this.closed) {
      const b = this.buf;
      if (b.length < 2) return;
      const fin = (b[0] & 0x80) !== 0;
      const op = b[0] & 0x0f;
      const masked = (b[1] & 0x80) !== 0;
      let len = b[1] & 0x7f;
      let off = 2;
      if (len === 126) {
        if (b.length < 4) return;
        len = b.readUInt16BE(2);
        off = 4;
      } else if (len === 127) {
        if (b.length < 10) return;
        const big = b.readBigUInt64BE(2);
        if (big > BigInt(MAX_MESSAGE)) return this.fail(1009);
        len = Number(big);
        off = 10;
      }
      if (len > MAX_MESSAGE) return this.fail(1009);
      if (!masked) return this.fail(1002);
      if (b.length < off + 4 + len) return;
      const mask = b.subarray(off, off + 4);
      off += 4;
      const payload = Buffer.from(b.subarray(off, off + len));
      for (let i = 0; i < len; i++) payload[i] ^= mask[i & 3];
      this.buf = b.subarray(off + len);
      this.onFrame(fin, op, payload);
    }
  }

  onFrame(fin, op, payload) {
    switch (op) {
      case 0x8: // close
        this.sendFrame(0x8, payload.subarray(0, 2));
        return this.destroy();
      case 0x9: // ping
        return this.sendFrame(0xa, payload);
      case 0xa: // pong
        return;
      case 0x1:
      case 0x2:
        if (fin) return this.onMessage(op, payload);
        this.fragOp = op;
        this.frags = [payload];
        this.fragLen = payload.length;
        return;
      case 0x0: {
        if (!this.fragOp) return this.fail(1002);
        this.frags.push(payload);
        this.fragLen += payload.length;
        if (this.fragLen > MAX_MESSAGE) return this.fail(1009);
        if (fin) {
          const whole = Buffer.concat(this.frags);
          const o = this.fragOp;
          this.frags = [];
          this.fragOp = 0;
          this.fragLen = 0;
          this.onMessage(o, whole);
        }
        return;
      }
      default:
        return this.fail(1002);
    }
  }

  onMessage(op, payload) {
    if (op !== 0x1) return;
    let msg;
    try {
      msg = JSON.parse(payload.toString('utf8'));
    } catch (_) {
      return;
    }
    try {
      handle(this, msg);
    } catch (err) {
      console.error('Error handling message', msg && msg.type, err);
    }
  }

  frame(op, payload) {
    const len = payload.length;
    let header;
    if (len < 126) {
      header = Buffer.alloc(2);
      header[1] = len;
    } else if (len < 65536) {
      header = Buffer.alloc(4);
      header[1] = 126;
      header.writeUInt16BE(len, 2);
    } else {
      header = Buffer.alloc(10);
      header[1] = 127;
      header.writeBigUInt64BE(BigInt(len), 2);
    }
    header[0] = 0x80 | op;
    return Buffer.concat([header, payload]);
  }

  sendFrame(op, payload) {
    if (this.closed) return;
    this.socket.write(this.frame(op, payload));
  }

  sendRaw(data) {
    this.sendFrame(0x1, data);
  }

  send(obj) {
    this.sendRaw(Buffer.from(JSON.stringify(obj)));
  }

  fail(code) {
    const p = Buffer.alloc(2);
    p.writeUInt16BE(code, 0);
    this.sendFrame(0x8, p);
    this.destroy();
  }

  destroy() {
    if (this.closed) return;
    this.closed = true;
    conns.delete(this);
    try {
      this.socket.end();
      this.socket.destroy();
    } catch (_) {
      /* already gone */
    }
    broadcastClients();
    if (this.metrics && T.playing) schedule(now());
  }
}

// Drop connections that have gone silent (pages ping every 2 seconds).
setInterval(() => {
  const cutoff = Date.now() - 20000;
  for (const c of conns) {
    if (c.lastSeen < cutoff) c.destroy();
    else c.sendFrame(0x9, Buffer.alloc(0));
  }
}, 5000);

/* ------------------------------------------------------------------------ */
/* HTTP: pages and static files                                              */
/* ------------------------------------------------------------------------ */

const PAGES = {
  '/': 'index.html',
  '/editor': 'editor.html',
  '/prompter': 'prompter.html',
  '/remote': 'remote.html',
};

const TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.webmanifest': 'application/manifest+json',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.ico': 'image/x-icon',
  '.mp4': 'video/mp4',
  '.txt': 'text/plain; charset=utf-8',
};

function localHostName() {
  if (process.platform === 'darwin') {
    try {
      const name = execFileSync('scutil', ['--get', 'LocalHostName'], { encoding: 'utf8', timeout: 1500 }).trim();
      if (name) return name + '.local';
    } catch (_) {
      /* fall through */
    }
  }
  const h = os.hostname();
  return h.includes('.') ? h : h + '.local';
}

const BONJOUR_NAME = localHostName();

function lanAddresses() {
  const out = [];
  const ifaces = os.networkInterfaces();
  for (const [name, list] of Object.entries(ifaces)) {
    for (const a of list || []) {
      const v4 = a.family === 'IPv4' || a.family === 4;
      if (!v4 || a.internal || a.address.startsWith('169.254.')) continue;
      out.push({ name, address: a.address });
    }
  }
  // Wi-Fi / Ethernet first (en0, en1, eth0, wlan0), VPN tunnels and bridges last.
  const score = (n) => (/^(en|eth|wl)/.test(n) ? 0 : /^(bridge|ap)/.test(n) ? 1 : 2);
  out.sort((a, b) => score(a.name) - score(b.name) || a.name.localeCompare(b.name));
  return out;
}

function serverInfo() {
  const hosts = lanAddresses().map((a) => ({ host: a.address, label: a.address + ' (' + a.name + ')' }));
  hosts.push({ host: BONJOUR_NAME, label: BONJOUR_NAME + ' (stays the same on any network)' });
  return { port: PORT, hosts };
}

function sendJson(res, obj) {
  const body = JSON.stringify(obj);
  res.writeHead(200, { 'Content-Type': TYPES['.json'], 'Cache-Control': 'no-store' });
  res.end(body);
}

function serveFile(req, res, file) {
  fs.stat(file, (err, st) => {
    if (err || !st.isFile()) {
      res.writeHead(404, { 'Content-Type': 'text/plain; charset=utf-8' });
      return res.end('Not found');
    }
    const type = TYPES[path.extname(file).toLowerCase()] || 'application/octet-stream';
    const headers = { 'Content-Type': type, 'Cache-Control': 'no-cache', 'Accept-Ranges': 'bytes' };
    const range = /^bytes=(\d*)-(\d*)$/.exec(req.headers.range || '');
    if (range && (range[1] || range[2])) {
      let start = range[1] ? Number(range[1]) : st.size - Number(range[2]);
      let end = range[1] && range[2] ? Number(range[2]) : st.size - 1;
      start = Math.max(0, start);
      end = Math.min(st.size - 1, end);
      if (start > end) {
        res.writeHead(416, { 'Content-Range': 'bytes */' + st.size });
        return res.end();
      }
      headers['Content-Range'] = `bytes ${start}-${end}/${st.size}`;
      headers['Content-Length'] = end - start + 1;
      res.writeHead(206, headers);
      if (req.method === 'HEAD') return res.end();
      return fs.createReadStream(file, { start, end }).pipe(res);
    }
    headers['Content-Length'] = st.size;
    res.writeHead(200, headers);
    if (req.method === 'HEAD') return res.end();
    fs.createReadStream(file).pipe(res);
  });
}

const server = http.createServer((req, res) => {
  let pathname;
  try {
    pathname = decodeURIComponent(new URL(req.url, 'http://localhost').pathname);
  } catch (_) {
    res.writeHead(400);
    return res.end();
  }
  if (req.method !== 'GET' && req.method !== 'HEAD') {
    res.writeHead(405);
    return res.end();
  }
  if (pathname === '/api/info') return sendJson(res, serverInfo());
  const trimmed = pathname.length > 1 ? pathname.replace(/\/+$/, '') : pathname;
  const rel = PAGES[trimmed] || pathname;
  const file = path.normalize(path.join(PUBLIC, rel));
  if (!file.startsWith(PUBLIC + path.sep)) {
    res.writeHead(403);
    return res.end();
  }
  serveFile(req, res, file);
});

server.on('upgrade', (req, socket) => {
  const key = req.headers['sec-websocket-key'];
  const isWs = (req.headers.upgrade || '').toLowerCase() === 'websocket';
  if (!isWs || !key || !req.url.startsWith('/ws')) {
    socket.end('HTTP/1.1 400 Bad Request\r\n\r\n');
    return;
  }
  const accept = crypto.createHash('sha1').update(key + WS_GUID).digest('base64');
  socket.write(
    'HTTP/1.1 101 Switching Protocols\r\n' +
      'Upgrade: websocket\r\n' +
      'Connection: Upgrade\r\n' +
      'Sec-WebSocket-Accept: ' +
      accept +
      '\r\n\r\n'
  );
  conns.add(new Conn(socket));
});

function openInBrowser(url) {
  const cmd = process.platform === 'darwin' ? 'open' : process.platform === 'win32' ? 'explorer' : 'xdg-open';
  execFile(cmd, [url], () => {});
}

server.on('error', (err) => {
  if (err.code === 'EADDRINUSE') {
    console.error(`\nPort ${PORT} is already in use. Is the teleprompter already running in another window?`);
    console.error(`If so, just open http://localhost:${PORT}/editor`);
    console.error(`Or start on another port: PORT=7071 node server.js\n`);
    if (OPEN_BROWSER) openInBrowser(`http://localhost:${PORT}/editor`);
  } else {
    console.error(err);
  }
  process.exit(1);
});

server.listen(PORT, HOST, () => {
  const info = serverInfo();
  const ip = info.hosts[0] && info.hosts[0].host !== BONJOUR_NAME ? info.hosts[0].host : BONJOUR_NAME;
  const line = '─'.repeat(64);
  console.log(`\n${line}`);
  console.log('  Teleprompter is running.\n');
  console.log(`  Editor (this Mac):    http://localhost:${PORT}/editor`);
  console.log(`  Prompter (iPad):      http://${ip}:${PORT}/prompter`);
  console.log(`  Remote (iPhone):      http://${ip}:${PORT}/remote`);
  console.log(`\n  Same thing by name:   http://${BONJOUR_NAME}:${PORT}/`);
  if (info.hosts.length > 2) {
    console.log('  Other addresses:      ' + info.hosts.slice(1, -1).map((h) => h.host).join(', '));
  }
  if (info.hosts.length === 1) {
    console.log('\n  No network found. Connect this Mac to the same Wi-Fi as the iPad and iPhone.');
  }
  console.log('\n  The editor shows QR codes for the iPad and iPhone.');
  console.log('  Keep this window open while you shoot. Press Ctrl+C to stop.');
  console.log(`${line}\n`);
  if (OPEN_BROWSER) openInBrowser(`http://localhost:${PORT}/editor`);
});

function shutdown() {
  saveNow();
  process.exit(0);
}
process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
process.on('SIGHUP', shutdown);
