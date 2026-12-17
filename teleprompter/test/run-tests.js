/*
 * Tests: node test/run-tests.js
 * 1. The shared position math.
 * 2. The real server, driven over WebSockets like the pages do.
 * Needs Node 22+ for the built-in WebSocket client (the server itself runs on 18+).
 */
'use strict';
const assert = require('assert');
const path = require('path');
const fs = require('fs');
const os = require('os');
const { spawn } = require('child_process');
const S = require('../public/js/shared.js');

let passed = 0;
const tests = [];
function test(name, fn) {
  tests.push({ name, fn });
}
const near = (a, b, eps, msg) => assert.ok(Math.abs(a - b) <= (eps || 1e-6), (msg || '') + ` expected ${b}, got ${a}`);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/* ---------------- Shared math ---------------- */

test('parseScript: one block per line, cues and words', () => {
  const p = S.parseScript('# Intro\nHello there world.\n\n#2 is not a cue\n## Outro\n[smile] Bye now');
  assert.strictEqual(p.blocks.length, 6);
  assert.deepStrictEqual(p.blocks.map((b) => b.type), ['cue', 'text', 'blank', 'text', 'cue', 'text']);
  assert.deepStrictEqual(p.cues.map((c) => [c.label, c.block, c.pos]), [['Intro', 0, 1], ['Outro', 4, 5]]);
  // [smile] is a note and is not counted; "#2 is not a cue" is 5 words (#2 counts as "2").
  assert.strictEqual(p.blocks[5].words, 2);
  assert.strictEqual(p.totalWords, 3 + 5 + 2);
});

test('parseScript: CRLF and a bare # become a numbered cue', () => {
  const p = S.parseScript('a\r\n#\r\nb');
  assert.strictEqual(p.blocks.length, 3);
  assert.strictEqual(p.cues[0].label, 'Cue 1');
});

const M = { tops: [0, 2, 2, 5], docLen: 6, lineEm: 1.35, wordsPerEm: 0.5 };

test('toEm / fromEm round-trip, including a zero-height block', () => {
  near(S.toEm(0, M), 0);
  near(S.toEm(0.5, M), 1);
  near(S.toEm(1.5, M), 2); // zero-height block 1
  near(S.toEm(2.5, M), 3.5);
  near(S.toEm(3.5, M), 5.5);
  near(S.toEm(4, M), 6);
  near(S.toEm(99, M), 6);
  near(S.fromEm(1, M), 0.5);
  near(S.fromEm(2, M), 2); // lands on the block after the empty one
  near(S.fromEm(3.5, M), 2.5);
  near(S.fromEm(6, M), 4);
  near(S.fromEm(-3, M), 0);
  for (const P of [0, 0.25, 2.1, 2.9, 3.3]) near(S.fromEm(S.toEm(P, M), M), P, 1e-9);
});

test('emAt: playing, countdown, stopAt and end clamp', () => {
  const tr = { playing: true, wpm: 60, anchor: 0, t0: 1000, stopAt: null };
  // 60 wpm = 1 word/s, 0.5 words/em -> 2 em/s
  near(S.emAt(500, tr, M), 0, 1e-9, 'before t0 (countdown)');
  near(S.emAt(2000, tr, M), 2, 1e-9);
  near(S.emAt(10000, tr, M), 6, 1e-9, 'clamped to docLen');
  near(S.emAt(10000, Object.assign({}, tr, { stopAt: 2.5 }), M), 3.5, 1e-9, 'clamped to stopAt');
  near(S.emAt(10000, Object.assign({}, tr, { playing: false }), M), 0);
  near(S.countdownLeft(500, tr), 0.5);
  near(S.countdownLeft(1500, tr), 0);
});

test('remapPos keeps the reading line on the same words', () => {
  const a = 'l0\nl1\nl2\nl3\nl4';
  near(S.remapPos(3.5, a, 'new\n' + a), 4.5, 1e-9, 'line inserted above');
  near(S.remapPos(1.2, a, a + '\nl5'), 1.2, 1e-9, 'line added below');
  near(S.remapPos(3.5, a, 'l0\nl2\nl3\nl4'), 2.5, 1e-9, 'line removed above');
  near(S.remapPos(2.5, a, 'l0\nl1\nl2 edited\nl3\nl4'), 2.5, 1e-9, 'current line edited in place');
});

test('wordsBetween counts partial blocks', () => {
  const p = S.parseScript('one two\nthree four five six\n# c\nseven');
  near(S.wordsBetween(0, null, p), 7);
  near(S.wordsBetween(1.5, null, p), 3);
  near(S.wordsBetween(0, 2, p), 6);
});

test('sanitizeSettings clamps and rejects junk', () => {
  const s = S.sanitizeSettings({ fontScale: 5, font: 'comic', mirrorX: 0, countdown: '3', bogus: 1 });
  assert.strictEqual(s.fontScale, S.LIMITS.fontScale[1]);
  assert.strictEqual(s.font, 'system');
  assert.strictEqual(s.mirrorX, false);
  assert.strictEqual(s.countdown, 3);
  assert.ok(!('bogus' in s));
});

/* ---------------- Server over WebSockets ---------------- */

const PORT = 17000 + Math.floor(Math.random() * 1000);
const DATA = fs.mkdtempSync(path.join(os.tmpdir(), 'tp-test-'));
let serverProc = null;

function startServer() {
  return new Promise((resolve, reject) => {
    serverProc = spawn(process.execPath, [path.join(__dirname, '..', 'server.js')], {
      env: Object.assign({}, process.env, { PORT: String(PORT), TP_DATA_DIR: DATA, HOST: '127.0.0.1' }),
      stdio: ['ignore', 'pipe', 'pipe'],
    });
    let out = '';
    serverProc.stdout.on('data', (d) => {
      out += d;
      if (out.includes('Teleprompter is running')) resolve();
    });
    serverProc.stderr.on('data', (d) => process.stderr.write(d));
    serverProc.on('exit', (code) => reject(new Error('server exited ' + code + '\n' + out)));
  });
}

class Client {
  constructor(role) {
    this.role = role;
    this.id = role + Math.random().toString(36).slice(2, 6);
    this.msgs = [];
    this.waiters = [];
    this.n = 0;
  }
  open() {
    return new Promise((resolve, reject) => {
      this.ws = new WebSocket(`ws://127.0.0.1:${PORT}/ws`);
      this.ws.onopen = () => {
        this.send({ type: 'hello', role: this.role, id: this.id, device: 'Test' });
      };
      this.ws.onerror = reject;
      this.ws.onmessage = (ev) => {
        const m = JSON.parse(ev.data);
        if (m.type === 'hello') {
          this.hello = m;
          resolve(this);
        }
        this.msgs.push(m);
        this.waiters = this.waiters.filter((w) => !w(m));
      };
    });
  }
  send(m) {
    this.ws.send(JSON.stringify(m));
  }
  cmd(action, value, extra) {
    const n = ++this.n;
    this.send(Object.assign({ type: 'cmd', action, value, n }, extra || {}));
    return n;
  }
  /** Wait for the next message matching pred. */
  next(pred, ms) {
    return new Promise((resolve, reject) => {
      const t = setTimeout(() => reject(new Error('timeout waiting for message')), ms || 3000);
      this.waiters.push((m) => {
        if (pred(m)) {
          clearTimeout(t);
          resolve(m);
          return true;
        }
        return false;
      });
    });
  }
  close() {
    this.ws.close();
  }
}

const isTransport = (c) => (m) => m.transport && (c == null || m.n === c);

test('server: hello snapshot carries the sample script and settings', async () => {
  const a = await new Client('editor').open();
  assert.ok(a.hello.script.text.includes('# Welcome'));
  assert.strictEqual(a.hello.settings.mirrorX, true);
  assert.strictEqual(a.hello.transport.playing, false);
  a.close();
});

test('server: commands from the remote reach the prompter', async () => {
  const prompter = await new Client('prompter').open();
  const remote = await new Client('remote').open();
  const clients = await prompter.next((m) => m.type === 'clients' && m.clients.some((c) => c.role === 'remote'));
  assert.ok(clients.clients.some((c) => c.role === 'prompter'));

  const seen = prompter.next((m) => m.type === 'transport' && m.transport.playing);
  const n = remote.cmd('play');
  const ack = await remote.next((m) => m.type === 'transport' && m.n === n);
  assert.strictEqual(ack.by, remote.id);
  await seen;

  remote.cmd('speed', 222);
  const sp = await prompter.next((m) => m.type === 'transport' && m.transport.wpm === 222);
  assert.strictEqual(sp.transport.playing, true);

  remote.cmd('pause');
  const paused = await prompter.next((m) => m.type === 'transport' && !m.transport.playing);
  assert.ok(paused.transport.anchor > 0, 'position advanced while playing');

  remote.cmd('speed', 9999);
  const clamped = await prompter.next((m) => m.type === 'transport' && m.transport.wpm === S.SPEED.max);
  assert.ok(clamped);
  prompter.close();
  remote.close();
});

test('server: retake returns to where play was pressed, cues jump and pause', async () => {
  const r = await new Client('remote').open();
  const cues = S.parseScript(r.hello.script.text).cues;
  let n = r.cmd('cue', 1);
  let m = await r.next(isTransport(n));
  assert.strictEqual(m.transport.anchor, cues[1].pos);
  n = r.cmd('play');
  await r.next(isTransport(n));
  await sleep(300);
  n = r.cmd('retake');
  m = await r.next(isTransport(n));
  assert.strictEqual(m.transport.playing, false);
  assert.strictEqual(m.transport.anchor, cues[1].pos);
  n = r.cmd('nextCue');
  m = await r.next(isTransport(n));
  assert.strictEqual(m.transport.anchor, cues[2].pos);
  n = r.cmd('prevCue'); // right at a cue start: goes to the previous one
  m = await r.next(isTransport(n));
  assert.strictEqual(m.transport.anchor, cues[1].pos);
  n = r.cmd('top');
  m = await r.next(isTransport(n));
  assert.strictEqual(m.transport.anchor, 0);
  r.close();
});

test('server: stop-at-cue pauses exactly at the next cue', async () => {
  const p = await new Client('prompter').open();
  const parsed = S.parseScript(p.hello.script.text);
  // Simple layout: every block 1 em high, dense text so it scrolls fast.
  const tops = parsed.blocks.map((_, i) => i);
  p.send({ type: 'metrics', rev: p.hello.script.rev, tops, docLen: tops.length, lineEm: 1, wordsPerEm: 0.5 });
  p.send({ type: 'settings', patch: { autoStop: true, countdown: 0 } });
  await p.next((m) => m.type === 'settings' && m.settings.autoStop);
  let n = p.cmd('cue', 0);
  await p.next(isTransport(n));
  n = p.cmd('speed', 400); // 400 wpm / 0.5 words per em = 13.3 em/s
  await p.next(isTransport(n));
  n = p.cmd('play');
  const started = await p.next(isTransport(n));
  assert.strictEqual(started.transport.stopAt, parsed.cues[1].pos);
  const stop = await p.next((m) => m.reason === 'autostop', 4000);
  assert.strictEqual(stop.transport.playing, false);
  assert.strictEqual(stop.transport.anchor, parsed.cues[1].pos);
  p.send({ type: 'settings', patch: { autoStop: false } });
  await p.next((m) => m.type === 'settings' && !m.settings.autoStop);
  p.close();
});

test('server: countdown delays the start', async () => {
  const p = await new Client('editor').open();
  p.send({ type: 'settings', patch: { countdown: 3 } });
  await p.next((m) => m.type === 'settings' && m.settings.countdown === 3);
  const pong = p.next((m) => m.type === 'pong');
  p.send({ type: 'ping', c: 0 });
  const serverNow = (await pong).s;
  const n = p.cmd('play');
  const m = await p.next(isTransport(n));
  assert.ok(m.transport.t0 - serverNow > 2500, 't0 is about 3 s in the future');
  p.cmd('pause');
  p.send({ type: 'settings', patch: { countdown: 0 } });
  await p.next((x) => x.type === 'settings' && x.settings.countdown === 0);
  p.close();
});

test('server: editing above the reading line keeps the talent on the same words', async () => {
  const e = await new Client('editor').open();
  const text = e.hello.script.text;
  let n = e.cmd('seek', 5);
  await e.next(isTransport(n));
  e.send({ type: 'script:update', id: e.hello.script.id, text: 'New first line\nAnother new line\n' + text });
  const m = await e.next((x) => x.type === 'script');
  assert.strictEqual(m.transport.anchor, 7);
  assert.strictEqual(m.script.rev, e.hello.script.rev + 1);
  // put it back
  e.send({ type: 'script:update', id: e.hello.script.id, text });
  const back = await e.next((x) => x.type === 'script' && x.script.text === text);
  assert.strictEqual(back.transport.anchor, 5);
  e.close();
});

test('server: large script (>64 KB frame) round-trips and the library persists', async () => {
  const e = await new Client('editor').open();
  const big = '# Big\n' + 'word '.repeat(40000);
  // Register both waiters first: the two replies can arrive in the same tick.
  const gotScript = e.next((x) => x.type === 'script' && x.script.title === 'Big one', 5000);
  const gotLib = e.next((x) => x.type === 'library' && x.library.some((s) => s.title === 'Big one'), 5000);
  e.send({ type: 'script:create', title: 'Big one', text: big });
  const m = await gotScript;
  assert.strictEqual(m.script.text.length, big.length);
  const lib = await gotLib;
  assert.ok(lib.library.some((s) => s.title === 'Big one' && s.words === 40000));
  await sleep(700); // debounce for saving
  const saved = JSON.parse(fs.readFileSync(path.join(DATA, 'library.json'), 'utf8'));
  assert.ok(saved.scripts.some((s) => s.title === 'Big one'));
  e.send({ type: 'script:delete', id: m.script.id });
  await e.next((x) => x.type === 'script' && x.script.id !== m.script.id);
  e.close();
});

test('server: static pages, /api/info and path traversal guard', async () => {
  const base = `http://127.0.0.1:${PORT}`;
  for (const p of ['/', '/editor', '/prompter', '/remote', '/remote/', '/js/shared.js', '/css/common.css', '/icons/icon.svg']) {
    const r = await fetch(base + p);
    assert.strictEqual(r.status, 200, p);
  }
  const info = await (await fetch(base + '/api/info')).json();
  assert.strictEqual(info.port, PORT);
  assert.ok(Array.isArray(info.hosts));
  const trav = await fetch(base + '/..%2f..%2fserver.js');
  assert.ok(trav.status === 403 || trav.status === 404, 'traversal blocked: ' + trav.status);
  const range = await fetch(base + '/media/keepawake.mp4', { headers: { Range: 'bytes=0-1' } });
  assert.strictEqual(range.status, 206);
  assert.strictEqual((await range.arrayBuffer()).byteLength, 2);
});

(async () => {
  let failed = 0;
  try {
    await startServer();
  } catch (err) {
    console.error('Could not start server:', err.message);
    process.exit(1);
  }
  for (const t of tests) {
    try {
      await t.fn();
      passed++;
      console.log('  ✓ ' + t.name);
    } catch (err) {
      failed++;
      console.log('  ✗ ' + t.name + '\n      ' + (err && err.stack ? err.stack.split('\n').slice(0, 3).join('\n      ') : err));
    }
  }
  serverProc.removeAllListeners('exit');
  serverProc.kill('SIGTERM');
  fs.rmSync(DATA, { recursive: true, force: true });
  console.log(`\n${passed} passed, ${failed} failed`);
  process.exit(failed ? 1 : 0);
})();
