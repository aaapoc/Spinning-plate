/*
 * Connection to the teleprompter server: WebSocket with automatic reconnect,
 * clock sync (so every device agrees on "now"), and a small event emitter.
 *
 *   TP.connect('remote');
 *   TP.on('transport', (tr) => ...);
 *   TP.cmd('toggle');
 */
(function () {
  'use strict';
  const S = window.TPShared;

  const listeners = {};
  function on(ev, fn) {
    (listeners[ev] || (listeners[ev] = [])).push(fn);
  }
  function emit(ev, a, b) {
    const list = listeners[ev];
    if (!list) return;
    for (const fn of list) {
      try {
        fn(a, b);
      } catch (err) {
        console.error(err);
      }
    }
  }

  // One id per open page, so a page can recognise its own changes coming back.
  const clientId = Math.random().toString(36).slice(2, 10);

  function deviceName() {
    const ua = navigator.userAgent;
    if (/iPad/.test(ua) || (/Macintosh/.test(ua) && navigator.maxTouchPoints > 1)) return 'iPad';
    if (/iPhone/.test(ua)) return 'iPhone';
    if (/Android/.test(ua)) return 'Android';
    if (/Macintosh/.test(ua)) return 'Mac';
    if (/Windows/.test(ua)) return 'PC';
    return 'Browser';
  }

  const state = {
    connected: false,
    everConnected: false,
    settings: Object.assign({}, S.DEFAULT_SETTINGS),
    script: { id: null, title: '', text: '', rev: 0 },
    parsed: S.parseScript(''),
    transport: { playing: false, wpm: S.SPEED.default, anchor: 0, t0: 0, stopAt: null, takeStart: null, seq: 0 },
    library: [],
    activeId: null,
    clients: [],
    rtt: null,
  };

  let ws = null;
  let role = 'home';
  let retry = 0;
  let retryTimer = null;
  let pingTimer = null;
  let lastPong = 0;
  let offset = 0;
  const samples = [];
  let cmdCounter = 0;

  function serverNow() {
    return performance.now() + offset;
  }

  function send(msg) {
    if (ws && ws.readyState === 1) {
      ws.send(JSON.stringify(msg));
      return true;
    }
    return false;
  }

  function cmd(action, value, extra) {
    const n = ++cmdCounter;
    send(Object.assign({ type: 'cmd', action, value, n }, extra || {}));
    return n;
  }

  function setConnected(v) {
    if (state.connected === v) return;
    state.connected = v;
    if (v) state.everConnected = true;
    emit('connection', v);
  }

  function ping() {
    send({ type: 'ping', c: performance.now() });
  }

  function startPing() {
    stopPing();
    // A quick burst first for an accurate clock, then every 2 seconds.
    let burst = 0;
    const burstTimer = setInterval(() => {
      ping();
      if (++burst >= 5) clearInterval(burstTimer);
    }, 120);
    pingTimer = setInterval(() => {
      ping();
      if (performance.now() - lastPong > 6500) forceReconnect();
    }, 2000);
  }

  function stopPing() {
    clearInterval(pingTimer);
    pingTimer = null;
  }

  function open() {
    clearTimeout(retryTimer);
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
    let sock;
    try {
      sock = new WebSocket(proto + '//' + location.host + '/ws');
    } catch (err) {
      scheduleRetry();
      return;
    }
    ws = sock;
    sock.onopen = () => {
      if (ws !== sock) return;
      retry = 0;
      samples.length = 0;
      lastPong = performance.now();
      send({ type: 'hello', role, id: clientId, device: deviceName() });
      startPing();
    };
    sock.onmessage = (ev) => {
      if (ws !== sock) return;
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch (_) {
        return;
      }
      onMessage(msg);
    };
    sock.onclose = () => {
      if (ws !== sock) return;
      ws = null;
      stopPing();
      setConnected(false);
      scheduleRetry();
    };
    sock.onerror = () => {
      try {
        sock.close();
      } catch (_) {
        /* ignore */
      }
    };
  }

  function scheduleRetry() {
    clearTimeout(retryTimer);
    const delay = Math.min(3000, 250 * Math.pow(1.6, retry++));
    retryTimer = setTimeout(open, delay);
  }

  function forceReconnect() {
    const old = ws;
    ws = null;
    stopPing();
    if (old) {
      old.onclose = old.onmessage = old.onopen = old.onerror = null;
      try {
        old.close();
      } catch (_) {
        /* ignore */
      }
    }
    setConnected(false);
    retry = 0;
    open();
  }

  function onMessage(msg) {
    switch (msg.type) {
      case 'hello':
        if (!samples.length) offset = msg.serverTime - performance.now();
        state.library = msg.library || [];
        state.activeId = msg.activeId;
        state.clients = msg.clients || [];
        applySettings(msg.settings, msg);
        applyScript(msg.script, msg);
        applyTransport(msg.transport, msg);
        setConnected(true);
        emit('library', state.library);
        emit('clients', state.clients);
        emit('hello', msg);
        break;
      case 'pong': {
        const t1 = performance.now();
        const rtt = t1 - msg.c;
        samples.push({ rtt, off: msg.s - (msg.c + t1) / 2 });
        if (samples.length > 12) samples.shift();
        let best = samples[0];
        for (const s of samples) if (s.rtt < best.rtt) best = s;
        offset = best.off;
        lastPong = t1;
        state.rtt = rtt;
        emit('clock', rtt);
        break;
      }
      case 'transport':
        applyTransport(msg.transport, msg);
        break;
      case 'script':
        applyScript(msg.script, msg);
        if (msg.transport) applyTransport(msg.transport, msg);
        break;
      case 'settings':
        applySettings(msg.settings, msg);
        if (msg.transport) applyTransport(msg.transport, msg);
        break;
      case 'library':
        state.library = msg.library || [];
        state.activeId = msg.activeId;
        emit('library', state.library);
        break;
      case 'clients':
        state.clients = msg.clients || [];
        emit('clients', state.clients);
        break;
      default:
    }
  }

  function applySettings(s, meta) {
    if (!s) return;
    state.settings = S.sanitizeSettings(s);
    emit('settings', state.settings, meta);
  }

  function applyScript(sc, meta) {
    if (!sc) return;
    const changedText = sc.text !== state.script.text;
    state.script = sc;
    if (changedText) state.parsed = S.parseScript(sc.text);
    emit('script', sc, meta);
  }

  function applyTransport(tr, meta) {
    if (!tr) return;
    state.transport = tr;
    emit('transport', tr, meta);
  }

  function connect(r) {
    role = r || 'home';
    open();
    const wake = () => {
      if (!ws || ws.readyState > 1) forceReconnect();
      else {
        ping();
        // iOS can leave a dead socket open after the screen was off.
        const sent = performance.now();
        setTimeout(() => {
          if (lastPong < sent) forceReconnect();
        }, 2500);
      }
    };
    document.addEventListener('visibilitychange', () => {
      if (document.visibilityState === 'visible') wake();
    });
    window.addEventListener('pageshow', (e) => {
      if (e.persisted) wake();
    });
    window.addEventListener('online', forceReconnect);
  }

  // Convenience helpers shared by pages.
  function currentP(metrics) {
    return S.posAt(serverNow(), state.transport, metrics);
  }

  window.TP = {
    state,
    on,
    connect,
    send,
    cmd,
    serverNow,
    currentP,
    clientId,
    deviceName,
    setSettings(patch) {
      Object.assign(state.settings, patch);
      send({ type: 'settings', patch });
    },
  };
})();
