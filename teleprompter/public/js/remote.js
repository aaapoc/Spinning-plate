/* Remote: the phone mounted on the tripod. Big buttons, one-handed. */
(function () {
  'use strict';
  const S = window.TPShared;
  const $ = (id) => document.getElementById(id);
  UI.hydrateIcons();

  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
  const lineEm = () => TP.state.settings.lineHeight || 1.35;

  let locked = false;
  let metricsTimer = null;
  const miniEl = $('mini');

  const view = new ScriptView(miniEl, {
    mirror: false,
    follow: true,
    tau: 0.12,
    onMetrics: () => {
      renderTicks();
      clearTimeout(metricsTimer);
      metricsTimer = setTimeout(sendMetrics, 200);
    },
    onFrame: onFrame,
  });

  function sendMetrics() {
    const m = view.metrics;
    TP.send({
      type: 'metrics',
      rev: TP.state.script.rev,
      tops: m.tops.map((v) => Math.round(v * 10000) / 10000),
      docLen: m.docLen,
      lineEm: m.lineEm,
      wordsPerEm: m.wordsPerEm,
    });
  }

  /* ---------- Keep the phone awake (needs a tap first) ---------- */
  let wakeStarted = false;
  const startWake = () => {
    if (wakeStarted) return;
    wakeStarted = true;
    TPWake.enable();
  };
  document.addEventListener('pointerup', startWake, true);
  document.addEventListener('touchend', startWake, true);

  /* ---------- Buttons ---------- */
  let toastFor = null; // { n, kind } — announce the result of a jump

  function jump(action, kind) {
    const n = TP.cmd(action);
    toastFor = { n, kind };
  }

  const ACTIONS = {
    toggle: () => TP.cmd('toggle'),
    prevCue: () => jump('prevCue', 'cue'),
    nextCue: () => jump('nextCue', 'cue'),
    retake: () => jump('retake', 'retake'),
    slower: (n) => TP.cmd('speedBy', n > 12 ? -10 : -5),
    faster: (n) => TP.cmd('speedBy', n > 12 ? 10 : 5),
    lineBack: () => TP.cmd('nudge', -lineEm()),
    lineFwd: () => TP.cmd('nudge', lineEm()),
  };
  const REPEATS = ['slower', 'faster', 'lineBack', 'lineFwd'];

  document.querySelectorAll('#controls [data-act]').forEach((btn) => {
    const act = btn.getAttribute('data-act');
    UI.pressable(btn, (n) => ACTIONS[act](n), { repeat: REPEATS.includes(act), guard: () => !locked });
  });

  /* ---------- Drag the mini view to scroll, tap a line to jump ---------- */
  let drag = null;
  let seekTimer = null;
  let pendingSeek = null;
  let lastSeekN = 0;
  let waitingAck = 0;
  let releaseTimer = null;

  function queueSeek(P) {
    pendingSeek = P;
    if (!seekTimer) seekTimer = setTimeout(flushSeek, 45);
  }
  function flushSeek() {
    clearTimeout(seekTimer);
    seekTimer = null;
    if (pendingSeek == null) return;
    lastSeekN = TP.cmd('seek', pendingSeek);
    pendingSeek = null;
  }
  function releaseOverride() {
    clearTimeout(releaseTimer);
    waitingAck = 0;
    view.overrideEm = null;
  }

  miniEl.addEventListener('pointerdown', (e) => {
    if (locked || e.button > 0) return;
    drag = { id: e.pointerId, y0: e.clientY, startEm: view.visualEm || 0, moved: false };
    try {
      miniEl.setPointerCapture(e.pointerId);
    } catch (_) {
      /* ignore */
    }
  });
  miniEl.addEventListener('pointermove', (e) => {
    if (!drag || e.pointerId !== drag.id) return;
    const dy = e.clientY - drag.y0;
    if (!drag.moved && Math.abs(dy) > 7) {
      drag.moved = true;
      miniEl.parentElement.classList.add('scrubbing');
      hideHint();
      releaseOverride();
    }
    if (!drag.moved) return;
    const em = S.clamp(drag.startEm - dy / view.fontPx, 0, view.metrics.docLen);
    view.overrideEm = em;
    queueSeek(S.fromEm(em, view.metrics));
  });
  function endDrag(e, isTap) {
    if (!drag || e.pointerId !== drag.id) return;
    const d = drag;
    drag = null;
    miniEl.parentElement.classList.remove('scrubbing');
    if (d.moved) {
      flushSeek();
      waitingAck = lastSeekN;
      releaseTimer = setTimeout(releaseOverride, 1200);
    } else if (isTap) {
      tapJump(e);
    }
  }
  miniEl.addEventListener('pointerup', (e) => endDrag(e, true));
  miniEl.addEventListener('pointercancel', (e) => endDrag(e, false));

  function hideHint() {
    $('miniHint').classList.add('gone');
    try {
      localStorage.setItem('tp-hint-seen', '1');
    } catch (_) {
      /* private mode */
    }
  }
  try {
    if (localStorage.getItem('tp-hint-seen')) $('miniHint').classList.add('gone');
  } catch (_) {
    /* private mode */
  }
  setTimeout(hideHint, 15000);

  function tapJump(e) {
    hideHint();
    if (TP.state.transport.playing) {
      UI.toast('Pause first, then tap a line to jump');
      return;
    }
    const r = miniEl.getBoundingClientRect();
    TP.cmd('seek', view.lineStartAtY(e.clientY - r.top));
  }

  /* ---------- Progress bar: tap to jump (snaps to cue marks) ---------- */
  $('progress').addEventListener('pointerup', (e) => {
    if (locked) return;
    if (TP.state.transport.playing) {
      UI.toast('Pause first, then tap to jump');
      return;
    }
    const r = $('progress').getBoundingClientRect();
    const x = e.clientX - r.left;
    const m = view.metrics;
    let P = S.fromEm(S.clamp(x / r.width, 0, 1) * m.docLen, m);
    let best = 16;
    view.parsed.cues.forEach((c) => {
      const cx = (S.toEm(c.pos, m) / m.docLen) * r.width;
      if (Math.abs(cx - x) < best) {
        best = Math.abs(cx - x);
        P = c.pos;
      }
    });
    TP.cmd('seek', P);
  });

  function renderTicks() {
    const m = view.metrics;
    if (!m.docLen) return;
    $('ticks').innerHTML = view.parsed.cues
      .map((c, i) => '<div class="tick" data-i="' + i + '" style="left:' + ((S.toEm(c.pos, m) / m.docLen) * 100).toFixed(2) + '%"></div>')
      .join('');
  }

  /* ---------- Per-frame updates ---------- */
  let lastPlayState = '';
  function onFrame(em) {
    const m = view.metrics;
    $('progFill').style.transform = 'scaleX(' + (m.docLen ? S.clamp(em / m.docLen, 0, 1) : 0).toFixed(4) + ')';
    const tr = TP.state.transport;
    const cd = S.countdownLeft(TP.serverNow(), tr);
    const st = cd > 0 ? 'c' + Math.ceil(cd) : tr.playing ? 'playing' : 'paused';
    if (st !== lastPlayState) {
      lastPlayState = st;
      const btn = $('playBtn');
      btn.classList.toggle('is-playing', st === 'playing');
      btn.classList.toggle('is-counting', cd > 0);
      $('playIcon').innerHTML = UI.icon(st === 'paused' ? 'play' : 'pause');
      $('playLabel').textContent = cd > 0 ? 'Starting in ' + Math.ceil(cd) + '…' : st === 'playing' ? 'Pause' : 'Play';
    }
  }

  function updateInfo() {
    // The exact target, not the gliding on-screen position, so a cue jump
    // shows the new section at once.
    const P = TP.currentP(view.metrics);
    const parsed = view.parsed;
    const cues = parsed.cues;
    const idx = S.sectionAt(P + 0.001, cues);
    let label;
    if (idx >= 0) label = '<span class="num">' + (idx + 1) + '/' + cues.length + '</span>' + esc(cues[idx].label);
    else if (cues.length) label = '<span class="num">0/' + cues.length + '</span>Before the first cue';
    else label = 'No cues yet <span style="color:var(--faint);font-weight:500">· add “# Name” lines in the editor</span>';
    const secLabel = $('secLabel');
    if (secLabel._html !== label) {
      secLabel.innerHTML = label;
      secLabel._html = label;
    }
    const wpm = TP.state.transport.wpm || S.SPEED.default;
    const nextCue = cues[idx + 1];
    const secLeft = (S.wordsBetween(P, nextCue ? nextCue.pos : null, parsed) / wpm) * 60;
    const allLeft = (S.wordsBetween(P, null, parsed) / wpm) * 60;
    $('times').textContent = cues.length
      ? S.fmtTime(secLeft) + ' section · ' + S.fmtTime(allLeft) + ' left'
      : S.fmtTime(allLeft) + ' left';
    document.querySelectorAll('#ticks .tick').forEach((t) => {
      const c = cues[+t.getAttribute('data-i')];
      t.classList.toggle('past', !!c && c.pos <= P + 0.001);
    });
  }
  setInterval(updateInfo, 250);

  /* ---------- Live state ---------- */
  TP.on('settings', (s) => {
    view.setSettings(s);
    refreshSheet();
  });
  TP.on('script', (sc) => {
    view.setScript(sc.text);
    renderTicks();
    $('title').textContent = sc.title || '';
  });
  TP.on('hello', sendMetrics);
  TP.on('transport', (tr, meta) => {
    $('wpm').textContent = tr.wpm;
    const mine = meta && meta.by === TP.clientId;
    if (waitingAck && mine && meta.n >= waitingAck) releaseOverride();
    if (toastFor && mine && meta.n === toastFor.n) {
      const kind = toastFor.kind;
      toastFor = null;
      if (kind === 'retake') UI.toast('Retake · back to the take start');
      else {
        const cues = TP.state.parsed.cues;
        const i = S.sectionAt(tr.anchor + 0.001, cues);
        UI.toast(i >= 0 ? 'Cue ' + (i + 1) + ' · ' + cues[i].label : 'Top of the script');
      }
    }
    if (meta && meta.reason === 'autostop') UI.toast('Stopped at the next cue');
  });
  TP.on('connection', updateStatus);
  TP.on('clients', updateStatus);
  TP.on('library', refreshScripts);

  function updateStatus() {
    const ok = TP.state.connected;
    const prompters = TP.state.clients.filter((c) => c.role === 'prompter');
    let cls = 'warn';
    let text;
    if (!ok) text = TP.state.everConnected ? 'Reconnecting…' : 'Connecting…';
    else if (!prompters.length) text = 'No prompter open';
    else {
      cls = 'ok';
      text = 'Live · ' + prompters.map((p) => p.device).join(', ');
    }
    $('dot').className = 'status-dot ' + cls;
    $('statusText').textContent = text;
    $('status').classList.toggle('ok', cls === 'ok');
  }

  /* ---------- Lock ---------- */
  function setLocked(v) {
    locked = v;
    $('lockedOverlay').hidden = !v;
    const b = $('lockBtn');
    b.classList.toggle('on', v);
    b.innerHTML = UI.icon(v ? 'lock' : 'unlock');
    b.setAttribute('aria-label', v ? 'Controls locked' : 'Lock the controls');
  }
  $('lockBtn').addEventListener('click', () => {
    if (!locked) {
      setLocked(true);
      UI.toast('Locked · press and hold the panel to unlock');
    } else UI.toast('Press and hold the locked panel to unlock');
  });
  (function holdToUnlock() {
    const el = $('lockedOverlay');
    const fill = $('holdFill');
    let start = 0;
    let raf = 0;
    const HOLD_MS = 700;
    const step = (t) => {
      const k = Math.min(1, (t - start) / HOLD_MS);
      fill.style.width = k * 100 + '%';
      if (k >= 1) {
        reset();
        setLocked(false);
        UI.toast('Unlocked');
      } else raf = requestAnimationFrame(step);
    };
    const reset = () => {
      cancelAnimationFrame(raf);
      fill.style.width = '0';
    };
    el.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      start = performance.now();
      raf = requestAnimationFrame(step);
    });
    ['pointerup', 'pointercancel', 'pointerleave'].forEach((ev) => el.addEventListener(ev, reset));
  })();

  /* ---------- Settings sheet ---------- */
  function openSheet() {
    refreshSheet();
    refreshScripts();
    $('sheet').hidden = false;
    $('sheetBackdrop').hidden = false;
  }
  function closeSheet() {
    $('sheet').hidden = true;
    $('sheetBackdrop').hidden = true;
  }
  $('menuBtn').addEventListener('click', openSheet);
  $('sheetClose').addEventListener('click', closeSheet);
  $('sheetBackdrop').addEventListener('click', closeSheet);

  function refreshScripts() {
    const sel = $('scriptSelect');
    sel.innerHTML = TP.state.library
      .map((s) => '<option value="' + esc(s.id) + '">' + esc(s.title || 'Untitled script') + '</option>')
      .join('');
    sel.value = TP.state.activeId || '';
  }
  $('scriptSelect').addEventListener('change', (e) => {
    TP.send({ type: 'script:select', id: e.target.value });
    UI.toast('Script loaded');
  });

  function refreshSheet() {
    const s = TP.state.settings;
    $('sizeVal').textContent = Math.round((s.fontScale / S.DEFAULT_SETTINGS.fontScale) * 100) + '%';
    document.querySelectorAll('#countdownSeg button').forEach((b) => {
      b.classList.toggle('on', Number(b.getAttribute('data-v')) === Number(s.countdown));
    });
    $('autoStop').checked = !!s.autoStop;
    $('mirrorX').checked = !!s.mirrorX;
    $('dimRead').checked = !!s.dimRead;
  }
  const bumpSize = (k) => {
    const lim = S.LIMITS.fontScale;
    TP.setSettings({ fontScale: S.clamp(TP.state.settings.fontScale * k, lim[0], lim[1]) });
    refreshSheet();
  };
  UI.pressable($('sizeUp'), () => bumpSize(1.08), { repeat: true });
  UI.pressable($('sizeDown'), () => bumpSize(1 / 1.08), { repeat: true });
  document.querySelectorAll('#countdownSeg button').forEach((b) => {
    b.addEventListener('click', () => {
      TP.setSettings({ countdown: Number(b.getAttribute('data-v')) });
      refreshSheet();
    });
  });
  ['autoStop', 'mirrorX', 'dimRead'].forEach((id) => {
    $(id).addEventListener('change', (e) => TP.setSettings({ [id]: e.target.checked }));
  });
  $('topBtn').addEventListener('click', () => {
    TP.cmd('top');
    closeSheet();
  });

  // Block pinch-zoom and double-tap zoom, which iOS allows despite the viewport tag.
  document.addEventListener('gesturestart', (e) => e.preventDefault());
  document.addEventListener('dblclick', (e) => e.preventDefault());

  TPKeys.attach();
  updateStatus();
  TP.connect('remote');
})();
