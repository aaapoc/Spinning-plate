/* Prompter display: the screen under the beam-splitter glass (the iPad). */
(function () {
  'use strict';
  const params = new URLSearchParams(location.search);
  const $ = (id) => document.getElementById(id);
  UI.hydrateIcons();

  const stage = $('stage');
  let metricsTimer = null;

  const view = new ScriptView(stage, {
    mirror: true,
    follow: true,
    tau: 0.1,
    onMetrics: () => {
      clearTimeout(metricsTimer);
      metricsTimer = setTimeout(sendMetrics, 60);
    },
  });

  // ?mirror=0 or ?mirror=1 overrides the shared setting on this screen only
  // (handy for a second, direct-view monitor).
  if (params.has('mirror')) {
    const on = params.get('mirror') !== '0';
    view.setMirrorOverride({ x: on, y: params.get('flip') === '1' });
  }

  function sendMetrics() {
    clearTimeout(metricsTimer);
    const m = view.metrics;
    TP.send({
      type: 'metrics',
      rev: TP.state.script.rev,
      tops: m.tops.map((v) => Math.round(v * 10000) / 10000),
      docLen: m.docLen,
      lineEm: m.lineEm,
      wordsPerEm: m.wordsPerEm,
      viewport: { w: view.vw, h: view.vh },
    });
  }

  /* ---------- Live state ---------- */
  TP.on('settings', (s) => {
    view.setSettings(s);
    $('mirrorBtn').classList.toggle('on', !!s.mirrorX);
  });
  TP.on('script', (sc) => {
    view.setScript(sc.text);
    $('hudTitle').textContent = sc.title || '';
    $('startTitle').textContent = sc.title || 'Ready when you are';
  });
  TP.on('hello', sendMetrics);
  TP.on('transport', updatePlay);
  TP.on('connection', updateStatus);
  TP.on('clients', updateStatus);

  function updatePlay() {
    const playing = TP.state.transport.playing;
    const btn = document.querySelector('.hud-play');
    btn.classList.toggle('is-playing', playing);
    btn.innerHTML = UI.icon(playing ? 'pause' : 'play') + '<span>' + (playing ? 'Pause' : 'Play') + '</span>';
  }

  function updateStatus() {
    const ok = TP.state.connected;
    $('offline').hidden = ok || !TP.state.everConnected;
    const remotes = TP.state.clients.filter((c) => c.role === 'remote' || c.role === 'editor');
    let text;
    if (!ok) text = TP.state.everConnected ? 'Reconnecting to the Mac…' : 'Connecting to the Mac…';
    else if (remotes.length) text = 'Connected · controlled by ' + remotes.map((c) => c.device + ' ' + c.role).join(', ');
    else text = 'Connected · open the remote on your phone';
    ['startDot', 'hudDot'].forEach((id) => {
      $(id).className = 'status-dot ' + (ok ? 'ok' : 'warn');
    });
    $('startStatus').textContent = text;
    $('hudStatus').textContent = text;
  }

  /* ---------- Start screen ---------- */
  const isStandalone = navigator.standalone || matchMedia('(display-mode: standalone)').matches;
  const isIOS = /iPad|iPhone/.test(navigator.userAgent) || (/Macintosh/.test(navigator.userAgent) && navigator.maxTouchPoints > 1);
  $('installTip').hidden = !(isIOS && !isStandalone);

  function canFullscreen() {
    const el = document.documentElement;
    return !!(el.requestFullscreen || el.webkitRequestFullscreen) && !isStandalone;
  }
  function isFullscreen() {
    return !!(document.fullscreenElement || document.webkitFullscreenElement);
  }
  function toggleFullscreen() {
    try {
      if (isFullscreen()) {
        (document.exitFullscreen || document.webkitExitFullscreen).call(document);
      } else {
        const el = document.documentElement;
        const p = (el.requestFullscreen || el.webkitRequestFullscreen).call(el);
        if (p && p.catch) p.catch(() => {});
      }
    } catch (_) {
      /* not allowed here */
    }
  }
  $('fsBtn').hidden = !canFullscreen();

  $('startBtn').addEventListener('click', () => {
    TPWake.enable();
    if (canFullscreen() && !isFullscreen()) toggleFullscreen();
    $('start').hidden = true;
  });

  /* ---------- Heads-up controls ---------- */
  let hudTimer = null;
  function showHud() {
    $('hud').hidden = false;
    clearTimeout(hudTimer);
    hudTimer = setTimeout(hideHud, 6000);
  }
  function hideHud() {
    $('hud').hidden = true;
  }
  stage.addEventListener('pointerup', () => {
    if (!$('start').hidden) return;
    if ($('hud').hidden) showHud();
    else hideHud();
  });
  $('hud').addEventListener('pointerdown', () => {
    clearTimeout(hudTimer);
    hudTimer = setTimeout(hideHud, 6000);
  });
  document.querySelectorAll('.hud [data-act]').forEach((b) => {
    UI.pressable(b, () => TP.cmd(b.getAttribute('data-act')));
  });
  $('mirrorBtn').addEventListener('click', () => TP.setSettings({ mirrorX: !TP.state.settings.mirrorX }));
  $('fsBtn').addEventListener('click', toggleFullscreen);

  TPKeys.attach({ f: toggleFullscreen, F: toggleFullscreen });

  updatePlay();
  updateStatus();
  TP.connect('prompter');
})();
