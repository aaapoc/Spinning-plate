/* Editor: write scripts, place cues, and run the shoot from the MacBook. */
(function () {
  'use strict';
  const S = window.TPShared;
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
  UI.hydrateIcons();

  const textEl = $('text');
  const titleEl = $('titleInput');
  let currentId = null;

  /* ---------- Live preview ---------- */
  let metricsTimer = null;
  let previewMirrored = false;
  const view = new ScriptView($('preview'), {
    mirror: false,
    follow: true,
    tau: 0.1,
    onMetrics: () => {
      clearTimeout(metricsTimer);
      metricsTimer = setTimeout(sendMetrics, 150);
    },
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

  function applyPreviewMirror() {
    const s = TP.state.settings;
    view.setMirrorOverride(previewMirrored ? { x: !!s.mirrorX, y: !!s.mirrorY } : null);
  }
  $('previewMirror').addEventListener('change', (e) => {
    previewMirrored = e.target.checked;
    applyPreviewMirror();
  });

  // Scroll (trackpad / mouse wheel) over the preview to move the prompter.
  let wheelAcc = 0;
  const sendWheel = UI.throttle(() => {
    if (Math.abs(wheelAcc) < 0.01) return;
    TP.cmd('nudge', wheelAcc);
    wheelAcc = 0;
  }, 40);
  $('preview').addEventListener(
    'wheel',
    (e) => {
      e.preventDefault();
      const px = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaMode === 2 ? e.deltaY * view.vh : e.deltaY;
      wheelAcc += px / view.fontPx;
      sendWheel();
    },
    { passive: false }
  );
  $('preview').addEventListener('click', (e) => {
    const r = $('preview').getBoundingClientRect();
    let y = e.clientY - r.top;
    const s = TP.state.settings;
    if (previewMirrored && s.mirrorY) y = r.height - y;
    TP.cmd('seek', view.lineStartAtY(y));
  });

  function fitPreview() {
    const p = TP.state.clients.find((c) => c.role === 'prompter' && c.viewport);
    let w = 4;
    let h = 3;
    if (p && p.viewport.w > 0 && p.viewport.h > 0) {
      w = p.viewport.w;
      h = p.viewport.h;
    }
    $('preview').style.aspectRatio = w + ' / ' + h;
    $('previewMeta').textContent = p && p.viewport ? 'matches the ' + p.device + ' (' + w + '×' + h + ')' : 'no prompter yet · 4:3';
  }

  /* ---------- Script text ---------- */
  const pushText = UI.debounce(() => {
    if (!currentId) return;
    TP.send({ type: 'script:update', id: currentId, text: textEl.value });
    pendingText = false;
  }, 220);
  let pendingText = false;
  function flushText() {
    if (!pendingText) return;
    pushText.flush();
    TP.send({ type: 'script:update', id: currentId, text: textEl.value });
    pendingText = false;
  }
  textEl.addEventListener('input', () => {
    pendingText = true;
    pushText();
    updateStats(S.parseScript(textEl.value));
  });

  const pushTitle = UI.debounce(() => {
    if (currentId) TP.send({ type: 'script:update', id: currentId, title: titleEl.value.trim() || 'Untitled script' });
  }, 300);
  titleEl.addEventListener('input', pushTitle);
  titleEl.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
      e.preventDefault();
      textEl.focus();
    }
  });

  function setTextPreservingCaret(value) {
    if (textEl.value === value) return;
    const focused = document.activeElement === textEl;
    const a = textEl.selectionStart;
    const b = textEl.selectionEnd;
    const top = textEl.scrollTop;
    textEl.value = value;
    if (focused) {
      textEl.setSelectionRange(Math.min(a, value.length), Math.min(b, value.length));
    }
    textEl.scrollTop = top;
  }

  TP.on('script', (sc, meta) => {
    view.setScript(sc.text);
    const mine = meta && meta.by === TP.clientId;
    if (sc.id !== currentId) {
      currentId = sc.id;
      pendingText = false;
      textEl.value = sc.text;
      textEl.scrollTop = 0;
    } else if (!mine && !pendingText) {
      setTextPreservingCaret(sc.text);
    }
    if (document.activeElement !== titleEl) titleEl.value = sc.title || '';
    document.title = (sc.title || 'Untitled') + ' · Prompter editor';
    renderCues();
    updateStats(TP.state.parsed);
    renderLibrary();
  });

  function caretLine() {
    return textEl.value.slice(0, textEl.selectionStart).split('\n').length - 1;
  }

  /** Move the prompter to the line the cursor is on. */
  function promptFromCursor() {
    flushText();
    const lines = textEl.value.split('\n');
    let line = caretLine();
    // On a cue line, start at the first line of that section.
    if (/^#+(\s|$)/.test((lines[line] || '').trim())) line += 1;
    TP.cmd('seek', line, { pause: true });
    UI.toast('Prompter moved to line ' + (line + 1));
  }

  function replaceRange(start, end, insert, selStart, selEnd) {
    textEl.focus();
    textEl.setSelectionRange(start, end);
    // execCommand keeps the browser's undo history working.
    const ok = document.execCommand && document.execCommand('insertText', false, insert);
    if (!ok) {
      textEl.setRangeText(insert, start, end, 'end');
      textEl.dispatchEvent(new Event('input', { bubbles: true }));
    }
    if (selStart != null) textEl.setSelectionRange(selStart, selEnd);
  }

  $('cueBtn').addEventListener('click', () => {
    const v = textEl.value;
    const pos = textEl.selectionStart;
    const lineStart = v.lastIndexOf('\n', pos - 1) + 1;
    const lineEnd = v.indexOf('\n', pos) === -1 ? v.length : v.indexOf('\n', pos);
    const n = TP.state.parsed.cues.length + 1;
    const name = 'Section ' + n;
    const current = v.slice(lineStart, lineEnd);
    if (!current.trim()) {
      replaceRange(lineStart, lineEnd, '# ' + name, lineStart + 2, lineStart + 2 + name.length);
    } else {
      replaceRange(lineStart, lineStart, '# ' + name + '\n', lineStart + 2, lineStart + 2 + name.length);
    }
  });

  $('noteBtn').addEventListener('click', () => {
    const a = textEl.selectionStart;
    const b = textEl.selectionEnd;
    const sel = textEl.value.slice(a, b);
    if (sel) replaceRange(a, b, '[' + sel + ']', a, b + 2);
    else replaceRange(a, a, '[note]', a + 1, a + 5);
  });

  $('gotoBtn').addEventListener('click', promptFromCursor);

  textEl.addEventListener('keydown', (e) => {
    if ((e.metaKey || e.ctrlKey) && e.key === 'Enter') {
      e.preventDefault();
      promptFromCursor();
    } else if (e.key === 'Escape') {
      textEl.blur();
    }
  });

  function updateStats(parsed) {
    const wpm = TP.state.transport.wpm || S.SPEED.default;
    const secs = (parsed.totalWords / wpm) * 60;
    $('stats').textContent =
      parsed.totalWords.toLocaleString() + ' words · ' + parsed.cues.length + ' cue' + (parsed.cues.length === 1 ? '' : 's') + ' · ' + S.fmtTime(secs) + ' at ' + wpm + ' wpm';
  }

  /* ---------- Library ---------- */
  function renderLibrary() {
    const list = TP.state.library;
    $('libList').innerHTML = list
      .map((s) => {
        const on = s.id === TP.state.activeId;
        const when = new Date(s.updatedAt);
        const date = when.toLocaleDateString(undefined, { month: 'short', day: 'numeric' });
        return (
          '<li class="' + (on ? 'on' : '') + '"><button data-id="' + esc(s.id) + '"><span class="t">' + esc(s.title || 'Untitled script') +
          '</span><span class="m">' + (s.words || 0).toLocaleString() + ' words · ' + date + '</span></button></li>'
        );
      })
      .join('');
  }
  $('libList').addEventListener('click', (e) => {
    const b = e.target.closest('button[data-id]');
    if (!b) return;
    const id = b.getAttribute('data-id');
    if (id === TP.state.activeId) return;
    flushText();
    TP.send({ type: 'script:select', id });
  });
  TP.on('library', renderLibrary);

  $('newBtn').addEventListener('click', () => {
    flushText();
    TP.send({ type: 'script:create', title: 'Untitled script', text: '' });
    setTimeout(() => titleEl.select(), 150);
  });

  $('deleteBtn').addEventListener('click', () => {
    const s = TP.state.library.find((x) => x.id === currentId);
    if (!s) return;
    if (!confirm('Delete “' + (s.title || 'Untitled script') + '”? This cannot be undone.')) return;
    TP.send({ type: 'script:delete', id: currentId });
  });

  $('exportBtn').addEventListener('click', () => {
    const blob = new Blob([textEl.value], { type: 'text/plain;charset=utf-8' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = (titleEl.value.trim() || 'script').replace(/[\\/:*?"<>|]+/g, '-') + '.txt';
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 2000);
  });

  function importFiles(files) {
    const list = Array.from(files || []).filter((f) => /\.(txt|md|text|fountain)$/i.test(f.name) || f.type.startsWith('text/'));
    if (!list.length) {
      UI.toast('Only plain text files (.txt, .md) can be imported');
      return;
    }
    flushText();
    list.forEach((f) => {
      f.text().then((text) => {
        TP.send({ type: 'script:create', title: f.name.replace(/\.[^.]+$/, ''), text });
      });
    });
    UI.toast('Imported ' + list.length + ' script' + (list.length > 1 ? 's' : ''));
  }
  $('importBtn').addEventListener('click', () => $('importInput').click());
  $('importInput').addEventListener('change', (e) => {
    importFiles(e.target.files);
    e.target.value = '';
  });
  let dragDepth = 0;
  window.addEventListener('dragenter', (e) => {
    if (!e.dataTransfer || !Array.from(e.dataTransfer.types || []).includes('Files')) return;
    dragDepth++;
    $('dropHint').hidden = false;
  });
  window.addEventListener('dragleave', () => {
    dragDepth = Math.max(0, dragDepth - 1);
    if (!dragDepth) $('dropHint').hidden = true;
  });
  window.addEventListener('dragover', (e) => e.preventDefault());
  window.addEventListener('drop', (e) => {
    e.preventDefault();
    dragDepth = 0;
    $('dropHint').hidden = true;
    if (e.dataTransfer && e.dataTransfer.files.length) importFiles(e.dataTransfer.files);
  });

  /* ---------- Transport ---------- */
  document.querySelectorAll('.e-transport [data-act]').forEach((b) => {
    UI.pressable(b, () => {
      const act = b.getAttribute('data-act');
      if (act === 'retake') UI.toast('Retake · back to the take start');
      TP.cmd(act);
    });
  });
  UI.pressable($('slowerBtn'), (n) => TP.cmd('speedBy', n > 12 ? -10 : -5), { repeat: true });
  UI.pressable($('fasterBtn'), (n) => TP.cmd('speedBy', n > 12 ? 10 : 5), { repeat: true });
  const sendSpeed = UI.throttle((v) => TP.cmd('speed', v), 80);
  $('speedRange').addEventListener('input', (e) => {
    $('wpm').textContent = e.target.value;
    sendSpeed(Number(e.target.value));
  });

  TP.on('transport', (tr) => {
    $('wpm').textContent = tr.wpm;
    if (document.activeElement !== $('speedRange')) $('speedRange').value = tr.wpm;
    updateStats(TP.state.parsed);
    renderCues();
  });

  let lastPlay = '';
  function updatePlay() {
    const tr = TP.state.transport;
    const cd = S.countdownLeft(TP.serverNow(), tr);
    const st = cd > 0 ? 'c' + Math.ceil(cd) : tr.playing ? 'playing' : 'paused';
    if (st === lastPlay) return;
    lastPlay = st;
    const b = $('playBtn');
    b.classList.toggle('is-playing', st === 'playing');
    b.classList.toggle('is-counting', cd > 0);
    b.innerHTML = UI.icon(st === 'paused' ? 'play' : 'pause') + '<span>' + (cd > 0 ? 'Starting in ' + Math.ceil(cd) : st === 'playing' ? 'Pause' : 'Play') + '</span>';
  }

  /* ---------- Cues ---------- */
  function renderCues() {
    const parsed = TP.state.parsed;
    const cues = parsed.cues;
    const wpm = TP.state.transport.wpm || S.SPEED.default;
    $('cueEmpty').hidden = cues.length > 0;
    $('cueList').innerHTML = cues
      .map((c, i) => {
        const end = cues[i + 1] ? cues[i + 1].block : null;
        const secs = (S.wordsBetween(c.pos, end, parsed) / wpm) * 60;
        return (
          '<li data-i="' + i + '"><button data-cue="' + i + '"><span class="n">' + (i + 1) + '</span><span class="l">' + esc(c.label) +
          '</span><span class="d">' + S.fmtTime(secs) + '</span></button></li>'
        );
      })
      .join('');
    lastSection = null;
  }
  $('cueList').addEventListener('click', (e) => {
    const b = e.target.closest('button[data-cue]');
    if (b) TP.cmd('cue', Number(b.getAttribute('data-cue')));
  });

  let lastSection = null;
  function updateLive() {
    updatePlay();
    const parsed = view.parsed;
    const P = TP.currentP(view.metrics);
    const idx = S.sectionAt(P + 0.001, parsed.cues);
    if (idx !== lastSection) {
      lastSection = idx;
      document.querySelectorAll('#cueList li').forEach((li) => li.classList.toggle('on', Number(li.getAttribute('data-i')) === idx));
    }
    const wpm = TP.state.transport.wpm || S.SPEED.default;
    const next = parsed.cues[idx + 1];
    const secLeft = (S.wordsBetween(P, next ? next.pos : null, parsed) / wpm) * 60;
    const allLeft = (S.wordsBetween(P, null, parsed) / wpm) * 60;
    $('times').textContent = parsed.cues.length
      ? S.fmtTime(secLeft) + ' left in section · ' + S.fmtTime(allLeft) + ' left in script'
      : S.fmtTime(allLeft) + ' left in script';
  }
  setInterval(updateLive, 200);

  /* ---------- Display & playback settings ---------- */
  const SLIDERS = {
    fontScale: (v) => Math.round((v / S.DEFAULT_SETTINGS.fontScale) * 100) + '%',
    lineHeight: (v) => Number(v).toFixed(2),
    margin: (v) => Math.round(v * 100) + '%',
    readingLine: (v) => Math.round(v * 100) + '% from top',
  };
  const SELECTS = ['font', 'weight', 'theme', 'align'];
  const SWITCHES = ['mirrorX', 'mirrorY', 'showMarker', 'dimRead', 'showCues', 'showNotes', 'uppercase', 'autoStop'];
  const sendSetting = {};

  Object.keys(SLIDERS).forEach((key) => {
    const el = $('s-' + key);
    sendSetting[key] = UI.throttle((v) => TP.setSettings({ [key]: v }), 60);
    el.addEventListener('input', () => {
      $('o-' + key).textContent = SLIDERS[key](el.value);
      sendSetting[key](Number(el.value));
    });
  });
  SELECTS.forEach((key) => {
    $('s-' + key).addEventListener('change', (e) => {
      const v = key === 'weight' ? Number(e.target.value) : e.target.value;
      TP.setSettings({ [key]: v });
    });
  });
  SWITCHES.forEach((key) => {
    $('s-' + key).addEventListener('change', (e) => TP.setSettings({ [key]: e.target.checked }));
  });
  document.querySelectorAll('#countdownSeg button').forEach((b) => {
    b.addEventListener('click', () => TP.setSettings({ countdown: Number(b.getAttribute('data-v')) }));
  });
  $('topBtn').addEventListener('click', () => TP.cmd('top'));
  $('resetDisplay').addEventListener('click', () => {
    const d = S.DEFAULT_SETTINGS;
    const patch = {};
    ['fontScale', 'lineHeight', 'margin', 'readingLine', 'font', 'weight', 'theme', 'align', 'showMarker', 'dimRead', 'showCues', 'showNotes', 'uppercase'].forEach((k) => {
      patch[k] = d[k];
    });
    TP.setSettings(patch);
  });

  function refreshSettings(s) {
    Object.keys(SLIDERS).forEach((key) => {
      const el = $('s-' + key);
      if (document.activeElement !== el) el.value = s[key];
      $('o-' + key).textContent = SLIDERS[key](s[key]);
    });
    SELECTS.forEach((key) => {
      $('s-' + key).value = String(s[key]);
    });
    SWITCHES.forEach((key) => {
      $('s-' + key).checked = !!s[key];
    });
    document.querySelectorAll('#countdownSeg button').forEach((b) => {
      b.classList.toggle('on', Number(b.getAttribute('data-v')) === Number(s.countdown));
    });
  }

  TP.on('settings', (s) => {
    view.setSettings(s);
    applyPreviewMirror();
    refreshSettings(s);
  });

  /* ---------- Tabs ---------- */
  document.querySelectorAll('.e-tabs button').forEach((b) => {
    b.addEventListener('click', () => {
      const tab = b.getAttribute('data-tab');
      document.querySelectorAll('.e-tabs button').forEach((x) => x.classList.toggle('on', x === b));
      document.querySelectorAll('.e-tab').forEach((p) => {
        p.hidden = p.getAttribute('data-panel') !== tab;
      });
    });
  });

  /* ---------- Connection & devices ---------- */
  function updateConn() {
    const ok = TP.state.connected;
    $('connDot').className = 'status-dot ' + (ok ? 'ok' : 'warn');
    $('connText').textContent = ok ? 'Server running' : TP.state.everConnected ? 'Reconnecting to the server…' : 'Connecting…';
    const clients = TP.state.clients;
    const prompters = clients.filter((c) => c.role === 'prompter');
    const remotes = clients.filter((c) => c.role === 'remote');
    const chip = (role, list, label) =>
      list.length
        ? list.map((c) => '<span class="chip"><span class="status-dot ok"></span><b>' + label + '</b>' + esc(c.device) + '</span>').join('')
        : '<span class="chip missing">No ' + label.toLowerCase() + ' yet</span>';
    $('devices').innerHTML = ok ? chip('prompter', prompters, 'Prompter') + chip('remote', remotes, 'Remote') : '';
    fitPreview();
  }
  TP.on('connection', updateConn);
  TP.on('clients', updateConn);
  TP.on('hello', sendMetrics);

  /* ---------- Modals ---------- */
  function openModal(id) {
    $(id).hidden = false;
  }
  document.querySelectorAll('.modal-backdrop').forEach((m) => {
    m.addEventListener('click', (e) => {
      if (e.target === m || e.target.closest('[data-close]')) m.hidden = true;
    });
  });
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') document.querySelectorAll('.modal-backdrop').forEach((m) => (m.hidden = true));
  });
  $('connectBtn').addEventListener('click', () => {
    openModal('connectModal');
    UI.mountDeviceLinks($('connectModal'));
  });
  $('keysTable').innerHTML = TPKeys.HELP.map((r) => '<tr><td>' + esc(r[0]) + '</td><td>' + esc(r[1]) + '</td></tr>').join('');
  $('helpBtn').addEventListener('click', () => openModal('helpModal'));

  // First visit: show how to connect the other devices.
  try {
    if (!localStorage.getItem('tp-seen-connect')) {
      localStorage.setItem('tp-seen-connect', '1');
      let shown = false;
      TP.on('hello', () => {
        if (shown) return;
        shown = true;
        if (!TP.state.clients.some((c) => c.role === 'prompter' || c.role === 'remote')) {
          openModal('connectModal');
          UI.mountDeviceLinks($('connectModal'));
        }
      });
    }
  } catch (_) {
    /* private mode */
  }

  window.addEventListener('beforeunload', flushText);

  TPKeys.attach();
  updateConn();
  TP.connect('editor');
})();
