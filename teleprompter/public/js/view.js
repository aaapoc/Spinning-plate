/*
 * ScriptView renders a script inside a "stage" element exactly the way the
 * prompter shows it. The iPad prompter, the editor's live preview and the
 * remote's mini view all use it, so what you see on the Mac or phone is what
 * the talent sees.
 *
 * Layout is proportional: the font size is a fixed fraction of the text column
 * width, so text wraps the same way on every screen size.
 */
(function () {
  'use strict';
  const S = window.TPShared;

  const FONTS = {
    system: '-apple-system, BlinkMacSystemFont, "SF Pro Display", "Helvetica Neue", Arial, sans-serif',
    helvetica: '"Helvetica Neue", Helvetica, Arial, sans-serif',
    georgia: 'Georgia, "Times New Roman", serif',
    verdana: 'Verdana, Geneva, Tahoma, sans-serif',
    mono: '"SF Mono", Menlo, Monaco, Consolas, monospace',
  };

  // Settings that change how the text wraps (need a re-measure).
  const LAYOUT_KEYS = ['fontScale', 'lineHeight', 'margin', 'readingLine', 'font', 'weight', 'uppercase', 'showCues', 'showNotes'];

  function esc(s) {
    return s.replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
  }

  function inline(text) {
    return esc(text)
      .replace(/\[([^\]]*)\]/g, '<span class="tp-note">[$1]</span>')
      .replace(/\*([^*\n]+)\*/g, '<em class="tp-em">$1</em>');
  }

  const views = new Set();
  let rafStarted = false;
  function loop(now) {
    // Schedule the next frame first, and isolate each view, so an error can
    // never freeze the prompter mid-take.
    requestAnimationFrame(loop);
    for (const v of views) {
      try {
        v.tick(now);
      } catch (err) {
        console.error(err);
      }
    }
  }

  class ScriptView {
    /**
     * opts:
     *   mirror     apply the mirror settings (prompter only)
     *   follow     follow the live transport from TP
     *   tau        smoothing time constant in seconds (jumps glide, speed changes ease)
     *   onMetrics  called with (metrics, viewport) after every layout
     *   onFrame    called every frame with (em, view)
     */
    constructor(stage, opts) {
      this.stage = stage;
      this.opts = Object.assign({ mirror: false, follow: true, tau: 0.1 }, opts || {});
      stage.classList.add('tp-stage');
      stage.innerHTML =
        '<div class="tp-flip">' +
        '<div class="tp-doc"></div>' +
        '<div class="tp-dim"></div>' +
        '<div class="tp-marker"><i class="tp-arrow tp-arrow-l"></i><i class="tp-arrow tp-arrow-r"></i></div>' +
        '<div class="tp-countdown"></div>' +
        '</div>';
      this.flip = stage.querySelector('.tp-flip');
      this.doc = stage.querySelector('.tp-doc');
      this.dim = stage.querySelector('.tp-dim');
      this.marker = stage.querySelector('.tp-marker');
      this.countdownEl = stage.querySelector('.tp-countdown');

      this.settings = Object.assign({}, S.DEFAULT_SETTINGS);
      this.mirrorOverride = null;
      this.text = null;
      this.parsed = S.parseScript('');
      this.blockEls = [];
      this.endEl = null;
      this.metrics = { tops: [0], docLen: 1, lineEm: 1.35, wordsPerEm: S.DEFAULT_WORDS_PER_EM };
      this.fontPx = 16;
      this.vw = 0;
      this.vh = 0;
      this.readPx = 0;
      this.visualEm = null;
      this.overrideEm = null;
      this.lastFrame = 0;
      this.lastCountdown = '';
      this.applySettings();
      this.setScript('');

      this.constructed = true;
      this.ro = new ResizeObserver(() => this.layout());
      this.ro.observe(stage);
      if (document.fonts && document.fonts.ready) document.fonts.ready.then(() => this.layout());

      views.add(this);
      if (!rafStarted) {
        rafStarted = true;
        requestAnimationFrame(loop);
      }
    }

    setScript(text) {
      text = text || '';
      if (text === this.text) return;
      const oldText = this.text;
      const oldMetrics = this.metrics;
      const oldVisual = this.visualEm;
      this.text = text;
      this.parsed = S.parseScript(text);
      this.build();
      this.layout(true);
      // Keep the view on the same words while the text changes underneath.
      if (oldText != null && oldVisual != null) {
        const p = S.remapPos(S.fromEm(oldVisual, oldMetrics), oldText, text);
        this.visualEm = S.toEm(p, this.metrics);
      }
    }

    build() {
      const out = [];
      const blocks = this.parsed.blocks;
      for (let i = 0; i < blocks.length; i++) {
        const b = blocks[i];
        if (b.type === 'blank') out.push('<div class="tp-b tp-blank"></div>');
        else if (b.type === 'cue') out.push('<div class="tp-b tp-cue" data-cue="' + b.cue + '"><span>' + esc(b.label) + '</span></div>');
        else out.push('<p class="tp-b tp-text">' + inline(b.text) + '</p>');
      }
      out.push('<div class="tp-end"><span>End</span></div>');
      this.doc.innerHTML = out.join('');
      this.blockEls = Array.prototype.slice.call(this.doc.children, 0, blocks.length);
      this.endEl = this.doc.lastElementChild;
    }

    setSettings(s) {
      const prev = this.settings;
      this.settings = Object.assign({}, s);
      this.applySettings();
      if (LAYOUT_KEYS.some((k) => prev[k] !== s[k])) this.layout(true);
    }

    setMirrorOverride(v) {
      this.mirrorOverride = v;
      this.applySettings();
    }

    applySettings() {
      const s = this.settings;
      const st = this.stage;
      st.classList.remove('tp-theme-white', 'tp-theme-yellow', 'tp-theme-paper');
      st.classList.add('tp-theme-' + s.theme);
      st.classList.toggle('tp-hide-cues', !s.showCues);
      st.classList.toggle('tp-hide-notes', !s.showNotes);
      st.classList.toggle('tp-dim-read', !!s.dimRead);
      st.classList.toggle('tp-no-marker', !s.showMarker);
      st.classList.toggle('tp-caps', !!s.uppercase);
      st.classList.toggle('tp-center', s.align === 'center');
      this.doc.style.fontFamily = FONTS[s.font] || FONTS.system;
      this.doc.style.fontWeight = String(s.weight);
      this.doc.style.lineHeight = String(s.lineHeight);
      this.doc.style.setProperty('--lh', String(s.lineHeight));
      let mx = false;
      let my = false;
      if (this.mirrorOverride != null) {
        mx = this.mirrorOverride.x;
        my = this.mirrorOverride.y;
      } else if (this.opts.mirror) {
        mx = !!s.mirrorX;
        my = !!s.mirrorY;
      }
      this.flip.style.transform = mx || my ? 'scale(' + (mx ? -1 : 1) + ',' + (my ? -1 : 1) + ')' : '';
    }

    layout(force) {
      const w = this.stage.clientWidth;
      const h = this.stage.clientHeight;
      if (!w || !h) return;
      if (!force && w === this.vw && h === this.vh) return;
      const s = this.settings;
      const oldMetrics = this.metrics;
      const oldVisual = this.visualEm;
      const marginPx = w * s.margin;
      const col = Math.max(40, w - 2 * marginPx);
      const fontPx = Math.max(6, col * s.fontScale);
      this.vw = w;
      this.vh = h;
      this.fontPx = fontPx;
      this.readPx = h * s.readingLine;
      const ds = this.doc.style;
      ds.left = marginPx + 'px';
      ds.width = col + 'px';
      ds.fontSize = fontPx + 'px';
      ds.top = this.readPx + 'px';
      const lineMid = this.readPx + (fontPx * s.lineHeight) / 2;
      this.marker.style.top = lineMid + 'px';
      this.marker.style.setProperty('--arrow', Math.max(8, fontPx * 0.32) + 'px');
      this.dim.style.height = Math.max(0, this.readPx - fontPx * 0.1) + 'px';
      this.countdownEl.style.fontSize = Math.min(h * 0.42, w * 0.3) + 'px';
      this.measure();
      if (!force && oldVisual != null) {
        this.visualEm = S.toEm(S.fromEm(oldVisual, oldMetrics), this.metrics);
      } else if (force && oldVisual != null && oldMetrics.tops.length === this.metrics.tops.length) {
        this.visualEm = S.toEm(S.fromEm(oldVisual, oldMetrics), this.metrics);
      }
      if (this.opts.onMetrics) {
        // During construction the page has no reference to this view yet.
        const cb = () => this.opts.onMetrics(this.metrics, { w: this.vw, h: this.vh });
        if (this.constructed) cb();
        else queueMicrotask(cb);
      }
    }

    measure() {
      const fp = this.fontPx;
      const els = this.blockEls;
      const n = els.length;
      const tops = new Array(n);
      for (let i = 0; i < n; i++) tops[i] = els[i].offsetTop / fp;
      const docLen = Math.max(n ? tops[n - 1] : 0, this.endEl.offsetTop / fp);
      let textEm = 0;
      const blocks = this.parsed.blocks;
      for (let i = 0; i < n; i++) {
        if (blocks[i].type === 'text') textEm += (i + 1 < n ? tops[i + 1] : docLen) - tops[i];
      }
      const words = this.parsed.totalWords;
      const wpe = words > 0 && textEm > 0 ? S.clamp(words / textEm, 0.05, 3) : S.DEFAULT_WORDS_PER_EM;
      this.metrics = { tops, docLen, lineEm: this.settings.lineHeight, wordsPerEm: wpe };
    }

    /** Current target position in em, from the live transport. */
    targetEm() {
      if (this.overrideEm != null) return this.overrideEm;
      if (!this.opts.follow || !window.TP) return this.visualEm || 0;
      return S.emAt(TP.serverNow(), TP.state.transport, this.metrics);
    }

    /** em offset of whatever is drawn at stage y (px from the top). */
    emAtY(y) {
      return (this.visualEm || 0) + (y - this.readPx) / this.fontPx;
    }

    /** Block coordinate of the start of the visual line drawn at stage y. */
    lineStartAtY(y) {
      const em = Math.max(0, this.emAtY(y));
      const m = this.metrics;
      const P = S.fromEm(em, m);
      const i = Math.min(Math.floor(P), m.tops.length - 1);
      if (i < 0) return 0;
      const top = m.tops[i];
      const lh = this.settings.lineHeight;
      const lineIdx = Math.floor((em - top) / lh + 0.0001);
      return S.fromEm(top + lineIdx * lh, m);
    }

    tick(now) {
      const dt = this.lastFrame ? Math.min(0.1, (now - this.lastFrame) / 1000) : 0;
      this.lastFrame = now;
      if (!this.vw) return;
      const target = this.targetEm();
      const lh = this.settings.lineHeight;
      if (this.visualEm == null || Math.abs(target - this.visualEm) > 30 * lh || this.overrideEm != null) {
        this.visualEm = target;
      } else {
        const k = 1 - Math.exp(-dt / Math.max(0.001, this.opts.tau));
        this.visualEm += (target - this.visualEm) * k;
        if (Math.abs(target - this.visualEm) < 0.0005) this.visualEm = target;
      }
      this.render(this.visualEm);

      if (this.opts.follow && window.TP) {
        const left = S.countdownLeft(TP.serverNow(), TP.state.transport);
        const label = left > 0 ? String(Math.ceil(left)) : '';
        if (label !== this.lastCountdown) {
          this.lastCountdown = label;
          this.countdownEl.textContent = label;
          this.stage.classList.toggle('tp-counting', !!label);
        }
      }
      if (this.opts.onFrame) this.opts.onFrame(this.visualEm, this);
    }

    render(em) {
      const dpr = window.devicePixelRatio || 1;
      const px = Math.round(-em * this.fontPx * dpr) / dpr;
      if (px !== this.lastPx) {
        this.lastPx = px;
        this.doc.style.transform = 'translate3d(0,' + px + 'px,0)';
      }
    }

    destroy() {
      views.delete(this);
      this.ro.disconnect();
    }
  }

  window.ScriptView = ScriptView;
  window.TPFonts = FONTS;
})();
