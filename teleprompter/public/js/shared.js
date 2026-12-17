/*
 * Shared teleprompter logic, used by both the server (Node) and every page
 * (browser). Keeping it in one file guarantees that the MacBook, the iPad and
 * the iPhone all compute the scroll position the same way.
 *
 * Position model
 * --------------
 * A script is split into blocks, one per source line. A position "P" is a
 * block coordinate: P = 3.5 means "halfway through line 4 of the script".
 * Because P is tied to the text, not to pixels, every screen can lay the text
 * out at its own size and still agree on what is at the reading line. Font
 * size, margins or a different screen never make the talent lose their place.
 *
 * Each screen measures its own layout ("metrics") in em units and converts P
 * to a pixel offset locally. Scrolling speed is in words per minute, turned
 * into em/s with the measured word density of the layout.
 *
 * Transport (play state) is a tiny timeline:
 *   { playing, wpm, anchor (P), t0 (server ms), stopAt (P|null), takeStart }
 * Position at any moment = anchor + elapsed time x speed. Devices only need a
 * new transport when someone presses a button; between presses every device
 * computes the position itself from a synced clock, so scrolling stays smooth
 * even over a busy Wi-Fi network.
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.TPShared = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  const DEFAULT_SETTINGS = {
    fontScale: 0.065, // font size as a fraction of the text column width
    lineHeight: 1.35,
    margin: 0.08, // side margin, fraction of screen width
    readingLine: 0.33, // reading line, fraction of screen height from the top
    font: 'system',
    weight: 600,
    align: 'left',
    uppercase: false,
    theme: 'white',
    mirrorX: true, // beam-splitter glass reverses the image
    mirrorY: false,
    showCues: true,
    showNotes: true,
    dimRead: true,
    showMarker: true,
    autoStop: false, // pause automatically when the next cue reaches the reading line
    countdown: 0, // seconds of 3-2-1 before scrolling starts
  };

  const LIMITS = {
    fontScale: [0.03, 0.16],
    lineHeight: [1.0, 2.2],
    margin: [0, 0.3],
    readingLine: [0.08, 0.75],
    weight: [300, 900],
    countdown: [0, 10],
  };

  const CHOICES = {
    font: ['system', 'helvetica', 'georgia', 'verdana', 'mono'],
    align: ['left', 'center'],
    theme: ['white', 'yellow', 'paper'],
  };

  const SPEED = { min: 40, max: 400, step: 5, default: 150 };

  // Fallback word density (words per em of text height) before a screen has
  // measured the real layout.
  const DEFAULT_WORDS_PER_EM = 0.4;

  function clamp(v, lo, hi) {
    return Math.min(hi, Math.max(lo, v));
  }

  function normalizeText(text) {
    return String(text == null ? '' : text).replace(/\r\n?/g, '\n');
  }

  /** Remove [stage directions] — they are shown to the talent but not read. */
  function stripNotes(line) {
    return line.replace(/\[[^\]]*\]/g, ' ');
  }

  function countWords(line) {
    const m = stripNotes(line).match(/[\p{L}\p{N}][\p{L}\p{N}'’\-]*/gu);
    return m ? m.length : 0;
  }

  const CUE_RE = /^#+(?:\s+(.*))?$/;

  /**
   * Split a script into blocks (exactly one per line, so block indexes match
   * line numbers) and collect cue points.
   *   "# Intro"   -> cue marker named "Intro"
   *   ""          -> blank spacer
   *   otherwise   -> a line of text the talent reads
   */
  function parseScript(text) {
    const lines = normalizeText(text).split('\n');
    const blocks = [];
    const cues = [];
    let totalWords = 0;
    for (let i = 0; i < lines.length; i++) {
      const raw = lines[i];
      const t = raw.trim();
      if (!t) {
        blocks.push({ type: 'blank', words: 0 });
        continue;
      }
      const m = CUE_RE.exec(t);
      if (m) {
        const label = (m[1] || '').trim() || 'Cue ' + (cues.length + 1);
        blocks.push({ type: 'cue', label, words: 0, cue: cues.length });
        // A cue's "ready" position is the top of the line after the marker, so
        // the first spoken line sits on the reading line.
        cues.push({ label, block: i, pos: i + 1 });
        continue;
      }
      const words = countWords(t);
      totalWords += words;
      blocks.push({ type: 'text', text: raw, words });
    }
    return { blocks, cues, totalWords, lineCount: lines.length };
  }

  /** Rough layout when no screen has measured the real one yet. */
  function estimateMetrics(parsed, settings) {
    const s = settings || DEFAULT_SETTINGS;
    const lh = s.lineHeight || 1.35;
    const charsPerLine = Math.max(8, 2 / (s.fontScale || 0.065));
    const tops = [];
    let y = 0;
    let textEm = 0;
    for (const b of parsed.blocks) {
      tops.push(y);
      let h;
      if (b.type === 'text') {
        const lines = Math.max(1, Math.ceil(b.text.trim().length / charsPerLine));
        h = lines * lh + 0.25;
        textEm += h;
      } else if (b.type === 'blank') h = 0.5 * lh;
      else h = s.showCues === false ? 0 : 1.6;
      y += h;
    }
    const wordsPerEm = textEm > 0 && parsed.totalWords > 0 ? parsed.totalWords / textEm : DEFAULT_WORDS_PER_EM;
    return { tops, docLen: y, lineEm: lh, wordsPerEm: clamp(wordsPerEm, 0.05, 3), estimated: true };
  }

  /** Block coordinate -> em offset from the top of the script. */
  function toEm(P, m) {
    const n = m.tops.length;
    if (!(P > 0) || n === 0) return 0;
    if (P >= n) return m.docLen;
    const i = Math.floor(P);
    const f = P - i;
    const top = m.tops[i];
    const next = i + 1 < n ? m.tops[i + 1] : m.docLen;
    return top + f * (next - top);
  }

  /** em offset -> block coordinate. */
  function fromEm(em, m) {
    const n = m.tops.length;
    if (n === 0 || !(em > 0)) return 0;
    if (em >= m.docLen) return n;
    let lo = 0;
    let hi = n - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (m.tops[mid] <= em) lo = mid;
      else hi = mid - 1;
    }
    const top = m.tops[lo];
    const next = lo + 1 < n ? m.tops[lo + 1] : m.docLen;
    const h = next - top;
    return lo + (h > 0 ? clamp((em - top) / h, 0, 1) : 0);
  }

  function emPerSec(wpm, m) {
    const wpe = m && m.wordsPerEm > 0 ? m.wordsPerEm : DEFAULT_WORDS_PER_EM;
    return wpm / 60 / wpe;
  }

  /** Scroll offset (em) at server time T. */
  function emAt(T, tr, m) {
    const anchorEm = toEm(tr.anchor, m);
    let em = anchorEm;
    if (tr.playing) {
      const dt = Math.max(0, T - tr.t0) / 1000;
      em += dt * emPerSec(tr.wpm, m);
      if (tr.stopAt != null) em = Math.min(em, Math.max(anchorEm, toEm(tr.stopAt, m)));
    }
    return clamp(em, 0, m.docLen);
  }

  function posAt(T, tr, m) {
    return fromEm(emAt(T, tr, m), m);
  }

  /** Seconds left in a pre-roll countdown, or 0. */
  function countdownLeft(T, tr) {
    return tr.playing && T < tr.t0 ? (tr.t0 - T) / 1000 : 0;
  }

  /** Index of the cue section containing P (-1 = before the first cue). */
  function sectionAt(P, cues) {
    let idx = -1;
    for (let i = 0; i < cues.length; i++) {
      if (cues[i].pos <= P + 1e-6) idx = i;
      else break;
    }
    return idx;
  }

  /** Words still to be read between P and endP (defaults to the end). */
  function wordsBetween(P, endP, parsed) {
    const blocks = parsed.blocks;
    const end = endP == null ? blocks.length : Math.min(endP, blocks.length);
    let total = 0;
    const start = Math.max(0, P);
    for (let i = Math.floor(start); i < end; i++) {
      const b = blocks[i];
      if (!b || !b.words) continue;
      const from = Math.max(start, i);
      const to = Math.min(end, i + 1);
      if (to > from) total += b.words * (to - from);
    }
    return total;
  }

  /**
   * Keep the reading position on the same words when the script is edited.
   * Works out which lines changed (common prefix and suffix) and shifts P if
   * the edit happened above the current line.
   */
  function remapPos(P, oldText, newText) {
    const a = normalizeText(oldText).split('\n');
    const b = normalizeText(newText).split('\n');
    let pre = 0;
    while (pre < a.length && pre < b.length && a[pre] === b[pre]) pre++;
    let suf = 0;
    while (suf < a.length - pre && suf < b.length - pre && a[a.length - 1 - suf] === b[b.length - 1 - suf]) suf++;
    const i = Math.floor(P);
    let out;
    if (i < pre) out = P;
    else if (i >= a.length - suf) out = P + (b.length - a.length);
    else if (a.length === b.length) out = P; // lines edited in place
    else out = Math.min(P, b.length - suf); // inside a replaced region: stay near its start
    return clamp(out, 0, b.length);
  }

  function sanitizeSettings(patch, base) {
    const out = Object.assign({}, base || DEFAULT_SETTINGS);
    if (!patch || typeof patch !== 'object') return out;
    for (const key of Object.keys(DEFAULT_SETTINGS)) {
      if (!(key in patch)) continue;
      const def = DEFAULT_SETTINGS[key];
      const v = patch[key];
      if (typeof def === 'boolean') out[key] = !!v;
      else if (typeof def === 'number') {
        const n = Number(v);
        if (!Number.isFinite(n)) continue;
        const lim = LIMITS[key];
        out[key] = lim ? clamp(n, lim[0], lim[1]) : n;
      } else if (CHOICES[key]) {
        if (CHOICES[key].includes(v)) out[key] = v;
      }
    }
    return out;
  }

  function fmtTime(sec) {
    if (!Number.isFinite(sec) || sec < 0) sec = 0;
    sec = Math.round(sec);
    const h = Math.floor(sec / 3600);
    const m = Math.floor((sec % 3600) / 60);
    const s = sec % 60;
    const ss = String(s).padStart(2, '0');
    return h > 0 ? h + ':' + String(m).padStart(2, '0') + ':' + ss : m + ':' + ss;
  }

  return {
    DEFAULT_SETTINGS,
    LIMITS,
    CHOICES,
    SPEED,
    DEFAULT_WORDS_PER_EM,
    clamp,
    normalizeText,
    stripNotes,
    countWords,
    parseScript,
    estimateMetrics,
    toEm,
    fromEm,
    emPerSec,
    emAt,
    posAt,
    countdownLeft,
    sectionAt,
    wordsBetween,
    remapPos,
    sanitizeSettings,
    fmtTime,
  };
});
