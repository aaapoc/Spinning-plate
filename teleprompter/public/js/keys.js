/*
 * Keyboard shortcuts. They also work with Bluetooth presentation clickers,
 * page turners and foot pedals, which send these same keys.
 *
 *   Space, K, B, .  Page Down   play / pause
 *   R, Page Up                  retake (back to where play was pressed)
 *   Up / Down                   back / forward one line (hold to keep moving)
 *   Left / Right                slower / faster
 *   [ / ]                       previous / next cue
 *   Home                        back to the top
 */
(function () {
  'use strict';

  const HELP = [
    ['Space · K · Page Down', 'Play / pause'],
    ['R · Page Up', 'Retake: back to where play was pressed'],
    ['↑ / ↓', 'Back / forward one line'],
    ['← / →', 'Slower / faster'],
    ['[ / ]', 'Previous / next cue'],
    ['Home', 'Back to the top'],
  ];

  function isTyping(el) {
    if (!el) return false;
    const tag = el.tagName;
    if (el.isContentEditable) return true;
    if (tag === 'TEXTAREA' || tag === 'SELECT') return true;
    if (tag === 'INPUT') {
      const t = (el.type || '').toLowerCase();
      return !['checkbox', 'radio', 'range', 'button', 'submit'].includes(t);
    }
    return false;
  }

  function attach(extra) {
    window.addEventListener('keydown', (e) => {
      if (e.metaKey || e.ctrlKey || e.altKey) return;
      if (isTyping(e.target)) return;
      const line = (TP.state.settings.lineHeight || 1.35) * 1;
      let handled = true;
      switch (e.key) {
        case ' ':
        case 'k':
        case 'K':
        case 'b':
        case 'B':
        case '.':
        case 'PageDown':
          if (!e.repeat) TP.cmd('toggle');
          break;
        case 'r':
        case 'R':
        case 'PageUp':
          if (!e.repeat) TP.cmd('retake');
          break;
        case 'ArrowUp':
          TP.cmd('nudge', -line);
          break;
        case 'ArrowDown':
          TP.cmd('nudge', line);
          break;
        case 'ArrowLeft':
          TP.cmd('speedBy', -5);
          break;
        case 'ArrowRight':
          TP.cmd('speedBy', 5);
          break;
        case '[':
          if (!e.repeat) TP.cmd('prevCue');
          break;
        case ']':
          if (!e.repeat) TP.cmd('nextCue');
          break;
        case 'Home':
          if (!e.repeat) TP.cmd('top');
          break;
        default:
          handled = extra && extra[e.key] ? (extra[e.key](e), true) : false;
      }
      if (handled) e.preventDefault();
    });
  }

  window.TPKeys = { attach, isTyping, HELP };
})();
