/*
 * Keep the screen from dimming or locking while the prompter or remote is open.
 *
 * Uses the Screen Wake Lock API where the browser allows it. Over plain http on
 * a local network iOS does not, so it falls back to looping a tiny silent video,
 * which iOS treats as "media playing" and keeps the screen on.
 * Must be started from a tap. For a guarantee, also set Auto-Lock to Never on
 * the iPad and iPhone (Settings > Display & Brightness > Auto-Lock).
 */
(function () {
  'use strict';
  let lock = null;
  let video = null;
  let wanted = false;
  let mode = null;

  function ensureVideo() {
    if (video) return video;
    video = document.createElement('video');
    video.setAttribute('playsinline', '');
    video.setAttribute('webkit-playsinline', '');
    video.setAttribute('loop', '');
    video.setAttribute('aria-hidden', 'true');
    video.setAttribute('title', 'Keep screen awake');
    video.src = '/media/keepawake.mp4';
    video.style.cssText =
      'position:fixed;right:0;bottom:0;width:2px;height:2px;opacity:0.01;pointer-events:none;z-index:-1;';
    document.body.appendChild(video);
    return video;
  }

  function playVideo() {
    const v = ensureVideo();
    const p = v.play();
    return (p && p.then ? p : Promise.resolve()).then(
      () => {
        mode = 'video';
        return mode;
      },
      () => null
    );
  }

  /** Call from a tap or click handler. Resolves to 'wakelock', 'video' or null. */
  function enable() {
    wanted = true;
    if ('wakeLock' in navigator && window.isSecureContext) {
      return navigator.wakeLock.request('screen').then(
        (l) => {
          lock = l;
          mode = 'wakelock';
          l.addEventListener('release', () => {
            lock = null;
          });
          return mode;
        },
        () => playVideo()
      );
    }
    // Start the video synchronously inside the tap, as iOS requires.
    return playVideo();
  }

  document.addEventListener('visibilitychange', () => {
    if (!wanted || document.visibilityState !== 'visible') return;
    if (mode === 'wakelock' && !lock) enable();
    else if (mode === 'video' && video && video.paused) video.play().catch(() => {});
  });

  window.TPWake = {
    enable,
    get mode() {
      return mode;
    },
  };
})();
