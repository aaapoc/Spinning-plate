/* Small UI helpers shared by the pages: icons, toasts, buttons, QR codes. */
(function () {
  'use strict';

  const P = 'fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"';
  const ICONS = {
    play: '<path d="M7 4.8v14.4a.8.8 0 0 0 1.2.7l11.6-7.2a.8.8 0 0 0 0-1.4L8.2 4.1a.8.8 0 0 0-1.2.7z" fill="currentColor"/>',
    pause: '<rect x="6" y="4.5" width="4.2" height="15" rx="1.2" fill="currentColor"/><rect x="13.8" y="4.5" width="4.2" height="15" rx="1.2" fill="currentColor"/>',
    prev: '<path d="M6 5v14" ' + P + '/><path d="M18.5 5.6v12.8a.6.6 0 0 1-.9.5L8.6 12.5a.6.6 0 0 1 0-1l9-6.4a.6.6 0 0 1 .9.5z" fill="currentColor"/>',
    next: '<path d="M18 5v14" ' + P + '/><path d="M5.5 5.6v12.8a.6.6 0 0 0 .9.5l9-6.4a.6.6 0 0 0 0-1l-9-6.4a.6.6 0 0 0-.9.5z" fill="currentColor"/>',
    retake: '<path d="M4.5 12a7.5 7.5 0 1 0 2.4-5.5" ' + P + '/><path d="M4.5 4.5v4.5H9" ' + P + '/>',
    lock: '<rect x="5" y="10.5" width="14" height="9.5" rx="2" ' + P + '/><path d="M8 10.5V8a4 4 0 0 1 8 0v2.5" ' + P + '/>',
    unlock: '<rect x="5" y="10.5" width="14" height="9.5" rx="2" ' + P + '/><path d="M8 10.5V8a4 4 0 0 1 7.6-1.8" ' + P + '/>',
    sliders: '<path d="M4 7h9M17 7h3M4 17h3M11 17h9" ' + P + '/><circle cx="15" cy="7" r="2" ' + P + '/><circle cx="9" cy="17" r="2" ' + P + '/>',
    plus: '<path d="M12 5v14M5 12h14" ' + P + '/>',
    minus: '<path d="M5 12h14" ' + P + '/>',
    up: '<path d="M6 15l6-6 6 6" ' + P + '/>',
    down: '<path d="M6 9l6 6 6-6" ' + P + '/>',
    top: '<path d="M5 5h14M7 14l5-5 5 5M12 9v11" ' + P + '/>',
    fullscreen: '<path d="M4 9V5a1 1 0 0 1 1-1h4M15 4h4a1 1 0 0 1 1 1v4M20 15v4a1 1 0 0 1-1 1h-4M9 20H5a1 1 0 0 1-1-1v-4" ' + P + '/>',
    mirror: '<path d="M12 3v18" ' + P + ' stroke-dasharray="2 3"/><path d="M9 7v10L3 12z" fill="currentColor"/><path d="M15 7v10l6-5z" ' + P + '/>',
    home: '<path d="M4 11l8-7 8 7M6 9.5V20h12V9.5" ' + P + '/>',
    qr: '<rect x="4" y="4" width="6" height="6" rx="1" ' + P + '/><rect x="14" y="4" width="6" height="6" rx="1" ' + P + '/><rect x="4" y="14" width="6" height="6" rx="1" ' + P + '/><path d="M14 14h2v2M20 14v.01M14 20h.01M17 17h3v3h-3z" ' + P + '/>',
    trash: '<path d="M4 7h16M9 7V4.5h6V7M6.5 7l1 13h9l1-13" ' + P + '/>',
    download: '<path d="M12 4v11M7 10.5l5 5 5-5M5 20h14" ' + P + '/>',
    upload: '<path d="M12 16V5M7 9.5l5-5 5 5M5 20h14" ' + P + '/>',
    close: '<path d="M6 6l12 12M18 6L6 18" ' + P + '/>',
    cue: '<path d="M6 21V4h11l-2 4 2 4H6" ' + P + '/>',
    note: '<path d="M8 4H5v16h3M16 4h3v16h-3" ' + P + '/>',
    target: '<circle cx="12" cy="12" r="7" ' + P + '/><circle cx="12" cy="12" r="2" fill="currentColor"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3" ' + P + '/>',
    devices: '<rect x="3" y="5" width="13" height="10" rx="1.5" ' + P + '/><path d="M7 19h5" ' + P + '/><rect x="16" y="9" width="5" height="10" rx="1.2" ' + P + '/>',
    file: '<path d="M7 3h7l5 5v13H7z" ' + P + '/><path d="M14 3v5h5" ' + P + '/>',
    help: '<circle cx="12" cy="12" r="9" ' + P + '/><path d="M9.5 9.5a2.5 2.5 0 1 1 3.5 2.3c-.6.3-1 .9-1 1.6v.6M12 17v.01" ' + P + '/>',
  };

  function icon(name, cls) {
    return '<svg class="ico ' + (cls || '') + '" viewBox="0 0 24 24" aria-hidden="true">' + (ICONS[name] || '') + '</svg>';
  }

  /** Replace every <i data-icon="name"> with its SVG. */
  function hydrateIcons(root) {
    (root || document).querySelectorAll('i[data-icon]').forEach((el) => {
      el.outerHTML = icon(el.getAttribute('data-icon'), el.className);
    });
  }

  let toastEl = null;
  let toastTimer = null;
  function toast(text, ms) {
    if (!toastEl) {
      toastEl = document.createElement('div');
      toastEl.className = 'toast';
      toastEl.setAttribute('role', 'status');
      document.body.appendChild(toastEl);
    }
    toastEl.textContent = text;
    toastEl.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => toastEl.classList.remove('show'), ms || 1400);
  }

  /**
   * Fire on touch-down (no 300 ms wait), optionally repeating while held.
   * fn receives the repeat count (0 for the first press).
   */
  function pressable(el, fn, opts) {
    const o = Object.assign({ repeat: false, guard: null }, opts || {});
    let t1 = null;
    let t2 = null;
    let active = false;
    const stop = () => {
      active = false;
      clearTimeout(t1);
      clearTimeout(t2);
      el.classList.remove('is-pressed');
    };
    el.addEventListener('pointerdown', (e) => {
      if (e.button > 0) return;
      e.preventDefault();
      if (o.guard && !o.guard()) return;
      active = true;
      el.classList.add('is-pressed');
      try {
        el.setPointerCapture(e.pointerId);
      } catch (_) {
        /* not supported */
      }
      fn(0);
      if (o.repeat) {
        let n = 0;
        const rep = () => {
          if (!active) return;
          n++;
          fn(n);
          t2 = setTimeout(rep, n > 10 ? 55 : 100);
        };
        t1 = setTimeout(rep, 380);
      }
    });
    el.addEventListener('pointerup', stop);
    el.addEventListener('pointercancel', stop);
    el.addEventListener('lostpointercapture', stop);
    // Keyboard activation (Enter / Space on a focused button).
    el.addEventListener('click', (e) => {
      if (e.detail === 0 && (!o.guard || o.guard())) fn(0);
    });
    el.addEventListener('contextmenu', (e) => e.preventDefault());
  }

  function debounce(fn, ms) {
    let t = null;
    const d = function () {
      const args = arguments;
      clearTimeout(t);
      t = setTimeout(() => fn.apply(null, args), ms);
    };
    d.flush = function () {
      clearTimeout(t);
    };
    return d;
  }

  function throttle(fn, ms) {
    let last = 0;
    let t = null;
    let args = null;
    return function () {
      args = arguments;
      const now = Date.now();
      const wait = ms - (now - last);
      if (wait <= 0) {
        last = now;
        fn.apply(null, args);
      } else if (!t) {
        t = setTimeout(() => {
          t = null;
          last = Date.now();
          fn.apply(null, args);
        }, wait);
      }
    };
  }

  function qrSvg(text) {
    if (!window.qrcode) return '';
    const qr = window.qrcode(0, 'M');
    qr.addData(text);
    qr.make();
    const n = qr.getModuleCount();
    const q = 2; // quiet zone, in modules
    let d = '';
    for (let r = 0; r < n; r++) {
      for (let c = 0; c < n; c++) if (qr.isDark(r, c)) d += 'M' + (c + q) + ' ' + (r + q) + 'h1v1h-1z';
    }
    const size = n + q * 2;
    return (
      '<svg viewBox="0 0 ' + size + ' ' + size + '" shape-rendering="crispEdges" role="img" aria-label="QR code for ' +
      text.replace(/"/g, '') +
      '"><rect width="100%" height="100%" fill="#fff"/><path d="' + d + '" fill="#000"/></svg>'
    );
  }

  /** Addresses other devices can use to reach this server. */
  function fetchHosts() {
    return fetch('/api/info', { cache: 'no-store' })
      .then((r) => r.json())
      .then((info) => {
        const hosts = info.hosts || [];
        const here = location.hostname;
        const isLocal = here === 'localhost' || here === '127.0.0.1' || here === '::1';
        if (!isLocal && !hosts.some((h) => h.host === here)) hosts.unshift({ host: here, label: here });
        if (!isLocal) {
          const i = hosts.findIndex((h) => h.host === here);
          if (i > 0) hosts.unshift(hosts.splice(i, 1)[0]);
        }
        return { port: info.port || location.port, hosts };
      });
  }

  /**
   * Fill a container with QR codes for the prompter and remote pages.
   * Expects elements with [data-qr="prompter"], [data-qr="remote"],
   * [data-url="prompter"], [data-url="remote"] and a select[data-hosts].
   */
  function mountDeviceLinks(root) {
    const select = root.querySelector('select[data-hosts]');
    const draw = (host, port) => {
      ['prompter', 'remote'].forEach((page) => {
        const url = 'http://' + host + (port && String(port) !== '80' ? ':' + port : '') + '/' + page;
        const q = root.querySelector('[data-qr="' + page + '"]');
        const u = root.querySelector('[data-url="' + page + '"]');
        if (q) q.innerHTML = qrSvg(url);
        if (u) u.textContent = url.replace(/^http:\/\//, '');
      });
    };
    return fetchHosts()
      .then((info) => {
        if (select) {
          select.innerHTML = info.hosts
            .map((h, i) => '<option value="' + i + '">' + h.label.replace(/</g, '&lt;') + '</option>')
            .join('');
          select.onchange = () => draw(info.hosts[select.value].host, info.port);
          select.closest('[data-hosts-row]') && (select.closest('[data-hosts-row]').hidden = info.hosts.length < 2);
        }
        if (info.hosts.length) draw(info.hosts[0].host, info.port);
        return info;
      })
      .catch(() => draw(location.hostname, location.port));
  }

  window.UI = { icon, hydrateIcons, toast, pressable, debounce, throttle, qrSvg, fetchHosts, mountDeviceLinks };
})();
