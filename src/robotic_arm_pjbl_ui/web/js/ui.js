// Fungsi bantu tampilan: pembuat elemen, ikon, toast, dialog, format angka, tombol tahan.

export const $ = (selector, root = document) => root.querySelector(selector);
export const $$ = (selector, root = document) => Array.from(root.querySelectorAll(selector));

const SVG_NS = 'http://www.w3.org/2000/svg';

export function icon(name) {
  const svg = document.createElementNS(SVG_NS, 'svg');
  svg.setAttribute('aria-hidden', 'true');
  const use = document.createElementNS(SVG_NS, 'use');
  use.setAttribute('href', `#i-${name}`);
  svg.appendChild(use);
  return svg;
}

// h('button', {class: 'btn', onclick: fn, title: '...'}, icon('play'), 'Teks')
export function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs || {})) {
    if (value === undefined || value === null || value === false) continue;
    if (key === 'class') el.className = value;
    else if (key === 'text') el.textContent = value;
    else if (key === 'dataset') Object.assign(el.dataset, value);
    else if (key === 'style') el.style.cssText = value;
    else if (key.startsWith('on') && typeof value === 'function') el.addEventListener(key.slice(2), value);
    else if (key in el && typeof value !== 'string') el[key] = value;
    else el.setAttribute(key, value === true ? '' : value);
  }
  for (const child of children.flat()) {
    if (child === null || child === undefined || child === false) continue;
    el.appendChild(child instanceof Node ? child : document.createTextNode(String(child)));
  }
  return el;
}

// ------------------------------------------------------------------ angka
export const clamp = (v, lo, hi) => Math.min(Math.max(v, lo), hi);
export function fmt(value, digits = 1) {
  if (value === null || value === undefined || !Number.isFinite(value)) return '—';
  const p = 10 ** digits;
  const out = (Math.round(value * p) / p).toFixed(digits);
  return out === `-${(0).toFixed(digits)}` ? (0).toFixed(digits) : out;
}
export const fmtDeg = (v, d = 1) => `${fmt(v, d)}°`;
export const maxDiff = (a, b) => (a && b ? Math.max(...a.map((v, i) => Math.abs(v - b[i]))) : Infinity);
export function parseNum(text) {
  if (text === null || text === undefined) return null;
  const s = String(text).trim().replace(',', '.');
  if (s === '') return null;
  const v = Number(s);
  return Number.isFinite(v) ? v : null;
}

// ------------------------------------------------------------------ toast
const recentToasts = new Map();
export function toast(text, level = 'info', ms = 3800) {
  const now = Date.now();
  if (now - (recentToasts.get(text) || 0) < 1500) return;  // pesan sama beruntun: tampil sekali
  recentToasts.set(text, now);
  const box = $('#toasts');
  const el = h('div', { class: `toast ${level}`, role: level === 'error' ? 'alert' : 'status' }, text);
  box.appendChild(el);
  while (box.children.length > 4) box.firstElementChild.remove();
  setTimeout(() => {
    el.classList.add('out');
    setTimeout(() => el.remove(), 250);
  }, level === 'error' ? ms + 2000 : ms);
}

// ------------------------------------------------------------------ dialog
// Pengganti alert/confirm/prompt: dialog({title, message, input?, okText, tone}) -> Promise
// confirm: true / null; prompt (input diisi string): teks / null
export function dialog({ title, message = '', input = null, label = '', okText = 'OK', cancelText = 'Batal', tone = '' }) {
  const d = $('#dialog');
  const field = $('#dialog-field');
  const inputEl = $('#dialog-input');
  const ok = $('#dialog-ok');
  $('#dialog-title').textContent = title;
  $('#dialog-message').textContent = message;
  $('#dialog-message').hidden = !message;
  $('#dialog-label').textContent = label;
  field.hidden = input === null;
  inputEl.value = input ?? '';
  ok.textContent = okText;
  ok.className = `btn btn-primary ${tone}`;
  $('#dialog-cancel').textContent = cancelText;
  $('#dialog-cancel').hidden = cancelText === null;
  d.returnValue = '';
  return new Promise((resolve) => {
    const onKey = (e) => {
      if (e.key === 'Enter') {
        e.preventDefault();
        d.close('ok');
      }
    };
    inputEl.addEventListener('keydown', onKey);
    d.addEventListener('close', () => {
      inputEl.removeEventListener('keydown', onKey);
      if (d.returnValue !== 'ok') resolve(null);
      else resolve(input === null ? true : inputEl.value);
    }, { once: true });
    d.showModal();
    if (input !== null) {
      inputEl.focus();
      inputEl.select();
    } else {
      ok.focus();
    }
  });
}
export const isDialogOpen = () => $('#dialog').open;

// ------------------------------------------------------- tombol tahan-ulang
// Aksi dijalankan saat ditekan, lalu diulang selama tombol ditahan (aksi async ditunggu dulu).
const holdStoppers = new Set();
export function holdRepeat(button, action, { delay = 380, interval = 80 } = {}) {
  let active = false;
  let timer = null;
  const stop = () => {
    active = false;
    clearTimeout(timer);
    timer = null;
  };
  const run = async (next) => {
    if (!active) return;
    let keep;
    try {
      keep = await action();
    } catch {
      keep = false;
    }
    if (keep === false) {
      stop();
      return;
    }
    if (active) timer = setTimeout(() => run(interval), next);
  };
  button.addEventListener('pointerdown', (e) => {
    if (e.button !== 0 || button.disabled) return;
    e.preventDefault();
    try {
      button.setPointerCapture(e.pointerId);
    } catch { /* abaikan */ }
    stop();
    active = true;
    run(delay);
  });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) button.addEventListener(type, stop);
  button.addEventListener('click', (e) => {
    // klik dari keyboard (Enter) tidak lewat pointerdown
    if (e.detail === 0 && !button.disabled) action();
  });
  holdStoppers.add(stop);
  return stop;
}
export function stopAllHolds() {
  for (const stop of holdStoppers) stop();
}

// ------------------------------------------------------------------ lain-lain
export function download(filename, text) {
  const url = URL.createObjectURL(new Blob([text], { type: 'application/json' }));
  const a = h('a', { href: url, download: filename });
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

export const store = {
  get(key, fallback) {
    try {
      const v = localStorage.getItem(`panel.${key}`);
      return v === null ? fallback : JSON.parse(v);
    } catch {
      return fallback;
    }
  },
  set(key, value) {
    try {
      localStorage.setItem(`panel.${key}`, JSON.stringify(value));
    } catch { /* penyimpanan browser penuh/ditolak: abaikan */ }
  },
};
