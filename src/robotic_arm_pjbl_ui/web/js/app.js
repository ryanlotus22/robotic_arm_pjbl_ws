// Panel Operator Robotic Arm PjBL: logika utama.
//
// Konsep:
//   aktual  = posisi robot dari /joint_states (model 3D solid)
//   target  = pose yang sedang diatur operator (bayangan biru di digital twin)
//   mode Pratinjau: kontrol hanya mengubah target; robot bergerak setelah "Jalankan ke target"
//   mode Langsung : setiap perubahan kontrol langsung dikirim ke robot
// Selama target belum diubah operator, target mengikuti posisi robot.

import { api, connectEvents } from './api.js';
import { initControls } from './controls.js';
import { initProgram } from './program.js';
import { initSystem } from './system.js';
import { initUji } from './uji.js';
import { Twin } from './twin.js';
import {
  $, $$, clamp, fmt, h, icon, isDialogOpen, maxDiff, stopAllHolds, store, toast,
} from './ui.js';
import { forwardKinematics, parseUrdf } from './urdf.js';

const STREAM_INTERVAL_MS = 50;      // perintah mode Langsung paling cepat 20x per detik
const HARD_MAX_DEG_S = 229.18;      // 4 rad/s, sama dengan backend
const SMOOTH_FACTOR = 1.5;          // profil gerak halus (puncak kecepatan 1.5x rata-rata)
const MOVE_MIN_S = 0.3;
const BUSY_STATES = new Set(['running', 'paused', 'step_wait']);
const DEG = Math.PI / 180;

// ------------------------------------------------------------------ keadaan
const S = {
  info: null,
  model: null,
  joints: [],
  lower: [],
  upper: [],
  arm: 4,
  settings: { max_speed_deg_s: 90, gripper_open_deg: 32, gripper_close_deg: 0, z_min_mm: 0 },
  connected: false,
  state: null,
  robot: null,
  run: { state: 'idle' },
  system: null,
  actual: null,
  target: null,
  dirty: false,
  mode: store.get('mode', 'preview') === 'live' ? 'live' : 'preview',
  positions: [],
  sequences: [],
  tabs: { left: store.get('tab.left', 'joint'), right: store.get('tab.right', 'positions') },
  runBusy: false,
  simPose: null,
};

let twin = null;
let simStatus = null;
let pendingGoal = null;   // target gerak yang baru dikirim, sampai server melaporkannya

// ---------------------------------------------------------------- event bus
const listeners = new Map();
function on(name, fn) {
  if (!listeners.has(name)) listeners.set(name, []);
  listeners.get(name).push(fn);
}
function emit(name, ...args) {
  for (const fn of listeners.get(name) || []) {
    try {
      fn(...args);
    } catch (error) {
      console.error(`[panel] handler ${name}:`, error);
    }
  }
}

// --------------------------------------------------------------- kinematika
function jointMap(deg) {
  const out = {};
  S.joints.forEach((j, i) => { out[j.name] = (deg[i] ?? 0) * DEG; });
  return out;
}

// FK dalam satuan panel: {tcp_mm, pitch_deg, lowest_mm, gap_mm, T}
function fk(deg) {
  if (!S.model || !deg) return null;
  const f = forwardKinematics(S.model, jointMap(deg), S.info?.tcp_link || 'gripper_tcp');
  if (!f) return null;
  return {
    tcp_mm: f.tcp.map((v) => v * 1000), pitch_deg: f.pitch / DEG, lowest_mm: f.lowest * 1000,
    gap_mm: f.gap, T: f.T,
  };
}

// Perkiraan durasi gerak halus (detik), sama dengan RobotLink.plan_duration di backend
function planDuration(from, to, fixed = null, factor = 1) {
  const dist = maxDiff(from, to);
  if (!Number.isFinite(dist)) return MOVE_MIN_S;
  const f = clamp(factor, 0.05, 1);
  const hard = (SMOOTH_FACTOR * dist) / HARD_MAX_DEG_S;
  const d = fixed ? fixed / f : (SMOOTH_FACTOR * dist) / (S.settings.max_speed_deg_s * f);
  return Math.max(d, hard, MOVE_MIN_S);
}

const robotReady = () => !!(S.robot && S.robot.alive && S.robot.ready);
const belowFloor = (f) => f && f.lowest_mm < S.settings.z_min_mm - 0.5;

// ------------------------------------------------------------------- target
function setTarget(values, { send = null, user = true } = {}) {
  if (!S.target) return;
  const next = S.target.slice();
  values.forEach((v, i) => {
    if (i < next.length && v !== null && v !== undefined && Number.isFinite(v)) {
      next[i] = Math.round(clamp(v, S.lower[i], S.upper[i]) * 1000) / 1000;
    }
  });
  S.target = next;
  if (user) S.dirty = true;
  targetChanged();
  if (send && S.mode === 'live') sendLive(send);
}

function setJoint(index, value, send = null) {
  const values = S.target.slice();
  values[index] = value;
  setTarget(values, { send });
}

function syncTarget() {
  S.dirty = false;
  if (S.actual) S.target = S.actual.slice();
  targetChanged();
}

function targetChanged() {
  emit('target');
  updateTwin();
  updateHud();
  updateActionBar();
}

function ghostPose() {
  if (!S.actual || !S.target) return null;
  if (S.dirty) return maxDiff(S.target, S.actual) > 0.05 ? S.target : null;
  const goal = S.robot?.goal_deg;
  if (goal && maxDiff(goal, S.actual) > 0.3) return goal;
  if (pendingGoal && performance.now() < pendingGoal.until) return pendingGoal.values;
  return null;
}

// -------------------------------------------------------------- perintah
const live = { pending: false, inFlight: false, timer: null, last: 0, stopAfter: false, warned: 0 };

function sendLive(kind) {
  if (S.runBusy) return;
  if (!robotReady()) {
    if (Date.now() - live.warned > 5000) {
      live.warned = Date.now();
      toast('Robot belum siap: perubahan hanya tampil di digital twin. Nyalakan robot di tab Sistem.', 'warn');
    }
    return;
  }
  if (kind === 'move') {
    moveTo(S.target, 'Gerak langsung');
    return;
  }
  live.pending = true;
  pumpStream();
}

function cancelStream() {
  live.pending = false;
  clearTimeout(live.timer);
  live.timer = null;
}

async function pumpStream() {
  if (live.inFlight || !live.pending) return;
  const wait = live.last + STREAM_INTERVAL_MS - performance.now();
  if (wait > 0) {
    if (!live.timer) {
      live.timer = setTimeout(() => {
        live.timer = null;
        pumpStream();
      }, wait);
    }
    return;
  }
  live.pending = false;
  live.inFlight = true;
  live.last = performance.now();
  try {
    await api.post('/api/command/stream', { joints_deg: S.target.slice() });
  } catch (error) {
    cancelStream();
    stopAllHolds();
    toast(error.message, 'error');
  } finally {
    live.inFlight = false;
    if (live.stopAfter) {
      // STOP ditekan saat perintah ini masih di jalan: kirim STOP lagi setelahnya
      live.stopAfter = false;
      api.post('/api/command/stop').catch(() => {});
    } else if (live.pending) {
      pumpStream();
    }
  }
}

async function moveTo(values, label = 'Gerak ke target', durationS = null) {
  if (S.runBusy) {
    toast('Sequence sedang berjalan. Hentikan dulu sebelum kontrol manual.', 'warn');
    return false;
  }
  cancelStream();
  const joints = values.map((v) => Math.round(v * 1000) / 1000);
  try {
    const body = { joints_deg: joints, label };
    if (durationS) body.duration_s = durationS;
    await api.post('/api/command/move', body);
    pendingGoal = { values: joints, until: performance.now() + 600 };
    S.dirty = false;
    targetChanged();
    return true;
  } catch (error) {
    toast(error.message, 'error');
    return false;
  }
}

async function runToTarget() {
  if (S.mode !== 'preview' || !S.target) return;
  if (!S.dirty || (S.actual && maxDiff(S.target, S.actual) < 0.05)) {
    toast('Target sama dengan posisi robot');
    return;
  }
  await moveTo(S.target, 'Gerak ke target');
}

async function stopAll() {
  stopAllHolds();
  cancelStream();
  if (live.inFlight) live.stopAfter = true;
  emit('stop');
  const btn = $('#btn-stop');
  btn.classList.remove('flash');
  void btn.offsetWidth;
  btn.classList.add('flash');
  pendingGoal = null;
  try {
    await api.post('/api/command/stop');
  } catch (error) {
    toast(`STOP gagal dikirim: ${error.message}`, 'error');
  }
  // mode Langsung: target harus kembali ke posisi robot supaya sentuhan kecil berikutnya
  // tidak melanjutkan gerak yang baru dihentikan
  if (S.mode === 'live') syncTarget();
}

// -------------------------------------------------------------- digital twin
const layers = new Map();
function setLayer(name, layer) {
  if (layer) layers.set(name, layer);
  else layers.delete(name);
  if (!twin) return;
  const markers = [];
  const paths = [];
  for (const l of layers.values()) {
    markers.push(...(l.markers || []));
    paths.push(...(l.paths || []));
  }
  twin.setMarkers(markers);
  twin.setPaths(paths);
}

function setSimPose(pose) {
  S.simPose = pose;
  if (twin) twin.setPose('sim', pose ? jointMap(pose) : null);
}

function updateTwin() {
  if (!twin) return;
  const solid = S.actual || S.target;
  twin.setPose('actual', solid ? jointMap(solid) : null);
  const ghost = ghostPose();
  twin.setPose('ghost', ghost ? jointMap(ghost) : null);
}

let pick = null;
function startPick({ z = 0, label = 'Klik titik di lantai', onPick, onCancel }) {
  cancelPick();
  if (!twin) {
    toast('Digital twin tidak tersedia di browser ini', 'error');
    return;
  }
  pick = { onPick, onCancel };
  $('#viewport').classList.add('picking');
  const hint = $('#pick-hint');
  hint.hidden = false;
  hint.textContent = `${label} (bidang z = ${fmt(z, 0)} mm) · Esc untuk batal`;
  twin.setPickMode((p) => {
    const cb = pick && pick.onPick;
    finishPick();
    if (cb) cb(p.map((v) => v * 1000));
  }, z / 1000, (p) => {
    setLayer('pick-hover', p ? { markers: [{ pos: p, color: [0.22, 0.74, 0.97], radius: 0.005 }] } : null);
  });
}
function finishPick() {
  pick = null;
  $('#viewport').classList.remove('picking');
  $('#pick-hint').hidden = true;
  if (twin) twin.setPickMode(null);
  setLayer('pick-hover', null);
}
function cancelPick() {
  if (!pick) return false;
  const cb = pick.onCancel;
  finishPick();
  if (cb) cb();
  return true;
}

// ------------------------------------------------------------------- tampilan
function setChip(el, cls, text) {
  const className = `chip ${cls}`.trim();
  if (el.className !== className) el.className = className;
  const t = el.querySelector('.chip-text');
  if (t.textContent !== text) t.textContent = text;
}

function updateChips() {
  setChip($('#chip-conn'), S.connected ? 'ok' : 'bad', S.connected ? 'Panel terhubung' : 'Panel terputus');
  const r = S.robot;
  const sys = S.system;
  let cls = '';
  let text = 'Robot ?';
  if (S.connected) {
    if (sys && sys.state === 'starting') [cls, text] = ['busy', 'Menyalakan robot…'];
    else if (sys && sys.state === 'stopping') [cls, text] = ['busy', 'Mematikan robot…'];
    else if (!r || !r.alive) [cls, text] = ['bad', 'Robot mati'];
    else if (!r.ready) [cls, text] = ['warn', 'Controller belum aktif'];
    else if (S.runBusy) [cls, text] = ['busy', S.run.state === 'running' ? 'Sequence berjalan' : 'Sequence dijeda'];
    else if (r.moving) [cls, text] = ['busy', 'Bergerak'];
    else [cls, text] = ['ok', 'Robot siap'];
  }
  setChip($('#chip-robot'), cls, text);

  const hw = r && r.alive ? r.hardware : null;
  const chip = $('#chip-mode');
  let modeCls = 'chip chip-mode';
  let modeText = 'Tidak terhubung';
  if (hw) {
    if (hw.mode === 'mock') [modeCls, modeText] = ['chip chip-mode sim', 'Simulasi'];
    else if (hw.mode === 'gazebo') [modeCls, modeText] = ['chip chip-mode gz', 'Gazebo'];
    else if (hw.mode === 'esp32') [modeCls, modeText] = ['chip chip-mode real', `Robot asli${hw.port ? ` · ${hw.port}` : ''}`];
    else modeText = hw.plugin || 'Hardware lain';
  }
  if (chip.className !== modeCls) chip.className = modeCls;
  if (chip.textContent !== modeText) chip.textContent = modeText;
}

function setCell(key, text) {
  const el = $(`#hud-tcp [data-k="${key}"]`);
  if (el && el.textContent !== text) el.textContent = text;
}

function updateHud() {
  const a = fk(S.actual);
  // saat robot bergerak (target tidak diubah operator), baris Target menunjukkan tujuan gerak
  const t = fk(S.dirty ? S.target : ghostPose() || S.target);
  ['x', 'y', 'z'].forEach((axis, i) => {
    setCell(`a${axis}`, a ? fmt(a.tcp_mm[i]) : '—');
    setCell(`t${axis}`, t ? fmt(t.tcp_mm[i]) : '—');
  });
  setCell('ap', a ? `${fmt(a.pitch_deg)}°` : '—');
  setCell('tp', t ? `${fmt(t.pitch_deg)}°` : '—');
  const note = $('#hud-note');
  let text = '';
  let cls = 'hud-note';
  if (belowFloor(t)) {
    text = `⚠ Target terlalu rendah: lengan sampai z = ${fmt(t.lowest_mm, 0)} mm (batas ${fmt(S.settings.z_min_mm, 0)} mm)`;
    cls += ' warn';
  } else if (!S.actual && S.info) {
    text = 'Robot belum terhubung: model 3D menampilkan target';
  }
  if (note.textContent !== text) note.textContent = text;
  if (note.className !== cls) note.className = cls;
}

function actionDescriptor() {
  if (simStatus) {
    return {
      kind: 'sim',
      title: `Simulasi: ${simStatus.name}`,
      sub: `Langkah ${simStatus.step + 1}/${simStatus.steps} · ${simStatus.label}`,
      progress: simStatus.progress,
      buttons: [{ text: 'Hentikan simulasi', icon: 'square', onclick: () => emit('sim-stop') }],
    };
  }
  if (!S.connected) {
    return { kind: '', title: 'Server panel terputus', sub: 'Menyambung ulang otomatis…', buttons: [] };
  }
  const run = S.run;
  if (S.runBusy) {
    const seq = S.sequences.find((s) => s.id === run.sequence_id);
    const step = seq && seq.steps[run.step];
    const loops = run.loops ? `${run.loop + 1}/${run.loops}` : `${run.loop + 1}/∞`;
    const title = { running: 'Sequence berjalan', paused: 'Sequence dijeda', step_wait: 'Menunggu tombol Lanjut' }[run.state];
    const buttons = [];
    if (run.state === 'paused') buttons.push({ text: 'Lanjutkan', icon: 'play', cls: 'btn-primary', onclick: () => api.post('/api/run/resume').catch((e) => toast(e.message, 'error')) });
    else if (run.state === 'step_wait') buttons.push({ text: 'Lanjut', icon: 'next', cls: 'btn-primary', onclick: () => api.post('/api/run/next').catch((e) => toast(e.message, 'error')) });
    else buttons.push({ text: 'Jeda', icon: 'pause', onclick: () => api.post('/api/run/pause').catch((e) => toast(e.message, 'error')) });
    buttons.push({ text: 'Stop', icon: 'square', cls: 'btn-danger-ghost', onclick: () => api.post('/api/run/stop').catch((e) => toast(e.message, 'error')) });
    return {
      kind: 'run',
      title: `${title}: ${run.name}`,
      sub: `Langkah ${run.step + 1}/${run.steps}${step ? ` · ${step.label}` : ''} · ulang ${loops}`,
      progress: run.state !== 'step_wait' && run.step_duration > 0 ? run.step_elapsed / run.step_duration : 0,
      buttons,
    };
  }
  if (S.mode === 'preview' && S.dirty && S.actual && S.target && maxDiff(S.target, S.actual) > 0.05) {
    const diff = maxDiff(S.target, S.actual);
    const t = fk(S.target);
    const ready = robotReady();
    let sub = `Beda terbesar ${fmt(diff)}° · perkiraan ${fmt(planDuration(S.actual, S.target))} s`;
    if (belowFloor(t)) sub = `⚠ Di bawah batas Z (lengan sampai z = ${fmt(t.lowest_mm, 0)} mm)`;
    else if (!ready) sub = 'Robot belum siap menerima perintah';
    return {
      kind: 'preview',
      title: 'Target belum dijalankan',
      sub,
      buttons: [
        { text: 'Samakan', icon: 'refresh', title: 'Buang target, samakan dengan posisi robot', onclick: syncTarget },
        { text: 'Jalankan ke target', icon: 'play', cls: 'btn-primary', title: 'Gerakkan robot ke target (Enter)', disabled: !ready, onclick: runToTarget },
      ],
    };
  }
  const motion = S.robot && S.robot.motion;
  if (motion && motion.source === 'manual' && S.robot.moving) {
    return {
      kind: 'run',
      title: `Bergerak: ${motion.label}`,
      sub: `${fmt(motion.elapsed_s)} / ${fmt(motion.duration_s)} s`,
      progress: motion.duration_s > 0 ? motion.elapsed_s / motion.duration_s : 0,
      buttons: [{ text: 'STOP', icon: 'stop', cls: 'btn-danger-ghost', onclick: stopAll }],
    };
  }
  const sys = S.system;
  if (sys && sys.state === 'starting') {
    return { kind: '', title: `Menyalakan robot: ${sys.label || sys.mode}`, sub: 'Menunggu arm_controller aktif…', buttons: [] };
  }
  if (!S.robot || !S.robot.alive) {
    return {
      kind: '',
      title: 'Robot belum menyala',
      sub: 'Digital twin tetap bisa dipakai untuk merencanakan gerak.',
      buttons: [{ text: 'Nyalakan di tab Sistem', icon: 'power', cls: 'btn-primary', onclick: () => switchTab('right', 'system') }],
    };
  }
  return null;
}

function updateActionBar() {
  const bar = $('#action-bar');
  const d = actionDescriptor();
  if (!d) {
    if (!bar.hidden) {
      bar.hidden = true;
      bar.dataset.key = '';
    }
    return;
  }
  bar.hidden = false;
  const key = [d.kind, d.progress !== undefined, ...d.buttons.map((b) => `${b.text}:${b.disabled ? 0 : 1}`)].join('|');
  if (bar.dataset.key !== key) {
    bar.dataset.key = key;
    bar.className = `hud hud-bc ${d.kind}`;
    // replaceChildren mengubah null menjadi teks "null", jadi elemen kosong dibuang dulu
    bar.replaceChildren(...[
      h('div', { class: 'msg' }, h('strong', { class: 'ab-title' }), h('small', { class: 'ab-sub' })),
      d.progress !== undefined ? h('div', { class: `progress ${d.kind === 'sim' ? 'sim' : ''}` }, h('i')) : null,
      d.buttons.length ? h('div', { class: 'btns' }, d.buttons.map((b) => h('button', {
        type: 'button', class: `btn btn-sm ${b.cls || ''}`, title: b.title, disabled: !!b.disabled, onclick: b.onclick,
      }, b.icon ? icon(b.icon) : null, b.text))) : null,
    ].filter(Boolean));
  }
  const title = bar.querySelector('.ab-title');
  const sub = bar.querySelector('.ab-sub');
  if (title.textContent !== d.title) title.textContent = d.title;
  if (sub.textContent !== (d.sub || '')) sub.textContent = d.sub || '';
  const fill = bar.querySelector('.progress > i');
  if (fill) fill.style.width = `${clamp(d.progress || 0, 0, 1) * 100}%`;
}

function setSimStatus(status) {
  simStatus = status;
  updateActionBar();
}

// ------------------------------------------------------------------ konsol log
const LEVEL_TEXT = { info: 'info', success: 'ok', warn: 'peringatan', error: 'kesalahan' };
function logTime(t) {
  const d = new Date(t * 1000);
  return d.toTimeString().slice(0, 8);
}
function addLog(entry, quiet = false) {
  const list = $('#console-list');
  const atBottom = list.scrollHeight - list.scrollTop - list.clientHeight < 30;
  list.appendChild(h('li', { class: `lv-${entry.level}`, title: LEVEL_TEXT[entry.level] || '' },
    h('time', {}, logTime(entry.t)), h('span', {}, entry.text)));
  while (list.children.length > 200) list.firstElementChild.remove();
  if (atBottom) list.scrollTop = list.scrollHeight;
  const last = $('#console-last');
  last.textContent = `${logTime(entry.t)}  ${entry.text}`;
  last.className = `console-last lv-${entry.level}`;
  if (!quiet && entry.level !== 'info') {
    toast(entry.text, entry.level === 'success' ? 'success' : entry.level === 'warn' ? 'warn' : 'error');
  }
}

// ---------------------------------------------------------------------- tab
function switchTab(group, tab) {
  const tabs = $(`.tabs[data-group="${group}"]`);
  if (!tabs) return;
  if (!tabs.querySelector(`[data-tab="${tab}"]`)) tab = tabs.querySelector('[data-tab]').dataset.tab;
  const panel = tabs.closest('.panel');
  for (const b of $$('[role="tab"]', tabs)) b.setAttribute('aria-selected', String(b.dataset.tab === tab));
  for (const p of $$('.tabpane', panel)) p.hidden = p.dataset.pane !== tab;
  S.tabs[group] = tab;
  store.set(`tab.${group}`, tab);
  emit('tab', group, tab);
}

// ------------------------------------------------------------- state server
function onState(st) {
  const wasAlive = !!(S.robot && S.robot.alive);
  S.state = st;
  S.robot = st.robot;
  S.run = st.run || { state: 'idle' };
  S.system = st.system;
  const actual = st.robot && st.robot.actual_deg ? st.robot.actual_deg : null;
  S.actual = actual;
  if (st.robot && st.robot.goal_deg) pendingGoal = null;

  const busy = BUSY_STATES.has(S.run.state);
  if (busy !== S.runBusy) {
    S.runBusy = busy;
    if (busy) {
      cancelStream();
      stopAllHolds();
      S.dirty = false;
    }
    emit('runbusy', busy);
  }
  // robot baru menyala saat mode Langsung: jangan kirim target lama
  if (actual && !wasAlive && S.mode === 'live') S.dirty = false;

  let targetMoved = false;
  if (actual && (!S.dirty || !S.target)) {
    targetMoved = !S.target || maxDiff(S.target, actual) > 0.01;
    S.target = actual.slice();
  }
  if (actual && twin) {
    const f = fk(actual);
    if (f) twin.pushTrail(f.tcp_mm.map((v) => v / 1000));
  }
  if (targetMoved) emit('target');
  updateTwin();
  updateChips();
  updateHud();
  updateActionBar();
  emit('state', st);
}

// ------------------------------------------------------------------- header
function renderMode() {
  for (const b of $$('#exec-mode button')) b.setAttribute('aria-checked', String(b.dataset.mode === S.mode));
  document.body.dataset.mode = S.mode;
}

function setMode(mode) {
  if (mode === S.mode) return;
  if (mode === 'live' && S.dirty && S.actual && maxDiff(S.target, S.actual) > 0.05) {
    toast('Target pratinjau dibuang: di mode Langsung target mengikuti robot.');
  }
  S.mode = mode;
  store.set('mode', mode);
  if (mode === 'live') syncTarget();
  renderMode();
  emit('mode', mode);
  updateActionBar();
}

function initHeader() {
  renderMode();
  for (const b of $$('#exec-mode button')) b.addEventListener('click', () => setMode(b.dataset.mode));
  $('#btn-stop').addEventListener('click', stopAll);

  const speed = $('#speed');
  const out = $('#speed-out');
  let speedTimer = null;
  speed.addEventListener('input', () => {
    out.textContent = `${speed.value}°/s`;
  });
  speed.addEventListener('change', () => {
    clearTimeout(speedTimer);
    speedTimer = setTimeout(async () => {
      try {
        await api.put('/api/settings', { max_speed_deg_s: Number(speed.value) });
      } catch (error) {
        toast(error.message, 'error');
      }
    }, 150);
  });
  on('settings', (s) => {
    if (document.activeElement === speed) return;
    speed.value = String(Math.round(s.max_speed_deg_s));
    out.textContent = `${Math.round(s.max_speed_deg_s)}°/s`;
  });

  for (const b of $$('[data-view]')) b.addEventListener('click', () => twin && twin.setView(b.dataset.view));
  for (const b of $$('[data-toggle]')) {
    const key = b.dataset.toggle;
    const value = store.get(`show.${key}`, true);
    b.setAttribute('aria-pressed', String(value));
    b.addEventListener('click', () => {
      const next = b.getAttribute('aria-pressed') !== 'true';
      b.setAttribute('aria-pressed', String(next));
      store.set(`show.${key}`, next);
      if (twin) twin.setShow(key, next);
    });
  }
  $('#btn-clear-trail').addEventListener('click', () => twin && twin.clearTrail());

  const consoleBox = $('#console');
  $('#console-toggle').addEventListener('click', () => {
    const open = !consoleBox.classList.contains('open');
    consoleBox.classList.toggle('open', open);
    $('#console-toggle').setAttribute('aria-expanded', String(open));
    if (open) $('#console-list').scrollTop = $('#console-list').scrollHeight;
  });

  for (const tabs of $$('.tabs')) {
    for (const b of $$('[role="tab"]', tabs)) b.addEventListener('click', () => switchTab(tabs.dataset.group, b.dataset.tab));
  }
}

// ----------------------------------------------------------------- keyboard
function initKeyboard(controls) {
  document.addEventListener('keydown', (e) => {
    if (isDialogOpen()) return;
    const el = e.target;
    const typing = el && el.closest && el.closest('input, select, textarea')
      && !['checkbox', 'radio', 'range', 'button'].includes(el.type);
    if (e.key === 'Escape') {
      if (cancelPick() || emitClose()) return;
      e.preventDefault();
      stopAll();
      return;
    }
    if (typing || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key === ' ' || e.code === 'Space') {
      e.preventDefault();
      if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
      if (!e.repeat) stopAll();
      return;
    }
    if (e.key === 'Enter') {
      if (el && el.closest && el.closest('button, a, summary, [role="tab"]')) return;
      e.preventDefault();
      runToTarget();
      return;
    }
    if (controls.handleKey(e)) e.preventDefault();
  });
}

// menu terbuka ditutup dulu oleh Esc (bukan STOP)
function emitClose() {
  const open = $$('.menu').filter((m) => !m.hidden);
  for (const m of open) m.hidden = true;
  return open.length > 0;
}

// ---------------------------------------------------------------------- mulai
function setLoading(text, error = false) {
  const box = $('#twin-loading');
  box.hidden = false;
  box.classList.toggle('error', error);
  $('#twin-loading-text').textContent = text;
}

async function loadInfo() {
  for (;;) {
    try {
      return await api.get('/api/robot');
    } catch (error) {
      setLoading(`Menunggu server panel… ${error.message}`, true);
      await new Promise((r) => setTimeout(r, 2000));
    }
  }
}

const ctx = {
  S, api, on, emit,
  fk, planDuration, robotReady, belowFloor,
  setTarget, setJoint, syncTarget, moveTo, runToTarget, sendLive, stopAll,
  setLayer, setSimPose, setSimStatus, switchTab, startPick, cancelPick,
  get twin() { return twin; },
};
// untuk debugging dari DevTools: panel.S (keadaan), panel.twin (digital twin)
window.panel = ctx;

async function boot() {
  initHeader();
  const controls = initControls(ctx);
  initProgram(ctx);
  initSystem(ctx);
  initUji(ctx);
  initKeyboard(controls);

  try {
    twin = new Twin($('#twin'), $('#twin-labels'));
    for (const key of ['ghost', 'trail', 'axes']) twin.setShow(key, store.get(`show.${key}`, true));
  } catch (error) {
    twin = null;
    setLoading(`Digital twin tidak bisa ditampilkan: ${error.message}`, true);
  }

  setLoading('Menghubungi server panel…');
  const info = await loadInfo();
  S.info = info;
  S.joints = info.joints;
  S.lower = info.joints.map((j) => j.lower_deg);
  S.upper = info.joints.map((j) => j.upper_deg);
  S.arm = info.arm_joints;
  S.settings = { ...S.settings, ...info.settings };
  S.model = parseUrdf(info.urdf);
  S.target = info.joints.map((j) => j.initial_deg);
  emit('info', info);
  emit('settings', S.settings);
  switchTab('left', S.tabs.left);
  switchTab('right', S.tabs.right);
  targetChanged();

  connectEvents({
    open() {
      S.connected = true;
      updateChips();
      updateActionBar();
      emit('connection', true);
    },
    close() {
      S.connected = false;
      cancelStream();
      stopAllHolds();
      updateChips();
      updateActionBar();
      emit('connection', false);
    },
    hello(data) {
      $('#console-list').replaceChildren();
      for (const entry of data.logs || []) addLog(entry, true);
      S.dataDir = data.data_dir;
      emit('hello', data);
    },
    state: onState,
    log: (entry) => addLog(entry),
    data: (info2) => emit('data', info2),
    settings(s) {
      S.settings = { ...S.settings, ...s };
      emit('settings', S.settings);
      updateHud();
      updateActionBar();
    },
  });

  if (twin) {
    try {
      twin.tcpLink = info.tcp_link || 'gripper_tcp';
      setLoading('Memuat model 3D…');
      await twin.load(info.urdf, (done, total) => setLoading(`Memuat model 3D… ${done}/${total}`));
      $('#twin-loading').hidden = true;
      updateTwin();
      setLayer('init', null);
      setSimPose(S.simPose);
    } catch (error) {
      setLoading(`Model 3D gagal dimuat: ${error.message}`, true);
    }
  }
}

boot();
