// Panel kiri: kontrol joint (FK) dan kontrol posisi XYZ (IK), jog, pose cepat, keyboard.

import {
  $, $$, clamp, fmt, fmtDeg, h, holdRepeat, icon, maxDiff, parseNum, store, toast,
} from './ui.js';

const JOG_STEPS = [1, 2, 5, 10, 20];
// sama dengan teleop_keyboard: q/a J1 atau X, w/s J2 atau Y, e/d J3 atau Z, r/f J4 atau pitch, t/g gripper
const KEYS = {
  q: [0, 1], a: [0, -1], w: [1, 1], s: [1, -1], e: [2, 1], d: [2, -1], r: [3, 1], f: [3, -1], t: [4, 1], g: [4, -1],
};
const AXES = ['x', 'y', 'z', 'pitch'];
const IK_COLOR = [0.22, 0.74, 0.97];

export function initControls(ctx) {
  const { S, api } = ctx;
  let step = JOG_STEPS.includes(store.get('jogStep', 5)) ? store.get('jogStep', 5) : 5;
  let rows = [];
  let gripRow = null;
  let ikBusy = false;
  let lastJog = null;          // {xyz, target}: posisi XYZ terakhir yang diminta lewat jog
  let picking = false;

  const fx = $('#ik-x');
  const fy = $('#ik-y');
  const fz = $('#ik-z');
  const fp = $('#ik-pitch');
  const lock = $('#ik-lock');
  const fields = [fx, fy, fz];

  // ---------------------------------------------------------- baris joint
  function buildRows() {
    const box = $('#joint-rows');
    box.replaceChildren();
    rows = S.joints.map((j, i) => {
      const range = h('input', {
        type: 'range', min: String(j.lower_deg), max: String(j.upper_deg), step: '0.5',
        'aria-label': `${j.code} ${j.label} (derajat)`,
      });
      const mark = h('i', { class: 'mark', hidden: true, title: 'Posisi robot sekarang' });
      const num = h('input', {
        type: 'number', class: 'jnum', min: String(j.lower_deg), max: String(j.upper_deg), step: '0.5',
        'aria-label': `Sudut ${j.label} (derajat)`,
      });
      const minus = h('button', { type: 'button', class: 'btn jbtn', title: `${j.label}: kurangi satu langkah jog` }, icon('minus'));
      const plus = h('button', { type: 'button', class: 'btn jbtn', title: `${j.label}: tambah satu langkah jog` }, icon('plus'));
      const actual = h('b', {}, '—');
      const row = h('div', { class: 'jrow', dataset: { joint: j.name } },
        h('div', { class: 'jhead' },
          h('span', { class: 'jcode' }, j.code),
          h('span', { class: 'jname' }, j.label),
          h('span', { class: 'jservo' }, j.servo),
          h('span', { class: 'jactual', title: 'Sudut robot sekarang' }, 'robot ', actual)),
        h('div', { class: 'jctrl' },
          minus,
          h('div', { class: 'slider' }, range, mark,
            h('div', { class: 'scale' }, h('span', {}, `${fmt(j.lower_deg, 0)}°`), h('span', {}, `${fmt(j.upper_deg, 0)}°`))),
          plus,
          num));
      range.addEventListener('input', () => ctx.setJoint(i, Number(range.value), 'stream'));
      num.addEventListener('change', () => {
        const v = parseNum(num.value);
        if (v === null) {
          num.value = fmt(S.target[i]);
          return;
        }
        ctx.setJoint(i, v, 'move');
      });
      holdRepeat(minus, () => jogJoint(i, -1));
      holdRepeat(plus, () => jogJoint(i, 1));
      box.appendChild(row);
      const item = { range, num, mark, actual, row, gap: null };
      if (j.name === 'gripper_servo') {
        item.gap = h('span', { class: 'gap', title: 'Perkiraan celah jari gripper dari model 3D' }, '');
        const open = h('button', { type: 'button', class: 'btn btn-sm', onclick: () => setGripper('open') }, icon('grip'), 'Buka');
        const close = h('button', { type: 'button', class: 'btn btn-sm', onclick: () => setGripper('close') }, icon('grip'), 'Tutup');
        item.open = open;
        item.close = close;
        row.appendChild(h('div', { class: 'grip-extra' }, open, close, item.gap));
        gripRow = item;
      }
      return item;
    });
    updateGripTitles();
    updateRows();
  }

  function setGripper(which) {
    const value = which === 'open' ? S.settings.gripper_open_deg : S.settings.gripper_close_deg;
    ctx.setJoint(S.joints.length - 1, value, 'move');
  }

  function updateGripTitles() {
    if (!gripRow) return;
    gripRow.open.title = `Buka gripper (${fmtDeg(S.settings.gripper_open_deg, 0)}, ubah di tab Sistem)`;
    gripRow.close.title = `Tutup gripper (${fmtDeg(S.settings.gripper_close_deg, 0)}, ubah di tab Sistem)`;
  }

  function jogJoint(i, dir) {
    if (S.runBusy || !S.target) return false;
    const j = S.joints[i];
    const current = S.target[i];
    const next = clamp(current + dir * step, j.lower_deg, j.upper_deg);
    if (Math.abs(next - current) < 1e-6) {
      toast(`${j.label} sudah di batas ${fmtDeg(next, 0)}`, 'warn');
      return false;
    }
    ctx.setJoint(i, next, 'stream');
    return true;
  }

  function updateRows() {
    if (!S.target) return;
    rows.forEach((r, i) => {
      const v = S.target[i];
      if (Number(r.range.value) !== v) r.range.value = String(v);
      if (document.activeElement !== r.num) {
        const text = fmt(v);
        if (r.num.value !== text) r.num.value = text;
      }
    });
    if (gripRow) {
      const f = ctx.fk(S.target);
      const text = f && f.gap_mm !== null ? `celah ≈ ${fmt(f.gap_mm, 0)} mm` : '';
      if (gripRow.gap.textContent !== text) gripRow.gap.textContent = text;
    }
  }

  function updateActualMarks() {
    rows.forEach((r, i) => {
      const a = S.actual ? S.actual[i] : null;
      if (a === null || a === undefined) {
        r.mark.hidden = true;
        if (r.actual.textContent !== '—') r.actual.textContent = '—';
        return;
      }
      const j = S.joints[i];
      r.mark.hidden = false;
      r.mark.style.setProperty('--f', String(clamp((a - j.lower_deg) / (j.upper_deg - j.lower_deg), 0, 1)));
      const text = fmtDeg(a);
      if (r.actual.textContent !== text) r.actual.textContent = text;
    });
  }

  // ----------------------------------------------------------- langkah jog
  function renderSteps() {
    const seg = $('#jog-step');
    seg.replaceChildren(...JOG_STEPS.map((v) => h('button', {
      type: 'button', role: 'radio', 'aria-checked': String(v === step), onclick: () => setStep(v),
    }, String(v))));
    $('#jog-step-label').textContent = S.tabs.left === 'xyz' ? 'Langkah jog (mm / °)' : 'Langkah jog (°)';
  }

  function setStep(v) {
    step = v;
    store.set('jogStep', v);
    renderSteps();
  }

  // -------------------------------------------------------------- pose cepat
  function buildPresets() {
    const box = $('#presets');
    box.replaceChildren(...(S.info.presets || []).map((p) => h('button', {
      type: 'button', class: 'btn btn-sm',
      title: `${p.name}: J1–J4 = ${p.joints_deg.map((v) => fmt(v, 0)).join(', ')}° (gripper tidak berubah)`,
      onclick: () => applyPreset(p),
    }, icon(p.id === 'awal' ? 'home' : 'target'), p.name.replace(/\s*\(.*\)$/, ''))));
  }

  function applyPreset(p) {
    if (S.runBusy) return;
    ctx.setTarget(p.joints_deg.slice(0, S.arm), { send: 'move' });
  }

  // ---------------------------------------------------------------- XYZ / IK
  function readXyz() {
    const xyz = fields.map((f) => parseNum(f.value));
    return xyz.some((v) => v === null) ? null : xyz;
  }

  function fillFromTarget() {
    const f = ctx.fk(S.target);
    if (!f) return;
    fields.forEach((el, i) => { el.value = fmt(f.tcp_mm[i]); });
    if (lock.checked) fp.value = fmt(f.pitch_deg);
    lastJog = null;
    updateIkLayer();
  }

  function updatePitchField() {
    fp.disabled = !lock.checked || S.runBusy;
    if (!lock.checked) {
      const f = ctx.fk(S.target);
      const text = f ? fmt(f.pitch_deg) : '';
      if (fp.value !== text) fp.value = text;
    }
  }

  function setLock(value) {
    lock.checked = value;
    store.set('lockPitch', value);
    if (value) {
      const f = ctx.fk(S.target);
      if (f && parseNum(fp.value) === null) fp.value = fmt(f.pitch_deg);
    }
    updatePitchField();
  }

  function showIkResult(result, requested) {
    const box = $('#ik-result');
    box.hidden = false;
    box.className = `ik-result ${result.success ? 'ok' : 'fail'}`;
    const angles = result.joints_deg.map((v, i) => [h('b', {}, `J${i + 1} ${fmt(v)}°`), i < 3 ? ' · ' : '']);
    const parts = [
      h('div', { class: 'status' }, icon(result.success ? 'check' : 'x'),
        result.success ? `IK berhasil (${result.iterations} iterasi)` : result.message),
      h('div', { class: 'angles' }, angles.flat()),
      h('div', { class: 'angles' },
        `TCP hasil (${result.tcp_mm.map((v) => fmt(v, 0)).join(', ')}) mm · pitch ${fmt(result.pitch_deg)}° · galat ${fmt(result.position_error_mm, 2)} mm`),
    ];
    if (!result.success && requested) {
      parts.push(h('div', { class: 'angles' }, 'Target tidak diubah. Coba titik lebih dekat ke base, atau lepas kunci pitch.'));
    }
    if (result.below_floor) {
      parts.push(h('div', { class: 'angles lv-warn' },
        `⚠ Lengan turun sampai z = ${fmt(result.lowest_mm, 0)} mm, di bawah batas Z minimum (${fmt(S.settings.z_min_mm, 0)} mm)`));
    }
    box.replaceChildren(...parts);
  }

  async function solveIk() {
    if (S.runBusy || ikBusy) return;
    const xyz = readXyz();
    if (!xyz) {
      toast('Isi X, Y, dan Z dulu (mm)', 'warn');
      return;
    }
    const pitch = lock.checked ? parseNum(fp.value) : null;
    if (lock.checked && pitch === null) {
      toast('Isi nilai pitch, atau lepas kunci pitch', 'warn');
      return;
    }
    ikBusy = true;
    const btn = $('#ik-solve');
    btn.disabled = true;
    try {
      const { result } = await api.post('/api/ik', {
        xyz_mm: xyz, pitch_deg: pitch, seed_deg: S.target.slice(0, S.arm), mode: 'full',
      });
      showIkResult(result, true);
      if (result.success) {
        ctx.setTarget(result.joints_deg.slice(0, S.arm), { send: 'move' });
        lastJog = { xyz, target: S.target.slice() };
      }
    } catch (error) {
      toast(error.message, 'error');
    } finally {
      ikBusy = false;
      btn.disabled = S.runBusy;
    }
  }

  // Jog XYZ: ketukan dikumpulkan di antrean lalu dikirim sebagai permintaan IK berurutan,
  // jadi ketukan cepat tidak hilang walau permintaan sebelumnya belum selesai.
  const jogQueue = { x: 0, y: 0, z: 0, pitch: 0 };
  const JOG_CAP = { x: 20, y: 20, z: 20, pitch: 10 };  // per permintaan IK (mm / derajat)
  let jogPromise = null;

  function jogAxis(axis, dir) {
    if (S.runBusy || !S.target) return false;
    jogQueue[axis] += dir * step;
    if (!jogPromise) {
      jogPromise = runJogQueue().finally(() => { jogPromise = null; });
    }
    return jogPromise;
  }

  function clearJogQueue() {
    for (const k of AXES) jogQueue[k] = 0;
  }

  async function runJogQueue() {
    while (AXES.some((k) => Math.abs(jogQueue[k]) > 1e-9)) {
      const delta = {};
      for (const k of AXES) {
        delta[k] = clamp(jogQueue[k], -JOG_CAP[k], JOG_CAP[k]);
        jogQueue[k] -= delta[k];
      }
      if (!(await jogOnce(delta))) {
        clearJogQueue();
        return false;
      }
    }
    return true;
  }

  async function jogOnce(delta) {
    if (S.runBusy || !S.target) return false;
    const f = ctx.fk(S.target);
    if (!f) return false;
    // titik awal jog: posisi yang terakhir diminta (tanpa galat IK) jika target belum diubah cara lain
    const base = lastJog && maxDiff(lastJog.target, S.target) < 0.01 ? lastJog.xyz.slice() : f.tcp_mm.slice();
    ['x', 'y', 'z'].forEach((k, i) => { base[i] += delta[k]; });
    let pitch = lock.checked ? parseNum(fp.value) : null;
    if (delta.pitch) {
      if (!lock.checked) setLock(true);
      pitch = clamp((parseNum(fp.value) ?? f.pitch_deg) + delta.pitch, -90, 90);
    }
    ikBusy = true;
    try {
      const { result } = await api.post('/api/ik', {
        xyz_mm: base, pitch_deg: pitch, seed_deg: S.target.slice(0, S.arm), mode: 'jog',
      });
      if (!result.success) {
        toast(result.message, 'warn');
        return false;
      }
      if (result.below_floor) {
        toast(`Batas Z minimum: lengan akan turun ke z = ${fmt(result.lowest_mm, 0)} mm`, 'warn');
        return false;
      }
      if (S.runBusy) return false;
      ctx.setTarget(result.joints_deg.slice(0, S.arm), { send: 'stream' });
      lastJog = { xyz: base, target: S.target.slice() };
      fields.forEach((el, i) => { el.value = fmt(base[i]); });
      if (pitch !== null) fp.value = fmt(pitch);
      updateIkLayer();
      return true;
    } catch (error) {
      toast(error.message, 'error');
      return false;
    } finally {
      ikBusy = false;
    }
  }

  function updateIkLayer() {
    const xyz = readXyz();
    if (S.tabs.left !== 'xyz' || !xyz) {
      ctx.setLayer('ik', null);
      return;
    }
    ctx.setLayer('ik', {
      markers: [{ pos: xyz.map((v) => v / 1000), color: IK_COLOR, css: '#38bdf8', label: 'Target XYZ', radius: 0.0065 }],
    });
  }

  function togglePick() {
    const btn = $('#ik-pick');
    if (picking) {
      ctx.cancelPick();
      return;
    }
    const z = parseNum(fz.value) ?? 0;
    picking = true;
    btn.setAttribute('aria-pressed', 'true');
    ctx.startPick({
      z,
      label: 'Klik titik tujuan TCP',
      onPick: (p) => {
        picking = false;
        btn.setAttribute('aria-pressed', 'false');
        fx.value = fmt(p[0], 0);
        fy.value = fmt(p[1], 0);
        fz.value = fmt(z, 0);
        lastJog = null;
        updateIkLayer();
        solveIk();
      },
      onCancel: () => {
        picking = false;
        btn.setAttribute('aria-pressed', 'false');
      },
    });
  }

  function renderMatrix() {
    const box = $('#fk-matrix');
    if (!box.closest('details').open) return;
    const f = ctx.fk(S.target);
    if (!f) {
      box.replaceChildren();
      return;
    }
    const T = f.T;
    const cells = [];
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        const v = T[c * 4 + r];
        cells.push(h('span', {}, c === 3 && r < 3 ? fmt(v * 1000, 1) : fmt(v, 3)));
      }
    }
    cells.push(h('span', { class: 'matrix-note' }, 'Kolom 1–3 = arah sumbu X, Y, Z TCP; kolom 4 = posisi TCP (mm). Pose target.'));
    box.replaceChildren(...cells);
  }

  // ---------------------------------------------------------- kunci saat run
  function setLocked(busy) {
    const panel = $('.panel-left');
    for (const el of $$('button, input, select', panel)) {
      if (el.closest('.tabs')) continue;
      el.disabled = busy;
    }
    let note = $('#lock-note');
    if (busy && !note) {
      note = h('p', { id: 'lock-note', class: 'hint lv-warn' }, 'Sequence sedang berjalan: kontrol manual dikunci. Tekan STOP untuk menghentikan.');
      $('.panel-left .panel-body').prepend(note);
    } else if (!busy && note) {
      note.remove();
    }
    if (!busy) updatePitchField();
  }

  // ------------------------------------------------------------- keyboard
  function handleKey(e) {
    const key = e.key.length === 1 ? e.key.toLowerCase() : e.key;
    if (KEYS[key]) {
      if (S.runBusy) return true;
      const [i, dir] = KEYS[key];
      if (i === S.joints.length - 1) jogJoint(i, dir);
      else if (S.tabs.left === 'xyz') jogAxis(AXES[i], dir);
      else jogJoint(i, dir);
      return true;
    }
    if (e.repeat) return false;
    if (key === 'm') {
      ctx.switchTab('left', S.tabs.left === 'xyz' ? 'joint' : 'xyz');
      return true;
    }
    if (key === 'p') {
      setLock(!lock.checked);
      toast(lock.checked ? `Pitch dikunci di ${fp.value}°` : 'Pitch bebas');
      return true;
    }
    if (key === '+' || key === '=') {
      setStep(JOG_STEPS[Math.min(JOG_STEPS.indexOf(step) + 1, JOG_STEPS.length - 1)]);
      toast(`Langkah jog ${step}`);
      return true;
    }
    if (key === '-' || key === '_') {
      setStep(JOG_STEPS[Math.max(JOG_STEPS.indexOf(step) - 1, 0)]);
      toast(`Langkah jog ${step}`);
      return true;
    }
    if (key === 'h') {
      const home = (S.info.presets || []).find((p) => p.id === 'awal');
      if (home) applyPreset(home);
      return true;
    }
    return false;
  }

  // ---------------------------------------------------------------- event
  $('#ik-solve').addEventListener('click', solveIk);
  $('#ik-from-target').addEventListener('click', fillFromTarget);
  $('#ik-pick').addEventListener('click', togglePick);
  lock.addEventListener('change', () => setLock(lock.checked));
  for (const el of [...fields, fp]) {
    el.addEventListener('input', () => {
      lastJog = null;
      updateIkLayer();
    });
    el.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') {
        e.preventDefault();
        e.stopPropagation();
        solveIk();
      }
    });
  }
  for (const btn of $$('[data-jog]')) {
    holdRepeat(btn, () => jogAxis(btn.dataset.jog, Number(btn.dataset.dir)), { delay: 350, interval: 60 });
  }
  $('#btn-sync').addEventListener('click', () => ctx.syncTarget());
  $('.fk-box').addEventListener('toggle', renderMatrix);
  lock.checked = !!store.get('lockPitch', false);

  ctx.on('info', () => {
    buildRows();
    buildPresets();
    renderSteps();
    updatePitchField();
  });
  ctx.on('target', () => {
    updateRows();
    updatePitchField();
    renderMatrix();
  });
  ctx.on('state', updateActualMarks);
  ctx.on('settings', updateGripTitles);
  ctx.on('stop', clearJogQueue);
  ctx.on('runbusy', (busy) => {
    if (busy) clearJogQueue();
    setLocked(busy);
  });
  ctx.on('tab', (group, tab) => {
    if (group !== 'left') return;
    renderSteps();
    if (tab === 'xyz' && !readXyz()) fillFromTarget();
    if (tab !== 'xyz' && picking) ctx.cancelPick();
    updateIkLayer();
  });

  return { handleKey };
}
