// Tab "Uji FK/IK": titik-titik dari stiker bening (P1'–P10) untuk pengujian kinematika.
//
// Koordinat stiker (mm): (0,0) = sumbu putar base, +X = depan robot (base 90°),
// +Y = kiri robot, Z = tinggi ujung gripper (TCP) dari permukaan meja/stiker.
// Untuk tiap titik: IK menghitung sudut joint, FK mengecek balik posisinya, dan
// hasil ukur (dari FK posisi aktual robot atau diukur manual di stiker) dibandingkan
// dengan target untuk mendapatkan error.

import { $, fmt, h, icon, parseNum, store, toast } from './ui.js';

// Titik bawaan sesuai stiker-bening_40x40 (mm)
const STIKER = [
  { name: "P1'", x: 135, y: 0 },
  { name: 'P2', x: 150, y: 0 },
  { name: 'P3', x: 220, y: 0 },
  { name: 'P4', x: 300, y: 0 },
  { name: 'P5', x: 75, y: 130 },
  { name: 'P6', x: 75, y: -130 },
  { name: 'P7', x: 200, y: 150 },
  { name: 'P8', x: 200, y: -150 },
  { name: 'P9', x: -50, y: -170 },
  { name: 'P10', x: 0, y: 180 },
];

// Sumbu putar base terhadap base_link (mm), dari joint "base" di URDF
const BASE_AXIS = [-14.5, -5.0];
const MARK_COLOR = [0.96, 0.27, 0.36];
const MARK_CSS = '#f43f5e';

export function initUji(ctx) {
  const { S, api } = ctx;
  const cfg = store.get('uji.cfg', { z: 20, pitch: '', rot: 0 });
  let points = store.get('uji.points', null) || STIKER.map((p) => ({ ...p }));
  const results = new Map();     // name -> hasil IK

  const save = () => {
    store.set('uji.points', points);
    store.set('uji.cfg', cfg);
  };

  // ------------------------------------------------- konversi koordinat
  // stiker -> base_link (dipakai IK/FK): base_link = sumbu + Rz(180° + rot) · (x, y)
  function toRobot(x, y, z) {
    const a = ((180 + cfg.rot) * Math.PI) / 180;
    const c = Math.cos(a), s = Math.sin(a);
    return [BASE_AXIS[0] + c * x - s * y, BASE_AXIS[1] + s * x + c * y, z];
  }
  function toStiker(p) {
    const a = (-(180 + cfg.rot) * Math.PI) / 180;
    const c = Math.cos(a), s = Math.sin(a);
    const dx = p[0] - BASE_AXIS[0], dy = p[1] - BASE_AXIS[1];
    return [c * dx - s * dy, s * dx + c * dy, p[2]];
  }
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], (a[2] ?? 0) - (b[2] ?? 0));
  const xyz = (p, d = 1) => `(${fmt(p[0], d)}, ${fmt(p[1], d)}, ${fmt(p[2], d)})`;

  // --------------------------------------------------------------- IK
  async function solve(p) {
    const pitch = parseNum(cfg.pitch);
    try {
      const { result } = await api.post('/api/ik', {
        xyz_mm: toRobot(p.x, p.y, cfg.z), pitch_deg: pitch, seed_deg: S.target?.slice(0, 4),
      });
      results.set(p.name, result);
    } catch (error) {
      results.set(p.name, { success: false, message: error.message });
    }
  }

  async function solveAll() {
    const btn = $('#uji-solve');
    btn.disabled = true;
    try {
      for (const p of points) await solve(p);
    } finally {
      btn.disabled = false;
    }
    render();
  }

  const fullJoints = (q4) => [...q4, S.target ? S.target[4] : 0];

  // ----------------------------------------------------------- tampilan
  function render() {
    const list = $('#uji-list');
    list.replaceChildren();
    for (const p of points) list.appendChild(card(p));
    updateLayer();
  }

  function card(p) {
    const r = results.get(p.name);
    const ok = r && r.success;
    const target = [p.x, p.y, cfg.z];
    let fkLine = null;
    if (r && r.tcp_mm) {
      const back = toStiker(r.tcp_mm);
      fkLine = h('div', { class: 'uji-line' }, h('span', { class: 'k' }, 'FK cek'),
        `${xyz(back)} · selisih ${fmt(dist(back, target), 2)} mm · pitch ${fmt(r.pitch_deg)}°`);
    }
    const mx = h('input', { type: 'number', step: '0.5', value: p.mx ?? '', placeholder: 'X', 'aria-label': `X terukur ${p.name}` });
    const my = h('input', { type: 'number', step: '0.5', value: p.my ?? '', placeholder: 'Y', 'aria-label': `Y terukur ${p.name}` });
    const errEl = h('span', { class: 'uji-err' });
    const updateErr = () => {
      p.mx = parseNum(mx.value);
      p.my = parseNum(my.value);
      save();
      if (p.mx === null || p.my === null) {
        errEl.textContent = '';
        return;
      }
      const e = Math.hypot(p.mx - p.x, p.my - p.y);
      errEl.textContent = `error ${fmt(e, 1)} mm`;
      errEl.className = `uji-err ${e <= 5 ? 'good' : e <= 15 ? 'mid' : 'bad'}`;
    };
    mx.addEventListener('input', updateErr);
    my.addEventListener('input', updateErr);
    updateErr();

    const fromActual = () => {
      const f = ctx.fk(S.actual);
      if (!f) {
        toast('Posisi robot belum terbaca', 'warn');
        return;
      }
      const s = toStiker(f.tcp_mm);
      mx.value = fmt(s[0], 1);
      my.value = fmt(s[1], 1);
      updateErr();
    };

    return h('div', { class: `card uji-card ${r ? (ok ? 'ok' : 'fail') : ''}` },
      h('div', { class: 'card-head' },
        h('strong', {}, p.name, h('span', { class: 'uji-xy' }, ` (${fmt(p.x, 0)}, ${fmt(p.y, 0)}) mm`)),
        h('span', { class: `uji-badge ${r ? (ok ? 'ok' : 'fail') : ''}` }, r ? (ok ? 'IK OK' : 'Tidak terjangkau') : '—'),
        h('div', { class: 'icon-btns' },
          h('button', { type: 'button', class: 'danger', title: 'Hapus titik', onclick: () => removePoint(p) }, icon('trash')))),
      r && r.joints_deg ? h('div', { class: 'uji-line' }, h('span', { class: 'k' }, 'IK J1–J4'),
        r.joints_deg.slice(0, 4).map((v) => `${fmt(v)}°`).join(' · ')) : null,
      fkLine,
      r && !ok ? h('div', { class: 'uji-line warn' }, r.message || 'IK gagal') : null,
      h('div', { class: 'uji-measure' }, h('span', { class: 'k' }, 'Terukur'), mx, my, errEl),
      h('div', { class: 'card-actions' },
        h('button', {
          type: 'button', class: 'btn btn-sm', disabled: !ok || S.mode === 'live' || S.runBusy,
          title: 'Tampilkan sebagai target (bayangan biru), robot belum bergerak',
          onclick: () => ctx.setTarget(r.joints_deg.slice(0, 4)),
        }, icon('eye'), 'Pratinjau'),
        h('button', {
          type: 'button', class: 'btn btn-sm', disabled: !ok || S.runBusy,
          title: 'Gerakkan robot ke titik ini',
          onclick: () => ctx.moveTo(fullJoints(r.joints_deg.slice(0, 4)), `Uji ${p.name}`),
        }, icon('play'), 'Gerak'),
        h('button', {
          type: 'button', class: 'btn btn-sm',
          title: 'Isi "Terukur" dari posisi robot aktual (FK dari sudut terukur)',
          onclick: fromActual,
        }, icon('target'), 'Dari aktual')));
  }

  // ------------------------------------------------------------- aksi
  function removePoint(p) {
    points = points.filter((q) => q !== p);
    results.delete(p.name);
    save();
    render();
  }

  function addPoint() {
    const x = parseNum($('#uji-new-x').value);
    const y = parseNum($('#uji-new-y').value);
    if (x === null || y === null) {
      toast('Isi X dan Y titik baru (mm)', 'warn');
      return;
    }
    let name = $('#uji-new-name').value.trim();
    if (!name) {
      let i = points.length + 1;
      while (points.some((q) => q.name === `P${i}`)) i += 1;
      name = `P${i}`;
    }
    if (points.some((q) => q.name === name)) {
      toast(`Nama ${name} sudah dipakai`, 'warn');
      return;
    }
    const p = { name, x, y };
    points.push(p);
    $('#uji-new-name').value = '';
    $('#uji-new-x').value = '';
    $('#uji-new-y').value = '';
    save();
    solve(p).then(render);
  }

  function resetPoints() {
    points = STIKER.map((p) => ({ ...p }));
    results.clear();
    save();
    solveAll();
  }

  async function saveToPositions() {
    const okPts = points.filter((p) => results.get(p.name)?.success);
    if (!okPts.length) {
      toast('Belum ada titik yang terjangkau. Tekan "Hitung IK" dulu.', 'warn');
      return;
    }
    let n = 0;
    for (const p of okPts) {
      const q = results.get(p.name).joints_deg.slice(0, 4);
      try {
        await api.post('/api/positions', { name: `Uji ${p.name}`, joints_deg: fullJoints(q) });
        n += 1;
      } catch (error) {
        toast(error.message, 'error');
        break;
      }
    }
    if (n) toast(`${n} titik disimpan di tab Posisi (nama "Uji P…")`, 'success');
  }

  function exportCsv() {
    const rows = [['titik', 'x_target_mm', 'y_target_mm', 'z_mm', 'ik', 'j1_deg', 'j2_deg', 'j3_deg', 'j4_deg',
      'x_fk_mm', 'y_fk_mm', 'z_fk_mm', 'x_terukur_mm', 'y_terukur_mm', 'error_mm']];
    for (const p of points) {
      const r = results.get(p.name);
      const q = r && r.joints_deg ? r.joints_deg.slice(0, 4) : ['', '', '', ''];
      const back = r && r.tcp_mm ? toStiker(r.tcp_mm) : ['', '', ''];
      const err = p.mx != null && p.my != null ? Math.hypot(p.mx - p.x, p.my - p.y) : '';
      const num = (v, d = 2) => (typeof v === 'number' ? v.toFixed(d) : v);
      rows.push([p.name, p.x, p.y, cfg.z, r ? (r.success ? 'OK' : 'GAGAL') : '',
        ...q.map((v) => num(v)), ...back.map((v) => num(v)), p.mx ?? '', p.my ?? '', num(err)]);
    }
    const text = rows.map((r) => r.join(',')).join('\n');
    const url = URL.createObjectURL(new Blob([text], { type: 'text/csv' }));
    const a = h('a', { href: url, download: 'uji_fk_ik.csv' });
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  // ----------------------------------------------- penanda di digital twin
  function updateLayer() {
    if (S.tabs.right !== 'uji') {
      ctx.setLayer('uji', null);
      return;
    }
    const markers = points.map((p) => {
      const pos = toRobot(p.x, p.y, 0).map((v) => v / 1000);
      const top = toRobot(p.x, p.y, cfg.z).map((v) => v / 1000);
      return { pos, color: MARK_COLOR, css: MARK_CSS, label: p.name, radius: 0.005, to: top };
    });
    ctx.setLayer('uji', { markers });
  }

  // ------------------------------------------------------------ pasang
  $('#uji-z').value = cfg.z;
  $('#uji-pitch').value = cfg.pitch;
  $('#uji-rot').value = String(cfg.rot);
  const onCfg = () => {
    cfg.z = parseNum($('#uji-z').value) ?? 0;
    cfg.pitch = $('#uji-pitch').value;
    cfg.rot = Number($('#uji-rot').value) || 0;
    save();
    results.clear();
    render();
  };
  $('#uji-z').addEventListener('change', onCfg);
  $('#uji-pitch').addEventListener('change', onCfg);
  $('#uji-rot').addEventListener('change', onCfg);
  $('#uji-solve').addEventListener('click', solveAll);
  $('#uji-add').addEventListener('click', addPoint);
  $('#uji-reset').addEventListener('click', resetPoints);
  $('#uji-save-pos').addEventListener('click', saveToPositions);
  $('#uji-csv').addEventListener('click', exportCsv);

  let solvedOnce = false;
  ctx.on('tab', (group, tab) => {
    if (group !== 'right') return;
    updateLayer();
    if (tab === 'uji' && !solvedOnce && S.info) {
      solvedOnce = true;
      solveAll();
    }
  });
  ctx.on('info', () => {
    render();
    if (S.tabs.right === 'uji' && !solvedOnce) {
      solvedOnce = true;
      solveAll();
    }
  });
  render();
}
