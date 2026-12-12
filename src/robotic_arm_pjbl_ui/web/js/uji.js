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
    if (typeof renderBook === 'function') renderBook();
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

  // ---------------------------------------- rumus buku (tulisan tangan)
  // Langkah IK persis seperti catatan di docs/images/FK_IK.jpeg. Sudut buku -> servo:
  //   J1 = 90 + θ1 (θ1 = 0 menghadap +X stiker), J2 = θ2 (0 = mendatar),
  //   J3 = 90 + θ3 (θ3 = 0 lurus dengan lengan atas), J4 = 90 + θ4.
  const BUKU = { d1: 66.2, off: 20, l2: 125, l3: 124.8, l4: 116.73 };
  const bk = { ...BUKU, ...store.get('uji.buku', {}) };
  const bkCfg = store.get('uji.bukuCfg', { point: "P1'", phi: 0, variant: 'cos', branch: 'down' });
  const R2D = 180 / Math.PI, D2R = Math.PI / 180;

  function bookIk(X, Y, Z, phiDeg) {
    const f = phiDeg * D2R;
    const t1 = Math.atan2(Y, X);
    const rp = Math.hypot(X, Y) + bk.off;
    const zp = Z - bk.d1;
    const rw = rp - bk.l4 * Math.cos(f);
    const zw = zp - bk.l4 * (bkCfg.variant === 'sin' ? Math.sin(f) : Math.cos(f));
    const k = (rw * rw + zw * zw - bk.l2 ** 2 - bk.l3 ** 2) / (2 * bk.l2 * bk.l3);
    const out = { t1: t1 * R2D, rp, zp, rw, zw, k };
    if (!(Math.abs(k) <= 1)) return { ...out, reach: false };
    const t3 = (bkCfg.branch === 'up' ? -1 : 1) * Math.acos(k);
    const t2 = Math.atan2(zw, rw) - Math.atan2(bk.l3 * Math.sin(t3), bk.l2 + bk.l3 * Math.cos(t3));
    const t4 = f - t2 - t3;
    return { ...out, reach: true, t2: t2 * R2D, t3: t3 * R2D, t4: t4 * R2D };
  }

  // FK buku (suku 116,73 dengan cos/sin seperti dua suku sebelumnya) untuk cek balik
  function bookFk(t1, t2, t3, t4) {
    const [a, b, c, d] = [t1, t2, t3, t4].map((v) => v * D2R);
    const r = bk.l2 * Math.cos(b) + bk.l3 * Math.cos(b + c) + bk.l4 * Math.cos(b + c + d) - bk.off;
    return [r * Math.cos(a), r * Math.sin(a),
      bk.d1 + bk.l2 * Math.sin(b) + bk.l3 * Math.sin(b + c) + bk.l4 * Math.sin(b + c + d)];
  }

  function renderBook() {
    const sel = $('#bk-point');
    const names = points.map((p) => p.name);
    if (!names.includes(bkCfg.point)) bkCfg.point = names[0];
    if (sel.options.length !== names.length || [...sel.options].some((o, i) => o.value !== names[i])) {
      sel.replaceChildren(...points.map((p) => h('option', { value: p.name }, `${p.name} (${fmt(p.x, 0)}, ${fmt(p.y, 0)})`)));
    }
    sel.value = bkCfg.point;
    const out = $('#bk-out');
    out.replaceChildren();
    const p = points.find((q) => q.name === bkCfg.point);
    if (!p) return;
    const Z = cfg.z;
    const r = bookIk(p.x, p.y, Z, bkCfg.phi);
    const row = (k, v, cls = '') => h('tr', { class: cls }, h('th', {}, k), h('td', {}, v));
    const rows = [
      row('Target', `X ${fmt(p.x, 1)} · Y ${fmt(p.y, 1)} · Z ${fmt(Z, 1)} mm · φ ${fmt(bkCfg.phi, 0)}°`),
      row('θ1 = atan2(Y, X)', `${fmt(r.t1, 2)}°`),
      row("r' = √(X²+Y²) + " + fmt(bk.off, 1), `${fmt(r.rp, 2)} mm`),
      row("z' = Z − " + fmt(bk.d1, 1), `${fmt(r.zp, 2)} mm`),
      row(`r_w = r' − ${fmt(bk.l4, 2)} cos φ`, `${fmt(r.rw, 2)} mm`),
      row(`z_w = z' − ${fmt(bk.l4, 2)} ${bkCfg.variant === 'sin' ? 'sin' : 'cos'} φ`, `${fmt(r.zw, 2)} mm`),
      row('cos θ3', fmt(r.k, 4), Math.abs(r.k) > 1 ? 'bad' : ''),
    ];
    let J = null;
    if (r.reach) {
      rows.push(row('θ3', `${fmt(r.t3, 2)}°`), row('θ2', `${fmt(r.t2, 2)}°`), row('θ4 = φ − θ2 − θ3', `${fmt(r.t4, 2)}°`));
      J = [90 + r.t1, r.t2, 90 + r.t3, 90 + r.t4];
    }
    out.appendChild(h('table', { class: 'bk-table' }, h('tbody', {}, rows)));

    if (!r.reach) {
      out.appendChild(h('p', { class: 'bk-msg bad' }, `Tidak terjangkau: |cos θ3| = ${fmt(Math.abs(r.k), 3)} > 1 (titik terlalu jauh/dekat untuk L2 + L3).`));
      return;
    }
    const inLim = J.map((v, i) => v >= S.lower[i] - 1e-6 && v <= S.upper[i] + 1e-6);
    out.appendChild(h('div', { class: 'bk-servo' },
      J.map((v, i) => h('span', { class: `bk-j ${inLim[i] ? 'ok' : 'bad'}` }, h('small', {}, `J${i + 1}`), `${fmt(v, 1)}°`))));
    const back = bookFk(r.t1, r.t2, r.t3, r.t4);
    out.appendChild(h('div', { class: 'uji-line' }, h('span', { class: 'k' }, 'FK buku'),
      `${xyz(back)} · selisih ${fmt(dist(back, [p.x, p.y, Z]), 2)} mm`));

    const allIn = inLim.every(Boolean);
    let modelOk = false;
    if (allIn) {
      const f = ctx.fk([...J, S.target ? S.target[4] : 0]);
      if (f) {
        const m = toStiker(f.tcp_mm);
        const floor = ctx.belowFloor(f);
        modelOk = !floor;
        out.appendChild(h('div', { class: `uji-line ${floor ? 'warn' : ''}` }, h('span', { class: 'k' }, 'Model nyata'),
          `${xyz(m)} · beda dari target ${fmt(dist(m, [p.x, p.y, Z]), 1)} mm${floor ? ' · MENABRAK MEJA' : ''}`));
      }
    } else {
      out.appendChild(h('p', { class: 'bk-msg bad' },
        `Sudut servo di luar batas 0–180°: ${J.map((v, i) => (inLim[i] ? null : `J${i + 1} = ${fmt(v, 1)}°`)).filter(Boolean).join(', ')}. Robot tidak bisa ke titik ini dengan rumus buku.`));
    }
    const can = allIn && modelOk && !S.runBusy;
    out.appendChild(h('div', { class: 'card-actions' },
      h('button', {
        type: 'button', class: 'btn btn-sm', disabled: !can || S.mode === 'live',
        title: 'Tampilkan sudut rumus buku sebagai target (bayangan biru)', onclick: () => ctx.setTarget(J),
      }, icon('eye'), 'Pratinjau'),
      h('button', {
        type: 'button', class: 'btn btn-sm btn-primary', disabled: !can,
        title: can ? 'Gerakkan robot dengan sudut hasil rumus buku' : 'Tidak bisa: sudut di luar batas atau menabrak meja',
        onclick: () => ctx.moveTo([...J, S.target ? S.target[4] : 0], `Buku ${p.name}`),
      }, icon('play'), 'Gerak (rumus buku)')));
  }

  const bkFields = [['bk-d1', 'd1'], ['bk-off', 'off'], ['bk-l2', 'l2'], ['bk-l3', 'l3'], ['bk-l4', 'l4']];
  const fillBkFields = () => bkFields.forEach(([id, key]) => { $(`#${id}`).value = bk[key]; });
  fillBkFields();
  $('#bk-phi').value = bkCfg.phi;
  $('#bk-var').value = bkCfg.variant;
  $('#bk-branch').value = bkCfg.branch;
  const onBk = () => {
    bkCfg.point = $('#bk-point').value;
    bkCfg.phi = parseNum($('#bk-phi').value) ?? 0;
    bkCfg.variant = $('#bk-var').value;
    bkCfg.branch = $('#bk-branch').value;
    for (const [id, key] of bkFields) bk[key] = parseNum($(`#${id}`).value) ?? BUKU[key];
    store.set('uji.bukuCfg', bkCfg);
    store.set('uji.buku', bk);
    renderBook();
  };
  for (const id of ['bk-point', 'bk-phi', 'bk-var', 'bk-branch', ...bkFields.map((f) => f[0])]) {
    $(`#${id}`).addEventListener('change', onBk);
  }
  $('#bk-reset').addEventListener('click', () => {
    Object.assign(bk, BUKU);
    fillBkFields();
    onBk();
  });
  ctx.on('target', () => { if (S.tabs.right === 'uji') renderBook(); });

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
