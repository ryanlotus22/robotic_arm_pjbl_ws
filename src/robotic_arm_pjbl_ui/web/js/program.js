// Panel kanan: posisi tersimpan, editor sequence + jalankan/simulasi, dan pembuat pick and place.

import {
  $, $$, clamp, dialog, download, fmt, h, icon, parseNum, store, toast,
} from './ui.js';

const SIM_COLOR = [0.65, 0.55, 0.98];
const PICK_COLOR = [0.2, 0.83, 0.6];
const PLACE_COLOR = [0.98, 0.57, 0.24];
const RUN_TEXT = {
  running: 'Berjalan', paused: 'Dijeda', step_wait: 'Menunggu tombol Lanjut',
  done: 'Selesai', stopped: 'Dihentikan', error: 'Gagal',
};
const KIND_ICON = { move: 'move', gripper: 'grip', wait: 'clock' };
const EXPORT_FORMAT = 'robotic_arm_pjbl_sequence';

const r3 = (v) => Math.round(v * 1000) / 1000;
const jointsText = (q) => `J ${q.slice(0, 4).map((v) => fmt(v, 0)).join(' · ')} · G ${fmt(q[4], 0)}`;
const xyzText = (p) => `(${p.map((v) => fmt(v, 0)).join(', ')}) mm`;

function nextName(prefix, items) {
  let n = 0;
  const re = new RegExp(`^${prefix.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}(\\d+)$`);
  for (const it of items) {
    const m = re.exec(it.name || '');
    if (m) n = Math.max(n, Number(m[1]));
  }
  return `${prefix}${n + 1}`;
}

export function initProgram(ctx) {
  const { S, api } = ctx;
  S.seqId = store.get('seqId', null);
  let selectedStep = -1;
  let editorOpen = false;
  let sim = null;
  let lastRunKey = '';
  const confirmedReal = new Set();

  const currentSeq = () => S.sequences.find((s) => s.id === S.seqId) || null;

  // =========================================================== POSISI
  async function loadPositions() {
    try {
      const { positions } = await api.get('/api/positions');
      S.positions = positions;
    } catch (error) {
      toast(error.message, 'error');
      return;
    }
    renderPositions();
    renderPosOptions();
  }

  function renderPositions() {
    const list = $('#pos-list');
    list.replaceChildren();
    $('#pos-name').placeholder = nextName('P', S.positions);
    if (!S.positions.length) {
      list.appendChild(h('div', { class: 'empty' }, 'Belum ada posisi tersimpan. Atur lengan (atau targetnya) lalu tekan Simpan.'));
      return;
    }
    for (const p of S.positions) {
      const f = ctx.fk(p.joints_deg);
      list.appendChild(h('div', { class: 'card' },
        h('div', { class: 'card-head' },
          h('strong', { title: p.name }, p.name),
          h('div', { class: 'icon-btns' },
            h('button', { type: 'button', title: 'Ganti nama', onclick: () => renamePosition(p) }, icon('edit')),
            h('button', { type: 'button', title: 'Timpa dengan pose target sekarang', onclick: () => overwritePosition(p) }, icon('save')),
            h('button', { type: 'button', class: 'danger', title: 'Hapus posisi', onclick: () => deletePosition(p) }, icon('trash')))),
        h('div', { class: 'card-meta' }, jointsText(p.joints_deg), h('br'),
          f ? h('span', { class: 'xyz' }, `TCP ${xyzText(f.tcp_mm)}`) : null),
        h('div', { class: 'card-actions' },
          h('button', {
            type: 'button', class: 'btn btn-sm', disabled: S.mode === 'live' || S.runBusy,
            title: S.mode === 'live' ? 'Hanya di mode Pratinjau' : 'Tampilkan sebagai target (robot belum bergerak)',
            onclick: () => ctx.setTarget(p.joints_deg),
          }, icon('eye'), 'Pratinjau'),
          h('button', {
            type: 'button', class: 'btn btn-sm', disabled: S.runBusy, title: 'Gerakkan robot ke posisi ini sekarang',
            onclick: () => ctx.moveTo(p.joints_deg, p.name),
          }, icon('play'), 'Gerak'),
          h('button', {
            type: 'button', class: 'btn btn-sm', title: 'Tambahkan sebagai langkah di sequence terpilih',
            onclick: () => addStep({ type: 'move', label: p.name, joints_deg: p.joints_deg.slice(), duration_s: null }),
          }, icon('plus'), 'Sequence'))));
    }
  }

  function updateSaveHint() {
    const text = S.dirty ? 'Yang disimpan: pose TARGET (bayangan biru).'
      : S.actual ? 'Yang disimpan: posisi robot sekarang.'
        : 'Robot belum terhubung: yang disimpan pose model di layar.';
    const el = $('#pos-save-hint');
    if (el.textContent !== text) el.textContent = text;
  }

  async function savePosition() {
    const name = $('#pos-name').value.trim() || nextName('P', S.positions);
    try {
      const { position } = await api.post('/api/positions', { name, joints_deg: S.target.map(r3) });
      S.positions.push(position);
      $('#pos-name').value = '';
      renderPositions();
      renderPosOptions();
      toast(`Posisi "${position.name}" disimpan`, 'success');
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  async function renamePosition(p) {
    const name = await dialog({ title: 'Ganti nama posisi', input: p.name, label: 'Nama baru', okText: 'Simpan' });
    if (name === null) return;
    try {
      await api.put(`/api/positions/${p.id}`, { name });
      await loadPositions();
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  async function overwritePosition(p) {
    const ok = await dialog({
      title: `Timpa posisi "${p.name}"?`,
      message: `Sudut lama: ${jointsText(p.joints_deg)}\nSudut baru: ${jointsText(S.target)}`,
      okText: 'Timpa', tone: 'warn',
    });
    if (!ok) return;
    try {
      await api.put(`/api/positions/${p.id}`, { joints_deg: S.target.map(r3) });
      await loadPositions();
      toast(`Posisi "${p.name}" diperbarui`, 'success');
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  async function deletePosition(p) {
    const ok = await dialog({
      title: `Hapus posisi "${p.name}"?`,
      message: 'Langkah sequence yang sudah memakai posisi ini tidak ikut berubah.',
      okText: 'Hapus', tone: 'danger',
    });
    if (!ok) return;
    try {
      await api.del(`/api/positions/${p.id}`);
      await loadPositions();
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  function renderPosOptions() {
    const sel = $('#seq-add-pos');
    sel.replaceChildren(h('option', { value: '' }, '+ Posisi tersimpan…'),
      ...S.positions.map((p) => h('option', { value: p.id }, p.name)));
    renderPpHome();
  }

  // ========================================================= SEQUENCE
  async function loadSequences() {
    const before = currentSeq();
    try {
      const { sequences } = await api.get('/api/sequences');
      S.sequences = sequences;
    } catch (error) {
      toast(error.message, 'error');
      return;
    }
    const now = currentSeq();
    if (!now) {
      selectSeq(S.sequences.length ? S.sequences[0].id : null);
    } else if (before && JSON.stringify(before) === JSON.stringify(now)) {
      renderSeqSelect();  // sequence yang sedang diedit tidak berubah: editor tidak digambar ulang
    } else {
      refreshSeqView();
    }
  }

  function replaceSeq(seq) {
    const i = S.sequences.findIndex((s) => s.id === seq.id);
    if (i >= 0) S.sequences[i] = seq;
    else S.sequences.push(seq);
  }

  function selectSeq(id) {
    S.seqId = id;
    store.set('seqId', id);
    selectedStep = -1;
    editorOpen = false;
    stopSim();
    refreshSeqView();
  }

  function refreshSeqView() {
    renderSeqSelect();
    renderSteps();
    syncRunOptions();
    updateSeqLayer();
    updatePreviewPose();
  }

  function renderSeqSelect() {
    const sel = $('#seq-select');
    if (!S.sequences.length) {
      sel.replaceChildren(h('option', { value: '' }, 'Belum ada sequence'));
      sel.disabled = true;
      return;
    }
    sel.disabled = false;
    sel.replaceChildren(...S.sequences.map((s) => h('option', { value: s.id },
      `${s.name} · ${s.steps.length} langkah`)));
    sel.value = S.seqId || '';
  }

  async function saveSeq(seq) {
    try {
      const { sequence } = await api.put(`/api/sequences/${seq.id}`, {
        name: seq.name, loops: seq.loops, steps: seq.steps,
      });
      replaceSeq(sequence);
      refreshSeqView();
      return true;
    } catch (error) {
      toast(error.message, 'error');
      await loadSequences();
      return false;
    }
  }

  async function createSeq(data, select = true) {
    try {
      const { sequence } = await api.post('/api/sequences', data);
      replaceSeq(sequence);
      if (select) selectSeq(sequence.id);
      return sequence;
    } catch (error) {
      toast(error.message, 'error');
      return null;
    }
  }

  async function newSequence() {
    const name = await dialog({
      title: 'Sequence baru', input: nextName('Sequence ', S.sequences), label: 'Nama sequence', okText: 'Buat',
    });
    if (name === null) return;
    const seq = await createSeq({ name, loops: 1, steps: [] });
    if (seq) toast(`Sequence "${seq.name}" dibuat. Tambahkan langkah dengan tombol di bawah.`, 'success');
  }

  function stepSubtitle(st) {
    if (st.type === 'move') return jointsText(st.joints_deg);
    if (st.type === 'gripper') {
      const open = Math.abs(st.value_deg - S.settings.gripper_open_deg) <= Math.abs(st.value_deg - S.settings.gripper_close_deg);
      return `gripper ${fmt(st.value_deg, 0)}° (${open ? 'buka' : 'tutup'})`;
    }
    return `diam ${fmt(st.duration_s)} s`;
  }

  function stepDuration(st) {
    if (st.type === 'move' && !st.duration_s) return 'auto';
    return `${fmt(st.duration_s)} s`;
  }

  function renderSteps() {
    const box = $('#seq-steps');
    box.replaceChildren();
    const seq = currentSeq();
    if (!seq) {
      box.appendChild(h('div', { class: 'empty' }, 'Belum ada sequence. Tekan + untuk membuat, atau buat otomatis dari tab Pick & Place.'));
      updateRunButtons();
      return;
    }
    if (!seq.steps.length) {
      box.appendChild(h('div', { class: 'empty' }, 'Sequence kosong. Tambahkan langkah dengan tombol di bawah.'));
    }
    seq.steps.forEach((st, i) => {
      const row = h('div', {
        class: 'step', dataset: { i: String(i) }, tabindex: '0',
        title: 'Klik untuk mengedit langkah',
        onclick: (e) => {
          if (!e.target.closest('.icon-btns')) selectStep(i);
        },
        onkeydown: (e) => {
          if (e.key === 'Enter' && e.target === row) {
            e.preventDefault();
            e.stopPropagation();
            selectStep(i);
          }
        },
      },
      h('span', { class: 'idx' }, String(i + 1)),
      h('span', { class: `kind ${st.type}` }, icon(KIND_ICON[st.type])),
      h('span', { class: 'title' }, h('strong', {}, st.label), h('small', {}, stepSubtitle(st))),
      h('span', { class: 'dur' }, stepDuration(st)),
      h('span', { class: 'icon-btns' },
        h('button', { type: 'button', title: 'Naikkan', disabled: i === 0 || S.runBusy, onclick: () => moveStep(i, -1) }, icon('up')),
        h('button', { type: 'button', title: 'Turunkan', disabled: i === seq.steps.length - 1 || S.runBusy, onclick: () => moveStep(i, 1) }, icon('down')),
        h('button', { type: 'button', class: 'danger', title: 'Hapus langkah', disabled: S.runBusy, onclick: () => deleteStep(i) }, icon('trash'))));
      box.appendChild(row);
      if (i === selectedStep && editorOpen) box.appendChild(buildEditor(seq, i));
    });
    highlightSteps();
    updateRunButtons();
    updatePreviewPose();
  }

  function highlightSteps() {
    const seq = currentSeq();
    const running = S.runBusy && seq && S.run.sequence_id === seq.id ? S.run.step : -1;
    const simStep = sim && seq && sim.seqId === seq.id ? sim.idx : -1;
    for (const row of $$('#seq-steps .step')) {
      const i = Number(row.dataset.i);
      row.classList.toggle('selected', i === selectedStep);
      row.classList.toggle('current', i === running);
      row.classList.toggle('simcur', i === simStep);
    }
  }

  function selectStep(i) {
    if (selectedStep === i) editorOpen = !editorOpen;
    else {
      selectedStep = i;
      editorOpen = true;
    }
    renderSteps();
    updatePreviewPose();
    const row = $(`#seq-steps .step[data-i="${i}"]`);
    if (row) row.scrollIntoView({ block: 'nearest' });
  }

  async function moveStep(i, dir) {
    const seq = currentSeq();
    const j = i + dir;
    if (!seq || j < 0 || j >= seq.steps.length) return;
    const steps = seq.steps.slice();
    [steps[i], steps[j]] = [steps[j], steps[i]];
    if (selectedStep === i) selectedStep = j;
    else if (selectedStep === j) selectedStep = i;
    await saveSeq({ ...seq, steps });
  }

  async function deleteStep(i) {
    const seq = currentSeq();
    if (!seq) return;
    const steps = seq.steps.slice();
    const [removed] = steps.splice(i, 1);
    if (selectedStep === i) {
      selectedStep = -1;
      editorOpen = false;
    } else if (selectedStep > i) {
      selectedStep -= 1;
    }
    if (await saveSeq({ ...seq, steps })) toast(`Langkah "${removed.label}" dihapus`);
  }

  async function addStep(step) {
    let seq = currentSeq();
    if (!seq) {
      seq = await createSeq({ name: nextName('Sequence ', S.sequences), loops: 1, steps: [] });
      if (!seq) return;
    }
    const steps = seq.steps.slice();
    const at = selectedStep >= 0 && selectedStep < steps.length ? selectedStep + 1 : steps.length;
    steps.splice(at, 0, step);
    selectedStep = at;
    editorOpen = false;
    if (await saveSeq({ ...seq, steps })) {
      if (S.tabs.right !== 'sequence') toast(`Ditambahkan ke "${seq.name}" sebagai langkah ${at + 1}`, 'success');
      const row = $(`#seq-steps .step[data-i="${at}"]`);
      if (row) row.scrollIntoView({ block: 'nearest' });
    }
  }

  function moveLabel(seq) {
    const n = seq ? seq.steps.filter((s) => s.type === 'move').length : 0;
    return `Titik ${n + 1}`;
  }

  function addFrom(kind) {
    const seq = currentSeq();
    if (kind === 'robot') {
      if (!S.actual) {
        toast('Robot belum terhubung: pakai tombol Target', 'warn');
        return;
      }
      addStep({ type: 'move', label: moveLabel(seq), joints_deg: S.actual.map(r3), duration_s: null });
    } else if (kind === 'target') {
      addStep({ type: 'move', label: moveLabel(seq), joints_deg: S.target.map(r3), duration_s: null });
    } else if (kind === 'open') {
      addStep({ type: 'gripper', label: 'Buka gripper', value_deg: S.settings.gripper_open_deg, duration_s: 1.0 });
    } else if (kind === 'close') {
      addStep({ type: 'gripper', label: 'Tutup gripper', value_deg: S.settings.gripper_close_deg, duration_s: 1.0 });
    } else if (kind === 'wait') {
      addStep({ type: 'wait', label: 'Tunggu', duration_s: 1.0 });
    }
  }

  // ------------------------------------------------------- editor langkah
  function buildEditor(seq, i) {
    const st = seq.steps[i];
    const label = h('input', { type: 'text', maxlength: '60', value: st.label, 'aria-label': 'Nama langkah' });
    const dur = h('input', {
      type: 'number', min: '0.1', max: '600', step: '0.1', value: st.duration_s ?? '',
      placeholder: st.type === 'move' ? 'auto' : '1.0', 'aria-label': 'Durasi (detik)',
    });
    const parts = [h('label', { class: 'block' }, h('span', { class: 'label' }, 'Nama langkah'), label)];
    let joints = null;
    let grip = null;
    if (st.type === 'move') {
      joints = S.joints.map((j, k) => h('input', {
        type: 'number', step: '0.5', min: String(j.lower_deg), max: String(j.upper_deg),
        value: fmt(st.joints_deg[k]), 'aria-label': `${j.code} ${j.label}`,
      }));
      const fill = (values) => joints.forEach((el, k) => { el.value = fmt(values[k]); });
      parts.push(h('span', { class: 'label' }, 'Sudut joint (°)'));
      parts.push(h('div', { class: 'joints5' }, S.joints.map((j, k) => h('label', {}, j.code, joints[k]))));
      parts.push(h('div', { class: 'btn-row' },
        h('button', { type: 'button', class: 'btn btn-sm', onclick: () => fill(S.target) }, icon('layers'), 'Isi dari target'),
        h('button', { type: 'button', class: 'btn btn-sm', disabled: !S.actual, onclick: () => fill(S.actual) }, icon('move'), 'Isi dari robot'),
        h('button', {
          type: 'button', class: 'btn btn-sm', disabled: S.runBusy,
          title: S.mode === 'live' ? 'Gerakkan robot ke langkah ini' : 'Jadikan target (pratinjau)',
          onclick: () => ctx.setTarget(joints.map((el) => parseNum(el.value)), { send: 'move' }),
        }, icon('eye'), S.mode === 'live' ? 'Gerak ke sini' : 'Jadikan target')));
    } else if (st.type === 'gripper') {
      const last = S.joints.length - 1;
      grip = h('input', {
        type: 'number', step: '1', min: String(S.lower[last]), max: String(S.upper[last]),
        value: fmt(st.value_deg), 'aria-label': 'Sudut gripper',
      });
      parts.push(h('div', { class: 'form-grid' },
        h('label', {}, h('span', { class: 'label' }, 'Sudut gripper'), h('span', { class: 'with-unit' }, grip, h('em', {}, '°'))),
        h('div', { class: 'btn-row', style: 'align-items:flex-end' },
          h('button', { type: 'button', class: 'btn btn-sm', onclick: () => { grip.value = fmt(S.settings.gripper_open_deg); } }, 'Buka'),
          h('button', { type: 'button', class: 'btn btn-sm', onclick: () => { grip.value = fmt(S.settings.gripper_close_deg); } }, 'Tutup'))));
    }
    parts.push(h('label', { class: 'block' },
      h('span', { class: 'label' }, st.type === 'move' ? 'Durasi (detik, kosong = otomatis dari batas kecepatan)' : 'Durasi (detik)'),
      dur));

    const apply = async () => {
      const out = { type: st.type, label: label.value.trim() || st.label };
      const d = parseNum(dur.value);
      if (st.type === 'move') {
        const q = joints.map((el) => parseNum(el.value));
        if (q.some((v) => v === null)) {
          toast('Semua sudut joint harus diisi', 'warn');
          return;
        }
        out.joints_deg = q.map((v, k) => r3(clamp(v, S.lower[k], S.upper[k])));
        out.duration_s = d === null ? null : clamp(d, 0.1, 600);
        const f = ctx.fk(out.joints_deg);
        if (ctx.belowFloor(f)) toast(`Peringatan: langkah ini membuat lengan turun ke z = ${fmt(f.lowest_mm, 0)} mm (di bawah batas Z)`, 'warn');
      } else if (st.type === 'gripper') {
        const g = parseNum(grip.value);
        if (g === null) {
          toast('Sudut gripper harus diisi', 'warn');
          return;
        }
        out.value_deg = r3(clamp(g, S.lower[S.lower.length - 1], S.upper[S.upper.length - 1]));
        out.duration_s = clamp(d ?? 1.0, 0.1, 600);
      } else {
        out.duration_s = clamp(d ?? 1.0, 0.1, 600);
      }
      const steps = seq.steps.slice();
      steps[i] = out;
      editorOpen = false;
      if (await saveSeq({ ...seq, steps })) toast('Langkah disimpan', 'success');
    };
    for (const el of [label, dur, ...(joints || []), ...(grip ? [grip] : [])]) {
      el.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') {
          e.preventDefault();
          e.stopPropagation();
          apply();
        }
      });
    }
    parts.push(h('div', { class: 'btn-row' },
      h('button', { type: 'button', class: 'btn btn-sm btn-primary', onclick: apply }, icon('check'), 'Simpan langkah'),
      h('button', {
        type: 'button', class: 'btn btn-sm', disabled: S.runBusy, title: 'Jalankan sequence mulai dari langkah ini',
        onclick: () => runStart(i),
      }, icon('play'), 'Jalankan dari sini'),
      h('button', {
        type: 'button', class: 'btn btn-sm btn-ghost', onclick: () => {
          editorOpen = false;
          renderSteps();
        },
      }, 'Tutup')));
    return h('div', { class: 'step-editor' }, parts);
  }

  // ------------------------------------------------------ menu sequence
  function toggleMenu(show) {
    const menu = $('#seq-menu');
    const open = show ?? menu.hidden;
    menu.hidden = !open;
    $('#seq-menu-btn').setAttribute('aria-expanded', String(open));
  }

  async function menuAction(act) {
    toggleMenu(false);
    const seq = currentSeq();
    if (act === 'import') {
      $('#seq-import-file').click();
      return;
    }
    if (!seq) {
      toast('Belum ada sequence yang dipilih', 'warn');
      return;
    }
    if (act === 'rename') {
      const name = await dialog({ title: 'Ganti nama sequence', input: seq.name, label: 'Nama baru', okText: 'Simpan' });
      if (name !== null) await saveSeq({ ...seq, name });
    } else if (act === 'duplicate') {
      const copy = await createSeq({ name: `${seq.name} (salinan)`, loops: seq.loops, steps: seq.steps });
      if (copy) toast(`Disalin sebagai "${copy.name}"`, 'success');
    } else if (act === 'export') {
      const data = { format: EXPORT_FORMAT, version: 1, sequence: { name: seq.name, loops: seq.loops, steps: seq.steps } };
      const file = `${seq.name.replace(/[^\w-]+/g, '_').replace(/^_+|_+$/g, '') || 'sequence'}.json`;
      download(file, JSON.stringify(data, null, 2));
    } else if (act === 'delete') {
      const ok = await dialog({
        title: `Hapus sequence "${seq.name}"?`,
        message: `${seq.steps.length} langkah akan dihapus dan tidak bisa dikembalikan (kecuali sudah diekspor).`,
        okText: 'Hapus', tone: 'danger',
      });
      if (!ok) return;
      try {
        await api.del(`/api/sequences/${seq.id}`);
        S.sequences = S.sequences.filter((s) => s.id !== seq.id);
        selectSeq(S.sequences.length ? S.sequences[0].id : null);
        toast(`Sequence "${seq.name}" dihapus`);
      } catch (error) {
        toast(error.message, 'error');
      }
    }
  }

  async function importFile(file) {
    let data;
    try {
      data = JSON.parse(await file.text());
    } catch {
      toast('File bukan JSON yang valid', 'error');
      return;
    }
    let list = [];
    if (Array.isArray(data)) list = data;
    else if (data && Array.isArray(data.sequences)) list = data.sequences;
    else if (data && data.sequence) list = [data.sequence];
    else if (data && Array.isArray(data.steps)) list = [data];
    if (!list.length) {
      toast('Tidak ada sequence di file ini', 'error');
      return;
    }
    let last = null;
    for (const item of list) {
      const seq = await createSeq({ name: item.name || file.name.replace(/\.json$/i, ''), loops: item.loops ?? 1, steps: item.steps || [] }, false);
      if (!seq) return;
      last = seq;
    }
    selectSeq(last.id);
    toast(`${list.length} sequence diimpor`, 'success');
  }

  // ---------------------------------------------------------- jalankan
  const speedPct = () => clamp(parseNum($('#run-speed').value) ?? 100, 5, 100);

  function syncRunOptions() {
    const seq = currentSeq();
    const loops = seq ? seq.loops : 1;
    $('#run-forever').checked = loops === 0;
    $('#run-loops').value = String(loops === 0 ? Math.max(1, Number($('#run-loops').value) || 1) : loops);
    $('#run-loops').disabled = loops === 0 || S.runBusy;
  }

  async function saveLoops() {
    const seq = currentSeq();
    if (!seq) return;
    const forever = $('#run-forever').checked;
    const n = clamp(Math.round(parseNum($('#run-loops').value) ?? 1), 1, 10000);
    const loops = forever ? 0 : n;
    if (loops !== seq.loops) await saveSeq({ ...seq, loops });
    else syncRunOptions();
  }

  async function runStart(startStep = 0) {
    const seq = currentSeq();
    if (!seq) return;
    if (!seq.steps.length) {
      toast('Sequence masih kosong', 'warn');
      return;
    }
    const hw = S.robot && S.robot.alive ? S.robot.hardware : null;
    if (hw && hw.mode === 'esp32' && !confirmedReal.has(seq.id)) {
      const ok = await dialog({
        title: 'Jalankan di robot asli?',
        message: `Sequence "${seq.name}" akan menggerakkan robot fisik${startStep ? ` mulai langkah ${startStep + 1}` : ''}.\n`
          + 'Pastikan area kerja kosong dan tangan siap di tombol STOP (Spasi).\n'
          + 'Tips: cek dulu dengan "Simulasikan di digital twin".',
        okText: 'Jalankan', tone: 'warn',
      });
      if (!ok) return;
      confirmedReal.add(seq.id);
    }
    stopSim();
    try {
      await api.post('/api/run/start', {
        sequence_id: seq.id, loops: seq.loops, speed_pct: speedPct(),
        step_mode: $('#run-step').checked, start_step: startStep,
      });
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  const runPost = (action) => api.post(`/api/run/${action}`).catch((error) => toast(error.message, 'error'));

  function setBtn(btn, iconName, text) {
    const key = `${iconName}|${text}`;
    if (btn.dataset.key === key) return;
    btn.dataset.key = key;
    btn.replaceChildren(icon(iconName), text);
  }

  function updateRunButtons() {
    const seq = currentSeq();
    const run = S.run || { state: 'idle' };
    const busy = S.runBusy;
    $('#run-start').disabled = busy || !seq || !seq.steps.length;
    const pause = $('#run-pause');
    if (run.state === 'paused') {
      setBtn(pause, 'play', 'Lanjutkan');
      pause.disabled = false;
    } else {
      setBtn(pause, 'pause', 'Jeda');
      pause.disabled = run.state !== 'running';
    }
    $('#run-next').disabled = run.state !== 'step_wait';
    $('#run-stop').disabled = !busy;
    const simBtn = $('#run-sim');
    simBtn.disabled = busy || !seq || !seq.steps.length;
    simBtn.classList.toggle('active', !!sim);
    setBtn(simBtn, sim ? 'square' : 'eye', sim ? 'Hentikan simulasi' : 'Simulasikan di digital twin');
    for (const el of $$('.add-steps button, .add-steps select')) el.disabled = busy;
    $('#run-loops').disabled = busy || $('#run-forever').checked;
    $('#run-forever').disabled = busy;
  }

  function renderRunStatus() {
    const run = S.run || { state: 'idle' };
    const box = $('#run-status');
    if (!run.state || run.state === 'idle') {
      if (box.dataset.key !== 'idle') {
        box.dataset.key = 'idle';
        box.replaceChildren(h('span', {}, 'Siap. Cek gerakan dengan simulasi sebelum menjalankan robot.'));
      }
      return;
    }
    const busy = S.runBusy;
    const key = `${run.state}|${run.sequence_id}|${run.step}|${run.loop}|${run.message}`;
    if (box.dataset.key !== key) {
      box.dataset.key = key;
      const seq = S.sequences.find((s) => s.id === run.sequence_id);
      const step = seq && seq.steps[run.step];
      const parts = [h('b', {}, RUN_TEXT[run.state] || run.state), ` · ${run.name}`];
      if (busy) {
        parts.push(` · langkah ${run.step + 1}/${run.steps}${step ? ` (${step.label})` : ''}`);
        parts.push(` · ulang ${run.loop + 1}/${run.loops || '∞'} · ${fmt(run.speed_pct, 0)}%`);
        parts.push(h('div', { class: 'progress' }, h('i')));
      } else if (run.message && run.message !== RUN_TEXT[run.state]) {
        parts.push(` — ${run.message}`);
      }
      box.replaceChildren(...parts);
    }
    const fill = box.querySelector('.progress > i');
    const progress = run.state !== 'step_wait' && run.step_duration > 0 ? run.step_elapsed / run.step_duration : 0;
    if (fill) fill.style.width = `${clamp(progress, 0, 1) * 100}%`;
  }

  // --------------------------------------------------------- simulasi
  function poseAfter(seq, index, start) {
    let pose = start.slice();
    for (let k = 0; k <= index && k < seq.steps.length; k++) {
      const st = seq.steps[k];
      if (st.type === 'move') pose = st.joints_deg.slice();
      else if (st.type === 'gripper') pose[pose.length - 1] = st.value_deg;
    }
    return pose;
  }

  function startPose() {
    return (S.actual || S.target).slice();
  }

  // Bayangan ungu pose langkah: hanya saat editor langkah terbuka dan robot tidak menjalankan sequence
  function updatePreviewPose() {
    if (sim) return;
    const seq = currentSeq();
    if (S.tabs.right !== 'sequence' || !seq || !editorOpen || S.runBusy || selectedStep < 0
      || selectedStep >= seq.steps.length || !S.target) {
      ctx.setSimPose(null);
      return;
    }
    ctx.setSimPose(poseAfter(seq, selectedStep, startPose()));
  }

  function startSim() {
    const seq = currentSeq();
    if (!seq || !seq.steps.length) return;
    if (S.runBusy) {
      toast('Sequence sedang berjalan di robot', 'warn');
      return;
    }
    const factor = speedPct() / 100;
    let pose = startPose();
    const segs = seq.steps.map((st, i) => {
      const from = pose.slice();
      let to = from.slice();
      if (st.type === 'move') to = st.joints_deg.slice();
      else if (st.type === 'gripper') to[to.length - 1] = st.value_deg;
      const dur = st.type === 'wait' ? st.duration_s : ctx.planDuration(from, to, st.duration_s, factor);
      pose = to;
      return { i, from, to, dur, label: st.label };
    });
    const total = segs.reduce((a, s) => a + s.dur, 0);
    sim = { seqId: seq.id, name: seq.name, segs, total, t0: performance.now(), raf: 0, idx: -1 };
    const tick = (now) => {
      if (!sim) return;
      const elapsed = (now - sim.t0) / 1000;
      let t = elapsed;
      let k = 0;
      while (k < segs.length && t > segs[k].dur) {
        t -= segs[k].dur;
        k += 1;
      }
      if (k >= segs.length) {
        stopSim();
        toast(`Simulasi "${seq.name}" selesai (${fmt(total)} s di kecepatan ${fmt(factor * 100, 0)}%)`, 'success');
        return;
      }
      const sg = segs[k];
      const u = sg.dur > 0 ? clamp(t / sg.dur, 0, 1) : 1;
      const s = u * u * (3 - 2 * u);
      ctx.setSimPose(sg.from.map((v, j) => v + (sg.to[j] - v) * s));
      if (k !== sim.idx) {
        sim.idx = k;
        highlightSteps();
      }
      ctx.setSimStatus({ name: sim.name, step: k, steps: segs.length, label: sg.label, progress: elapsed / total });
      sim.raf = requestAnimationFrame(tick);
    };
    sim.raf = requestAnimationFrame(tick);
    updateRunButtons();
  }

  function stopSim() {
    if (!sim) return;
    cancelAnimationFrame(sim.raf);
    sim = null;
    ctx.setSimStatus(null);
    ctx.setSimPose(null);
    highlightSteps();
    updateRunButtons();
    updatePreviewPose();
  }

  function updateSeqLayer() {
    const seq = currentSeq();
    if (S.tabs.right !== 'sequence' || !seq) {
      ctx.setLayer('seq', null);
      return;
    }
    const points = [];
    const markers = [];
    seq.steps.forEach((st, i) => {
      if (st.type !== 'move') return;
      const f = ctx.fk(st.joints_deg);
      if (!f) return;
      const p = f.tcp_mm.map((v) => v / 1000);
      points.push(p);
      markers.push({ pos: p, color: SIM_COLOR, css: '#c4b5fd', radius: 0.0042, label: String(i + 1) });
    });
    ctx.setLayer('seq', { markers, paths: points.length > 1 ? [{ points, color: SIM_COLOR, alpha: 0.7 }] : [] });
  }

  // ===================================================== PICK & PLACE
  const PP_DEFAULT = { pick: [-180, 100, 20], place: [-180, -100, 20] };
  const pp = store.get('pp', PP_DEFAULT);

  function ppPoint(kind) {
    const v = $$(`[data-pp="${kind}"]`).sort((a, b) => a.dataset.i - b.dataset.i).map((el) => parseNum(el.value));
    return v.some((x) => x === null) ? null : v;
  }

  function setPpPoint(kind, values) {
    for (const el of $$(`[data-pp="${kind}"]`)) el.value = fmt(values[Number(el.dataset.i)], 0);
    savePp();
  }

  function savePp() {
    store.set('pp', { pick: ppPoint('pick') || PP_DEFAULT.pick, place: ppPoint('place') || PP_DEFAULT.place });
    updatePpLayer();
  }

  function renderPpHome() {
    const sel = $('#pp-home');
    const previous = sel.value || store.get('ppHome', 'preset:awal');
    const presets = (S.info && S.info.presets) || [];
    sel.replaceChildren(...[
      h('optgroup', { label: 'Pose bawaan' }, presets.map((p) => h('option', { value: `preset:${p.id}` }, p.name))),
      S.positions.length ? h('optgroup', { label: 'Posisi tersimpan' }, S.positions.map((p) => h('option', { value: `pos:${p.id}` }, p.name))) : null,
    ].filter(Boolean));
    sel.value = previous;
    if (!sel.value && sel.options.length) sel.selectedIndex = 0;
  }

  function homeJoints() {
    if (!$('#pp-home-on').checked) return null;
    const [kind, id] = ($('#pp-home').value || '').split(':');
    if (kind === 'preset') {
      const p = ((S.info && S.info.presets) || []).find((x) => x.id === id);
      return p ? p.joints_deg.slice(0, 4) : null;
    }
    const p = S.positions.find((x) => x.id === id);
    return p ? p.joints_deg.slice(0, 4) : null;
  }

  async function createPickPlace() {
    const pick = ppPoint('pick');
    const place = ppPoint('place');
    if (!pick || !place) {
      toast('Isi X, Y, Z titik ambil dan titik taruh', 'warn');
      return;
    }
    const body = {
      pick_mm: pick, place_mm: place,
      approach_mm: parseNum($('#pp-approach').value) ?? 60,
      pitch_deg: parseNum($('#pp-pitch').value),
      grip_open_deg: parseNum($('#pp-open').value),
      grip_close_deg: parseNum($('#pp-close').value),
      home_deg: homeJoints(),
      name: $('#pp-name').value.trim() || undefined,
    };
    const btn = $('#pp-create');
    btn.disabled = true;
    try {
      const { sequence } = await api.post('/api/pickplace', body);
      replaceSeq(sequence);
      selectSeq(sequence.id);
      ctx.switchTab('right', 'sequence');  // pesan berhasil datang dari log server (toast)
    } catch (error) {
      toast(error.message, 'error');
    } finally {
      btn.disabled = false;
    }
  }

  function updatePpLayer() {
    if (S.tabs.right !== 'pickplace') {
      ctx.setLayer('pp', null);
      return;
    }
    const approach = (parseNum($('#pp-approach').value) ?? 60) / 1000;
    const markers = [];
    for (const [kind, color, css, label] of [['pick', PICK_COLOR, '#34d399', 'Ambil'], ['place', PLACE_COLOR, '#fb923c', 'Taruh']]) {
      const p = ppPoint(kind);
      if (!p) continue;
      const pos = p.map((v) => v / 1000);
      markers.push({ pos, color, css, label, radius: 0.007, to: [pos[0], pos[1], pos[2] + approach] });
    }
    ctx.setLayer('pp', { markers });
  }

  function pickFrom3d(kind) {
    const z = (ppPoint(kind) || PP_DEFAULT[kind])[2];
    ctx.startPick({
      z,
      label: kind === 'pick' ? 'Klik letak benda (titik ambil)' : 'Klik letak tujuan (titik taruh)',
      onPick: (p) => setPpPoint(kind, [p[0], p[1], z]),
    });
  }

  // ============================================================= event
  $('#pos-save').addEventListener('click', savePosition);
  $('#pos-name').addEventListener('keydown', (e) => {
    if (e.key === 'Enter') {
      e.preventDefault();
      e.stopPropagation();
      savePosition();
    }
  });
  $('#seq-select').addEventListener('change', (e) => selectSeq(e.target.value || null));
  $('#seq-new').addEventListener('click', newSequence);
  $('#seq-menu-btn').addEventListener('click', (e) => {
    e.stopPropagation();
    toggleMenu();
  });
  for (const b of $$('#seq-menu [data-act]')) b.addEventListener('click', () => menuAction(b.dataset.act));
  document.addEventListener('click', (e) => {
    if (!e.target.closest('.menu-wrap')) toggleMenu(false);
  });
  $('#seq-import-file').addEventListener('change', (e) => {
    const file = e.target.files && e.target.files[0];
    e.target.value = '';
    if (file) importFile(file);
  });
  for (const b of $$('[data-add]')) b.addEventListener('click', () => addFrom(b.dataset.add));
  $('#seq-add-pos').addEventListener('change', (e) => {
    const p = S.positions.find((x) => x.id === e.target.value);
    e.target.value = '';
    if (p) addStep({ type: 'move', label: p.name, joints_deg: p.joints_deg.slice(), duration_s: null });
  });
  $('#run-loops').addEventListener('change', saveLoops);
  $('#run-forever').addEventListener('change', saveLoops);
  $('#run-speed').value = String(store.get('runSpeed', 100));
  $('#run-speed').addEventListener('change', () => {
    $('#run-speed').value = String(speedPct());
    store.set('runSpeed', speedPct());
  });
  $('#run-start').addEventListener('click', () => runStart(0));
  $('#run-pause').addEventListener('click', () => runPost(S.run.state === 'paused' ? 'resume' : 'pause'));
  $('#run-next').addEventListener('click', () => runPost('next'));
  $('#run-stop').addEventListener('click', () => runPost('stop'));
  $('#run-sim').addEventListener('click', () => (sim ? stopSim() : startSim()));

  for (const kind of ['pick', 'place']) {
    setPpPoint(kind, (pp && pp[kind]) || PP_DEFAULT[kind]);
  }
  for (const el of $$('[data-pp]')) el.addEventListener('input', savePp);
  for (const b of $$('[data-pp-from]')) {
    b.addEventListener('click', () => {
      const f = ctx.fk(S.target);
      if (f) setPpPoint(b.dataset.ppFrom, f.tcp_mm);
    });
  }
  for (const b of $$('[data-pp-pick]')) b.addEventListener('click', () => pickFrom3d(b.dataset.ppPick));
  $('#pp-approach').addEventListener('input', updatePpLayer);
  $('#pp-create').addEventListener('click', createPickPlace);
  $('#pp-home').addEventListener('change', () => store.set('ppHome', $('#pp-home').value));
  $('#pp-home-on').addEventListener('change', () => { $('#pp-home').disabled = !$('#pp-home-on').checked; });

  ctx.on('info', () => {
    renderPpHome();
  });
  ctx.on('settings', (s) => {
    if (parseNum($('#pp-open').value) === null || $('#pp-open').dataset.auto === '1') {
      $('#pp-open').value = fmt(s.gripper_open_deg, 0);
      $('#pp-open').dataset.auto = '1';
    }
    if (parseNum($('#pp-close').value) === null || $('#pp-close').dataset.auto === '1') {
      $('#pp-close').value = fmt(s.gripper_close_deg, 0);
      $('#pp-close').dataset.auto = '1';
    }
  });
  for (const id of ['#pp-open', '#pp-close']) $(id).addEventListener('input', () => { $(id).dataset.auto = '0'; });
  ctx.on('connection', (connected) => {
    if (connected) {
      loadPositions();
      loadSequences();
    }
  });
  ctx.on('data', ({ kind }) => {
    if (kind === 'positions') loadPositions();
    else if (kind === 'sequences') loadSequences();
  });
  ctx.on('target', () => {
    updateSaveHint();
    if (editorOpen && !sim) updatePreviewPose();
  });
  ctx.on('state', () => {
    updateSaveHint();
    const run = S.run || {};
    const key = `${run.state}|${run.step}|${run.sequence_id}`;
    if (key !== lastRunKey) {
      lastRunKey = key;
      highlightSteps();
      updateRunButtons();
    }
    renderRunStatus();
  });
  ctx.on('runbusy', () => {
    if (S.runBusy) editorOpen = false;
    renderSteps();
    renderPositions();
    syncRunOptions();
  });
  ctx.on('mode', () => {
    renderPositions();
    if (editorOpen) renderSteps();
  });
  ctx.on('stop', stopSim);
  ctx.on('sim-stop', stopSim);
  ctx.on('tab', (group) => {
    if (group !== 'right') return;
    updateSeqLayer();
    updatePpLayer();
    updatePreviewPose();
  });

  renderSteps();
  renderRunStatus();
}
