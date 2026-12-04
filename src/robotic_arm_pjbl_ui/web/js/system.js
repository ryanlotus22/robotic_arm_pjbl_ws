// Panel kanan, tab Sistem: nyalakan/matikan robot (mock, Gazebo, ESP32), port USB,
// uji koneksi ESP32, log launch, dan pengaturan panel.

import { $, $$, dialog, fmt, h, parseNum, store, toast } from './ui.js';

const RUNNING = new Set(['starting', 'ready', 'stopping']);

function uptimeText(seconds) {
  if (seconds === null || seconds === undefined) return '';
  const s = Math.floor(seconds);
  if (s < 60) return `${s} dtk`;
  const m = Math.floor(s / 60);
  if (m < 60) return `${m} mnt ${s % 60} dtk`;
  return `${Math.floor(m / 60)} jam ${m % 60} mnt`;
}

function hardwareText(hw) {
  if (!hw) return 'mode tidak diketahui';
  if (hw.mode === 'mock') return 'simulasi mock';
  if (hw.mode === 'gazebo') return 'Gazebo';
  if (hw.mode === 'esp32') return `ESP32${hw.port ? ` di ${hw.port}` : ''}`;
  return hw.plugin || 'hardware lain';
}

export function initSystem(ctx) {
  const { S, api } = ctx;
  let lastLog = null;

  const modeValue = () => {
    const checked = $('input[name="sys-mode"]:checked');
    return checked ? checked.value : 'mock';
  };

  function updatePortRow() {
    const esp = modeValue() === 'esp32';
    $('#sys-port-row').hidden = !esp;
    if (!esp) $('#sys-test-out').hidden = true;
  }

  function portLabel(p) {
    let text = p.port;
    if (!p.access) text += ' · tanpa izin akses';
    if (p.users && p.users.length) text += ` · dipakai ${p.users.join(', ')}`;
    return text;
  }

  async function refreshPorts() {
    const sel = $('#sys-port');
    const previous = sel.value || store.get('port', '');
    try {
      const { ports } = await api.get('/api/system/ports');
      if (!ports.length) {
        sel.replaceChildren(h('option', { value: '' }, 'Tidak ada port USB: colokkan ESP32'));
        return;
      }
      sel.replaceChildren(...ports.map((p) => h('option', { value: p.port }, portLabel(p))));
      sel.value = ports.some((p) => p.port === previous) ? previous : ports[0].port;
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  async function testPort() {
    const port = $('#sys-port').value;
    if (!port) {
      toast('Pilih port USB dulu (colokkan ESP32 lalu tekan tombol cari ulang)', 'warn');
      return;
    }
    const btn = $('#sys-port-test');
    const out = $('#sys-test-out');
    btn.disabled = true;
    out.hidden = false;
    out.className = 'test-out';
    out.textContent = `Menguji ${port} …`;
    try {
      const { connected, lines } = await api.post('/api/system/test_port', { port });
      out.textContent = lines.join('\n');
      out.className = `test-out ${connected ? 'ok' : 'fail'}`;
    } catch (error) {
      out.textContent = error.message;
      out.className = 'test-out fail';
    } finally {
      btn.disabled = false;
    }
  }

  async function startRobot() {
    const mode = modeValue();
    const body = { mode, rviz: $('#sys-rviz').checked };
    if (mode === 'esp32') {
      const port = $('#sys-port').value;
      if (!port) {
        toast('Pilih port USB ESP32 dulu', 'warn');
        return;
      }
      body.port = port;
      const init = (S.info ? S.info.joints : []).map((j) => `${j.code} ${fmt(j.initial_deg, 1)}°`).join(' · ');
      const ok = await dialog({
        title: 'Nyalakan robot asli?',
        message: `Begitu terhubung ke ${port}, robot langsung bergerak ke posisi awal:\n${init}\n`
          + 'Pastikan area di sekitar lengan kosong dan catu daya servo sudah menyala.',
        okText: 'Nyalakan', tone: 'warn',
      });
      if (!ok) return;
      store.set('port', port);
    }
    store.set('sysMode', mode);
    store.set('rviz', body.rviz);
    try {
      await api.post('/api/system/start', body);
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  async function stopRobot() {
    const ok = await dialog({
      title: 'Matikan robot?',
      message: 'Proses ROS 2 (ros2_control dan controller) yang dinyalakan dari panel akan dihentikan.'
        + (S.runBusy ? '\nSequence yang sedang berjalan ikut dihentikan.' : ''),
      okText: 'Matikan', tone: 'danger',
    });
    if (!ok) return;
    try {
      await api.post('/api/system/stop');
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  function renderStatus() {
    const sys = S.system || {};
    const r = S.robot || {};
    const panelRun = RUNNING.has(sys.state);
    const external = !panelRun && r.alive;
    let cls = '';
    let big = 'Robot mati';
    let detail = 'Pilih mode di bawah lalu tekan Nyalakan.';
    if (!S.connected) {
      big = 'Panel terputus';
      detail = 'Menyambung ulang ke server panel…';
    } else if (sys.state === 'starting') {
      cls = 'busy';
      big = `Menyalakan ${sys.label || ''}…`;
      detail = 'Menunggu arm_controller aktif (biasanya 5–20 detik).';
    } else if (sys.state === 'stopping') {
      cls = 'busy';
      big = 'Mematikan robot…';
      detail = '';
    } else if (sys.state === 'ready') {
      cls = r.ready ? 'ok' : 'warn';
      big = `${sys.label} menyala`;
      detail = ['Dinyalakan dari panel', `${uptimeText(sys.uptime_s)}`, sys.port, sys.rviz ? 'RViz' : null]
        .filter(Boolean).join(' · ');
      if (!r.ready) detail += ' · controller belum aktif';
    } else if (external) {
      cls = r.ready ? 'ok' : 'warn';
      big = `Robot berjalan (${hardwareText(r.hardware)})`;
      detail = 'Dinyalakan di luar panel (misalnya ./run.sh). Matikan dengan Ctrl+C di terminal itu.';
    } else if (sys.state === 'exited') {
      cls = 'bad';
      big = 'Robot berhenti sendiri';
      detail = `Kode keluar ${sys.returncode}. Lihat log launch di bawah.`;
    }
    if (r.alive && r.hardware && r.hardware.mode === 'esp32' && r.hardware.use_feedback === false) {
      detail += ' Catatan: posisi "robot" di panel adalah perintah terakhir ke servo (tanpa sensor umpan balik).';
    }
    const box = $('#sys-status');
    const key = `${cls}|${big}|${detail}`;
    if (box.dataset.key !== key) {
      box.dataset.key = key;
      box.className = `sys-status ${cls}`;
      box.replaceChildren(...[h('div', { class: 'row' }, h('i', { class: 'dot' }), h('span', { class: 'big' }, big)),
        detail ? h('p', {}, detail) : null].filter(Boolean));
    }
    $('#sys-start').disabled = !S.connected || panelRun || external;
    $('#sys-stop').disabled = !S.connected || !(sys.state === 'starting' || sys.state === 'ready');
    for (const radio of $$('input[name="sys-mode"]')) {
      radio.disabled = panelRun || (radio.value === 'gazebo' && !gazeboAvailable());
    }
    $('#sys-rviz').disabled = panelRun;
    const tail = (sys.log_tail || []).join('\n');
    if (tail !== lastLog) {
      lastLog = tail;
      const pre = $('#sys-log');
      pre.textContent = tail || '(belum ada log)';
      pre.scrollTop = pre.scrollHeight;
    }
  }

  const gazeboAvailable = () => {
    if (S.system && typeof S.system.gazebo_available === 'boolean') return S.system.gazebo_available;
    return !!(S.info && S.info.gazebo_available);
  };

  function fillSettings(s) {
    const set = (id, value) => {
      const el = $(id);
      if (document.activeElement !== el) el.value = fmt(value, 1);
    };
    set('#set-open', s.gripper_open_deg);
    set('#set-close', s.gripper_close_deg);
    set('#set-zmin', s.z_min_mm);
  }

  async function saveSettings() {
    const body = {};
    for (const [id, key] of [['#set-open', 'gripper_open_deg'], ['#set-close', 'gripper_close_deg'], ['#set-zmin', 'z_min_mm']]) {
      const v = parseNum($(id).value);
      if (v === null) {
        toast('Semua pengaturan harus berupa angka', 'warn');
        return;
      }
      body[key] = v;
    }
    try {
      const { settings } = await api.put('/api/settings', body);
      fillSettings(settings);
      toast('Pengaturan disimpan', 'success');
    } catch (error) {
      toast(error.message, 'error');
    }
  }

  // --------------------------------------------------------------- event
  const savedMode = store.get('sysMode', 'mock');
  const radio = $(`input[name="sys-mode"][value="${savedMode}"]`);
  if (radio) radio.checked = true;
  $('#sys-rviz').checked = !!store.get('rviz', false);
  for (const r of $$('input[name="sys-mode"]')) {
    r.addEventListener('change', () => {
      updatePortRow();
      if (modeValue() === 'esp32') refreshPorts();
    });
  }
  $('#sys-port-refresh').addEventListener('click', refreshPorts);
  $('#sys-port-test').addEventListener('click', testPort);
  $('#sys-start').addEventListener('click', startRobot);
  $('#sys-stop').addEventListener('click', stopRobot);
  $('#set-save').addEventListener('click', saveSettings);
  for (const id of ['#set-open', '#set-close', '#set-zmin']) {
    $(id).addEventListener('keydown', (e) => {
      if (e.key === 'Enter') {
        e.preventDefault();
        e.stopPropagation();
        saveSettings();
      }
    });
  }
  updatePortRow();

  ctx.on('info', (info) => {
    const gz = $('input[name="sys-mode"][value="gazebo"]');
    if (!info.gazebo_available) {
      gz.closest('.mode-card').title = 'Gazebo (ros_gz_sim) belum terpasang di komputer ini';
      if (gz.checked) $('input[name="sys-mode"][value="mock"]').checked = true;
    }
    $('#sys-data-dir').textContent = `Posisi, sequence, dan pengaturan disimpan di ${info.data_dir}`;
    updatePortRow();
    if (modeValue() === 'esp32') refreshPorts();
  });
  ctx.on('settings', fillSettings);
  ctx.on('state', renderStatus);
  ctx.on('connection', renderStatus);
  ctx.on('tab', (group, tab) => {
    if (group === 'right' && tab === 'system' && modeValue() === 'esp32') refreshPorts();
  });
  renderStatus();
}
