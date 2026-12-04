"""
Menyalakan dan mematikan robot dari panel (ros2 launch bringup), serta uji port ESP32.

Perintah yang dijalankan sama dengan run.sh:
    mock    ros2 launch robotic_arm_pjbl_bringup bringup.launch.py
    gazebo  ros2 launch robotic_arm_pjbl_bringup bringup.launch.py use_sim:=true
    esp32   ros2 launch robotic_arm_pjbl_bringup bringup.launch.py use_hardware:=true
            serial_port:=<port>
RViz tidak dibuka (rviz:=false) kecuali diminta, karena panel sudah punya digital twin.
Log launch ditulis ke <workspace>/log/panel_launch.log.
"""

import collections
import os
import re
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from robotic_arm_pjbl_control import uji_esp32

PORT_PATTERN = re.compile(r'/dev/tty(ACM|USB)[0-9]{1,3}')
READY_PATTERN = re.compile(r'Configured and activated.*arm_controller')
MODES = {
    'mock': 'Simulasi (mock)',
    'gazebo': 'Simulasi Gazebo',
    'esp32': 'Robot asli (ESP32-S3)',
}
STOP_TIMEOUT_S = 15.0


class LaunchError(RuntimeError):
    """Robot tidak bisa dinyalakan / dimatikan (pesan untuk operator)."""


def gazebo_available():
    try:
        get_package_share_directory('ros_gz_sim')
        return True
    except PackageNotFoundError:
        return False


class Launcher:
    """Satu proses ros2 launch bringup yang dijalankan dari panel."""

    def __init__(self, log_dir, log):
        self._log = log
        self._lock = threading.Lock()
        self._proc = None
        self._info = {}
        self._state = 'stopped'
        self._ready = False
        self._returncode = None
        self._offset = 0
        self._partial = ''
        self._tail = collections.deque(maxlen=60)
        self._stopper = None
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, 'panel_launch.log')
        self.gazebo = gazebo_available()

    # ------------------------------------------------------------------ port
    @staticmethod
    def ports():
        """Port USB yang mungkin ESP32, beserta izin akses dan program yang memakainya."""
        out = []
        for port in uji_esp32.find_ports():
            users = uji_esp32.port_users(port)
            out.append({'port': port,
                        'access': os.access(port, os.R_OK | os.W_OK),
                        'users': [f'{name} (pid {pid})' for pid, name in users]})
        return out

    @staticmethod
    def check_port_name(port):
        if not isinstance(port, str) or not PORT_PATTERN.fullmatch(port):
            raise LaunchError('Port harus berbentuk /dev/ttyACM<n> atau /dev/ttyUSB<n>')
        return port

    def test_port(self, port):
        """Uji koneksi ESP32 (pesan T); mengembalikan (berhasil, baris keterangan)."""
        port = self.check_port_name(port)
        lines = []
        ok = uji_esp32.check_port(port, out=lines.append)
        self._log('success' if ok else 'warn',
                  f'Uji port {port}: ' + ('CONNECT' if ok else 'TIDAK CONNECT'))
        return ok, lines

    # ------------------------------------------------------------ start/stop
    def running(self):
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    def start(self, mode, port=None, rviz=False):
        if mode not in MODES:
            raise LaunchError(f'Mode tidak dikenal: {mode!r}')
        if mode == 'gazebo' and not self.gazebo:
            raise LaunchError('Gazebo (ros_gz_sim) belum terpasang')
        args = ['ros2', 'launch', 'robotic_arm_pjbl_bringup', 'bringup.launch.py',
                'rviz:=' + ('true' if rviz else 'false')]
        if mode == 'gazebo':
            args.append('use_sim:=true')
        if mode == 'esp32':
            port = self.check_port_name(port)
            if not os.path.exists(port):
                raise LaunchError(f'{port} tidak ditemukan. Colokkan ESP32-S3 ke port "USB".')
            if not os.access(port, os.R_OK | os.W_OK):
                raise LaunchError(f'Tidak punya izin membuka {port}: jalankan '
                                  '"sudo usermod -aG dialout $USER" lalu logout dan login lagi')
            users = uji_esp32.port_users(port)
            if users:
                names = ', '.join(f'{name} (pid {pid})' for pid, name in users)
                raise LaunchError(f'{port} sedang dipakai program lain: {names}')
            args += ['use_hardware:=true', f'serial_port:={port}']
        else:
            port = None
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                raise LaunchError('Robot sudah berjalan dari panel')
            with open(self.log_path, 'w', encoding='utf-8') as log_file:
                log_file.write('$ ' + ' '.join(args) + '\n')
                log_file.flush()
                self._proc = subprocess.Popen(
                    args, stdout=log_file, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                    start_new_session=True)
            self._info = {'mode': mode, 'label': MODES[mode], 'port': port, 'rviz': bool(rviz),
                          'started': time.time(), 'pid': self._proc.pid}
            self._state = 'starting'
            self._ready = False
            self._returncode = None
            self._offset = 0
            self._partial = ''
            self._tail.clear()
        self._log('info', f'Menyalakan robot: {MODES[mode]}' + (f' di {port}' if port else ''))

    def stop(self, wait=False):
        """Matikan proses launch (Ctrl+C ke grup prosesnya, lalu paksa jika perlu)."""
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                return False
            if self._stopper is not None and self._stopper.is_alive():
                stopper = self._stopper
            else:
                self._state = 'stopping'
                stopper = threading.Thread(target=self._terminate, args=(proc,),
                                           name='launch-stopper', daemon=True)
                self._stopper = stopper
                stopper.start()
        self._log('info', 'Mematikan robot ...')
        if wait:
            stopper.join(timeout=STOP_TIMEOUT_S + 10.0)
        return True

    @staticmethod
    def _terminate(proc):
        for sig, timeout in ((signal.SIGINT, STOP_TIMEOUT_S), (signal.SIGTERM, 5.0),
                             (signal.SIGKILL, 5.0)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                proc.wait(timeout=timeout)
                return
            except subprocess.TimeoutExpired:
                continue

    # ---------------------------------------------------------------- status
    def _read_log(self):
        try:
            with open(self.log_path, 'rb') as f:
                f.seek(self._offset)
                data = f.read(65536)
        except OSError:
            return
        if not data:
            return
        self._offset += len(data)
        text = self._partial + data.decode('utf-8', errors='replace')
        lines = text.split('\n')
        self._partial = lines.pop()
        for line in lines:
            line = re.sub(r'\x1b\[[0-9;]*m', '', line).rstrip()
            if line:
                self._tail.append(line)
            if not self._ready and READY_PATTERN.search(line):
                self._ready = True

    def status(self):
        with self._lock:
            event = None
            if self._proc is not None:
                self._read_log()
                code = self._proc.poll()
                if code is not None:
                    self._read_log()
                    self._returncode = code
                    self._proc = None
                    stopped_by_panel = self._state == 'stopping'
                    self._state = 'stopped' if stopped_by_panel else 'exited'
                    event = ('info', 'Robot dimatikan') if stopped_by_panel else (
                        'error', f'Proses robot berhenti sendiri (kode {code}). Lihat log launch.')
                elif self._state != 'stopping':
                    self._state = 'ready' if self._ready else 'starting'
                    if self._ready and not self._info.get('ready_at'):
                        self._info['ready_at'] = time.time()
                        event = ('success', 'Robot siap: arm_controller aktif')
            status = {
                'state': self._state,
                'mode': self._info.get('mode'),
                'label': self._info.get('label'),
                'port': self._info.get('port'),
                'rviz': self._info.get('rviz', False),
                'pid': self._info.get('pid') if self._proc is not None else None,
                'uptime_s': (round(time.time() - self._info['started'], 1)
                             if self._proc is not None and 'started' in self._info else None),
                'returncode': self._returncode,
                'log_tail': list(self._tail)[-25:],
                'log_path': self.log_path,
                'gazebo_available': self.gazebo,
            }
        if event is not None:
            self._log(*event)
        return status
