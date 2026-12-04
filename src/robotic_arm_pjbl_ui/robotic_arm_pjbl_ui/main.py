"""
Panel Operator Robotic Arm PjBL: server web + node ROS 2.

Jalankan (cara termudah, dari folder workspace):
    ./run.sh ui                  panel saja; robot dinyalakan dari tab Sistem di browser
    ./run.sh mock ui             simulasi + panel
    ./run.sh esp32 ui            robot asli + panel
Atau langsung:
    ros2 run robotic_arm_pjbl_ui panel_operator
    ros2 run robotic_arm_pjbl_ui panel_operator --ros-args -p port:=8080 -p host:=0.0.0.0

Parameter ROS:
    host          alamat server (default 127.0.0.1 = hanya komputer ini;
                  0.0.0.0 = bisa dibuka dari HP/tablet di jaringan yang sama)
    port          port web (default 8080, otomatis naik jika terpakai)
    open_browser  buka browser otomatis (default true)
    workspace     folder workspace (default: dicari dari lokasi instalasi paket)
    data_dir      folder penyimpanan posisi/sequence (default <workspace>/data)
"""

import collections
import math
import os
import signal
import socket
import sys
import threading
import time
import webbrowser

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from .launcher import Launcher, LaunchError, MODES
from .planner import IK_ATTEMPTS, JOG_MAX_JUMP_DEG, PlanError, Planner
from .robot_link import MotionError, RobotLink
from .runner import SequenceRunner
from .store import clean_name, Store, StoreError
from .web import ApiError, EventHub, make_handler, start_server

BROADCAST_HZ = 25.0
SYSTEM_PERIOD_S = 0.5
DESCRIPTION_PKG = 'robotic_arm_pjbl_description'


def default_workspace():
    """Folder workspace dari lokasi instalasi paket (<ws>/install/robotic_arm_pjbl_ui)."""
    try:
        prefix = os.path.realpath(get_package_prefix('robotic_arm_pjbl_ui'))
    except Exception:
        prefix = ''
    parent = os.path.dirname(prefix)
    if os.path.basename(parent) == 'install':
        return os.path.dirname(parent)
    if os.path.basename(prefix) == 'install':
        return parent
    return os.path.join(os.path.expanduser('~'), '.ros', 'robotic_arm_pjbl_ui')


def lan_addresses():
    """Alamat IP komputer ini di jaringan lokal (untuk dibuka dari HP/tablet)."""
    addresses = set()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('10.255.255.255', 1))  # UDP connect tidak mengirim paket
            addresses.add(s.getsockname()[0])
    except OSError:
        pass
    return sorted(a for a in addresses if not a.startswith('127.'))


class App:
    """Menyatukan model robot, ROS, penyimpanan, sequence, launcher, dan server web."""

    def __init__(self, node, workspace, data_dir):
        self.node = node
        self.workspace = workspace
        self.hub = EventHub()
        self._logs = collections.deque(maxlen=200)
        self._log_lock = threading.Lock()
        self.planner = Planner()
        self.store = Store(data_dir, self.planner.lower_deg, self.planner.upper_deg, self.log)
        settings = self.store.settings()
        self.link = RobotLink(node, self.planner, self.log,
                              math.radians(settings['max_speed_deg_s']))
        self.link.z_min_mm = settings['z_min_mm']
        self.runner = SequenceRunner(self.link, self.log)
        self.launcher = Launcher(os.path.join(workspace, 'log'), self.log)
        self._stop = threading.Event()
        self._system = self.launcher.status()
        self._thread = threading.Thread(target=self._broadcast_loop, name='broadcast',
                                        daemon=True)

    # --------------------------------------------------------------- umum
    def start(self):
        self._thread.start()

    def shutdown(self):
        self._stop.set()
        if self.runner.stop(wait=True):
            self.link.stop()
        self.hub.close()
        self.launcher.stop(wait=True)

    def log(self, level, text):
        entry = {'t': time.time(), 'level': level, 'text': str(text)}
        with self._log_lock:
            self._logs.append(entry)
        # logger rclpy menolak satu baris kode dipakai untuk beberapa severity,
        # jadi tiap severity punya baris pemanggilan sendiri
        logger = self.node.get_logger()
        if level == 'error':
            logger.error(entry['text'])
        elif level == 'warn':
            logger.warning(entry['text'])
        else:
            logger.info(entry['text'])
        self.hub.broadcast('log', entry)

    def hello(self):
        with self._log_lock:
            logs = list(self._logs)
        return {'logs': logs, 'data_dir': self.store.data_dir, 'workspace': self.workspace}

    def _broadcast_loop(self):
        next_system = 0.0
        while not self._stop.wait(1.0 / BROADCAST_HZ):
            now = time.monotonic()
            if now >= next_system:
                next_system = now + SYSTEM_PERIOD_S
                self._system = self.launcher.status()  # juga memicu log siap/berhenti
            if self.hub.count == 0:
                continue
            robot = self.link.snapshot()
            tcp = None
            if robot['actual_deg'] is not None:
                fk = self.planner.fk(robot['actual_deg'])
                tcp = {'tcp_mm': fk['tcp_mm'], 'pitch_deg': fk['pitch_deg']}
            self.hub.broadcast_state({
                'robot': robot, 'tcp': tcp, 'run': self.runner.snapshot(),
                'system': self._system, 'clients': self.hub.count,
            })

    def _data_changed(self, kind):
        self.hub.broadcast('data', {'kind': kind})

    # --------------------------------------------------------------- rute
    def routes(self):
        def wrap(fn):
            def call(body, *groups):
                try:
                    return fn(body or {}, *groups)
                except (StoreError, PlanError) as error:
                    raise ApiError(400, str(error)) from None
                except (MotionError, LaunchError) as error:
                    raise ApiError(409, str(error)) from None
            return call

        table = [
            ('GET', r'/api/robot', self.api_robot),
            ('GET', r'/api/settings', self.api_settings),
            ('PUT', r'/api/settings', self.api_settings_update),
            ('GET', r'/api/positions', self.api_positions),
            ('POST', r'/api/positions', self.api_position_add),
            ('PUT', r'/api/positions/([\w-]+)', self.api_position_update),
            ('DELETE', r'/api/positions/([\w-]+)', self.api_position_delete),
            ('GET', r'/api/sequences', self.api_sequences),
            ('POST', r'/api/sequences', self.api_sequence_add),
            ('PUT', r'/api/sequences/([\w-]+)', self.api_sequence_update),
            ('DELETE', r'/api/sequences/([\w-]+)', self.api_sequence_delete),
            ('POST', r'/api/fk', self.api_fk),
            ('POST', r'/api/ik', self.api_ik),
            ('POST', r'/api/pickplace', self.api_pickplace),
            ('POST', r'/api/command/stream', self.api_stream),
            ('POST', r'/api/command/move', self.api_move),
            ('POST', r'/api/command/stop', self.api_stop),
            ('POST', r'/api/run/start', self.api_run_start),
            ('POST', r'/api/run/(pause|resume|next|stop)', self.api_run_control),
            ('GET', r'/api/system/ports', self.api_ports),
            ('POST', r'/api/system/test_port', self.api_test_port),
            ('POST', r'/api/system/start', self.api_system_start),
            ('POST', r'/api/system/stop', self.api_system_stop),
        ]
        return [(method, pattern, wrap(fn)) for method, pattern, fn in table]

    # ------------------------------------------------------------- helper
    def _joints(self, body, key='joints_deg'):
        values = body.get(key)
        if not isinstance(values, list) or len(values) != len(self.planner.lower_deg):
            raise ApiError(400, f'{key} harus berisi {len(self.planner.lower_deg)} sudut')
        try:
            q = np.array([float(v) for v in values], dtype=float)
        except (TypeError, ValueError):
            raise ApiError(400, f'{key} harus berupa angka') from None
        if not np.all(np.isfinite(q)):
            raise ApiError(400, f'{key} harus berupa angka')
        return np.radians(q)

    def _ensure_idle(self):
        if self.runner.busy():
            raise MotionError('Sequence sedang berjalan. Hentikan dulu sebelum kontrol manual.')

    # ------------------------------------------------------- model / data
    def api_robot(self, body):
        info = self.planner.robot_info()
        info.update({'settings': self.store.settings(), 'modes': MODES,
                     'gazebo_available': self.launcher.gazebo,
                     'data_dir': self.store.data_dir})
        return info

    def api_settings(self, body):
        return {'settings': self.store.settings()}

    def api_settings_update(self, body):
        settings = self.store.update_settings(body.get('settings', body))
        self.link.max_speed = math.radians(settings['max_speed_deg_s'])
        self.link.z_min_mm = settings['z_min_mm']
        self.hub.broadcast('settings', settings)
        return {'settings': settings}

    def api_positions(self, body):
        return {'positions': self.store.positions()}

    def api_position_add(self, body):
        item = self.store.add_position(body)
        self._data_changed('positions')
        return {'position': item}

    def api_position_update(self, body, pos_id):
        item = self.store.update_position(pos_id, body)
        self._data_changed('positions')
        return {'position': item}

    def api_position_delete(self, body, pos_id):
        self.store.delete_position(pos_id)
        self._data_changed('positions')
        return {}

    def api_sequences(self, body):
        return {'sequences': self.store.sequences()}

    def api_sequence_add(self, body):
        item = self.store.add_sequence(body)
        self._data_changed('sequences')
        return {'sequence': item}

    def api_sequence_update(self, body, seq_id):
        item = self.store.update_sequence(seq_id, body)
        self._data_changed('sequences')
        return {'sequence': item}

    def api_sequence_delete(self, body, seq_id):
        status = self.runner.snapshot()
        if self.runner.busy() and status.get('sequence_id') == seq_id:
            raise MotionError('Sequence ini sedang berjalan, hentikan dulu')
        self.store.delete_sequence(seq_id)
        self._data_changed('sequences')
        return {}

    # ---------------------------------------------------------- kinematika
    def api_fk(self, body):
        values = body.get('joints_deg')
        if not isinstance(values, list) or len(values) < 4:
            raise ApiError(400, 'joints_deg harus berisi minimal 4 sudut')
        try:
            q = [float(v) for v in values]
        except (TypeError, ValueError):
            raise ApiError(400, 'joints_deg harus berupa angka') from None
        return {'fk': self.planner.fk(q)}

    def api_ik(self, body):
        jog = body.get('mode') == 'jog'
        seed = body.get('seed_deg')
        if seed is not None:
            try:
                seed = [float(v) for v in seed][:4]
            except (TypeError, ValueError):
                seed = None
            if seed is not None and len(seed) != 4:
                seed = None
        result = self.planner.ik(body.get('xyz_mm'), body.get('pitch_deg'), seed,
                                 attempts=1 if jog else IK_ATTEMPTS,
                                 max_jump_deg=JOG_MAX_JUMP_DEG if jog else None)
        result['below_floor'] = result['lowest_mm'] < self.link.z_min_mm - 0.5
        return {'result': result}

    def api_pickplace(self, body):
        settings = self.store.settings()
        steps = self.planner.pick_place(body, settings, settings['z_min_mm'])
        name = clean_name(body.get('name'), 'Pick & Place ' + time.strftime('%H:%M:%S'))
        item = self.store.add_sequence({'name': name, 'loops': 1, 'steps': steps})
        self._data_changed('sequences')
        self.log('success', f'Sequence pick and place "{name}" dibuat ({len(steps)} langkah). '
                            'Cek dulu dengan simulasi sebelum dijalankan.')
        return {'sequence': item}

    # ------------------------------------------------------------- gerak
    def api_stream(self, body):
        self._ensure_idle()
        duration = self.link.stream(self._joints(body))
        return {'duration_s': round(duration, 3)}

    def api_move(self, body):
        self._ensure_idle()
        target = self._joints(body)
        fixed = body.get('duration_s')
        duration = None
        if fixed not in (None, ''):
            try:
                fixed = float(fixed)
            except (TypeError, ValueError):
                raise ApiError(400, 'duration_s harus berupa angka') from None
            if not math.isfinite(fixed) or fixed <= 0:
                raise ApiError(400, 'duration_s harus lebih dari 0')
            duration = self.link.plan_duration(self.link.clip(target), fixed)
        label = clean_name(body.get('label'), 'Gerak ke target')
        record = self.link.move(target, duration, label=label)
        return {'duration_s': round(record.duration, 3)}

    def api_stop(self, body):
        stopped_sequence = self.runner.stop()
        held = self.link.stop()
        self.log('warn', 'STOP: semua gerak dihentikan'
                 + (', sequence dihentikan' if stopped_sequence else ''))
        return {'held': held}

    def api_run_start(self, body):
        sequence = self.store.sequence(str(body.get('sequence_id', '')))
        loops = body.get('loops')
        try:
            loops = None if loops in (None, '') else int(loops)
            speed = float(body.get('speed_pct', 100.0))
            start_step = int(body.get('start_step', 0))
        except (TypeError, ValueError):
            raise ApiError(400, 'pengaturan jalankan tidak valid') from None
        if not math.isfinite(speed):
            raise ApiError(400, 'kecepatan tidak valid')
        self.runner.start(sequence, loops, speed, bool(body.get('step_mode')), start_step)
        return {}

    def api_run_control(self, body, action):
        if action == 'pause':
            self.runner.pause()
        elif action == 'resume':
            self.runner.resume()
        elif action == 'next':
            self.runner.next_step()
        else:
            if self.runner.stop():
                self.link.stop()
        return {}

    # ------------------------------------------------------------- sistem
    def api_ports(self, body):
        return {'ports': self.launcher.ports()}

    def api_test_port(self, body):
        ok, lines = self.launcher.test_port(body.get('port'))
        return {'connected': ok, 'lines': lines}

    def api_system_start(self, body):
        if not self.launcher.running() and self.link.robot_alive():
            raise LaunchError('Robot sudah berjalan dari terminal lain (run.sh). Panel sudah '
                              'terhubung; matikan dari terminal itu jika ingin ganti mode.')
        self.launcher.start(str(body.get('mode', 'mock')), body.get('port'),
                            bool(body.get('rviz', False)))
        return {}

    def api_system_stop(self, body):
        if not self.launcher.running():
            raise LaunchError('Robot tidak dinyalakan dari panel; matikan dengan Ctrl+C di '
                              'terminal yang menjalankannya.')
        if self.runner.stop(wait=True):
            self.link.stop()
        self.launcher.stop()
        return {}


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('panel_operator')
    host = str(node.declare_parameter('host', '127.0.0.1').value)
    port = int(node.declare_parameter('port', 8080).value)
    open_browser = bool(node.declare_parameter('open_browser', True).value)
    workspace = str(node.declare_parameter('workspace', '').value) or default_workspace()
    data_dir = str(node.declare_parameter('data_dir', '').value)
    data_dir = data_dir or os.path.join(workspace, 'data')
    app = App(node, workspace, data_dir)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=_spin, args=(executor,), name='ros-spin', daemon=True)
    spinner.start()

    handler = make_handler(
        app, os.path.join(get_package_share_directory('robotic_arm_pjbl_ui'), 'web'),
        {DESCRIPTION_PKG: get_package_share_directory(DESCRIPTION_PKG)})
    try:
        server, port = start_server(handler, host, port)
    except OSError as error:
        node.get_logger().error(f'Server web tidak bisa dibuka: {error}')
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        return 1

    url = f'http://localhost:{port}'
    lines = ['', '=' * 64, ' Panel Operator Robotic Arm PjBL',
             f'   buka di browser : {url}']
    if host in ('0.0.0.0', ''):
        lines += [f'   dari HP/tablet  : http://{ip}:{port}' for ip in lan_addresses()]
    lines += [f'   data tersimpan  : {data_dir}', '   berhenti        : Ctrl+C', '=' * 64, '']
    print('\n'.join(lines), flush=True)
    app.start()
    app.log('info', f'Panel operator siap di {url}')
    if open_browser:
        threading.Timer(0.8, _open_browser, args=(url,)).start()

    signal.signal(signal.SIGTERM, _raise_interrupt)
    signal.signal(signal.SIGHUP, _raise_interrupt)
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        print('\n>> Mematikan panel operator ...', flush=True)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        app.shutdown()
        server.server_close()
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def _open_browser(url):
    try:
        webbrowser.open(url, new=2)
    except Exception:
        pass


def _spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


if __name__ == '__main__':
    sys.exit(main())
