"""
Penghubung panel operator ke ROS 2: membaca keadaan robot dan mengirim perintah gerak.

Topic / action yang dipakai (sama dengan teleop slider dan send_trajectory):
    /joint_states                                posisi joint robot (aktual)
    /arm_controller/controller_state             posisi yang sedang dituju controller
    /robot_description                           untuk mengetahui mode: mock / Gazebo / ESP32
    /arm_controller/joint_trajectory  (topic)    perintah beruntun mode Langsung (slider, jog)
    /arm_controller/follow_joint_trajectory      gerak ke target dengan laporan selesai (action)

Kecepatan dibatasi max_speed (rad/s): durasi gerak = jarak joint terjauh / max_speed.
Untuk gerak halus (action, kecepatan awal dan akhir 0) puncak kecepatannya 1.5x
kecepatan rata-rata, jadi durasinya dikali SMOOTH_FACTOR.
"""

import math
import threading
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
import numpy as np
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from robotic_arm_pjbl_control.arm_interface import JOINTS
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

CONTROLLER = 'arm_controller'
STATE_TIMEOUT_S = 1.0      # joint_states lebih lama dari ini = robot dianggap tidak aktif
READY_CHECK_S = 0.5        # cek controller (graph ROS) paling sering tiap 0.5 s
MOVING_HOLD_S = 0.2        # posisi berubah dalam 0.2 s terakhir = sedang bergerak
HARD_MAX_SPEED = 4.0       # rad/s, batas mutlak (kecepatan servo MG996R tanpa beban)
SMOOTH_FACTOR = 1.5        # puncak kecepatan profil kubik = 1.5x kecepatan rata-rata
STREAM_MIN_S = 0.02        # durasi terpendek perintah beruntun (2 siklus controller 100 Hz)
MOVE_MIN_S = 0.3           # durasi terpendek gerak dengan action
RESULT_GRACE_S = 10.0      # toleransi menunggu hasil action setelah durasi gerak habis


class MotionError(RuntimeError):
    """Perintah gerak tidak bisa dijalankan (pesan untuk operator)."""


class MotionAborted(MotionError):
    """Gerak tidak jadi dikirim karena STOP / jeda datang lebih dulu."""


class GoalRecord:
    """Satu goal FollowJointTrajectory yang dikirim panel."""

    def __init__(self, target, duration, label, source):
        self.target = np.array(target, dtype=float)
        self.duration = float(duration)
        self.label = label
        self.source = source
        self.started = time.monotonic()
        self.done = threading.Event()
        self.outcome = None          # succeeded / canceled / aborted / rejected / error
        self.message = ''
        self.handle = None
        self.cancel_requested = False
        self.superseded = False      # diganti perintah lain: hasilnya tidak dilaporkan
        self._lock = threading.Lock()

    def finish(self, outcome, message=''):
        with self._lock:
            if self.done.is_set():
                return False
            self.outcome, self.message = outcome, message
            self.done.set()
            return True

    @property
    def active(self):
        return not self.done.is_set()


def parse_hardware(urdf_xml):
    """Mode robot dari plugin ros2_control di robot_description."""
    root = ET.fromstring(urdf_xml)
    plugin_el = root.find('ros2_control/hardware/plugin')
    plugin = (plugin_el.text or '').strip() if plugin_el is not None else ''
    params = {p.get('name'): (p.text or '').strip()
              for p in root.findall('ros2_control/hardware/param')}
    if 'Esp32System' in plugin:
        mode = 'esp32'
    elif 'gz_ros2_control' in plugin or 'GazeboSim' in plugin:
        mode = 'gazebo'
    elif 'mock_components' in plugin:
        mode = 'mock'
    else:
        mode = 'lainnya'
    use_feedback = params.get('use_feedback')
    return {
        'mode': mode,
        'plugin': plugin,
        'port': params.get('serial_port'),
        'use_feedback': None if use_feedback is None else use_feedback.lower() in ('true', '1'),
    }


class RobotLink:
    """Keadaan robot dari ROS 2 dan pengirim perintah gerak (aman dipakai banyak thread)."""

    def __init__(self, node, planner, log, max_speed):
        self._planner = planner
        self._log = log
        self._lock = threading.RLock()
        self.max_speed = float(max_speed)   # rad/s
        self.z_min_mm = 0.0
        self._measured = None
        self._measured_t = -math.inf
        self._moving_t = -math.inf
        self._reference = None
        self._reference_t = -math.inf
        self._hardware = None
        self._goal = None
        self._stream_target = None
        self._stream_t = -math.inf
        self._ready = False
        self._ready_t = -math.inf

        self._pub = node.create_publisher(JointTrajectory, f'/{CONTROLLER}/joint_trajectory', 10)
        node.create_subscription(JointState, '/joint_states', self._on_joint_states, 20)
        node.create_subscription(JointTrajectoryControllerState,
                                 f'/{CONTROLLER}/controller_state', self._on_controller_state, 20)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, '/robot_description', self._on_description, latched)
        self._action = ActionClient(node, FollowJointTrajectory,
                                    f'/{CONTROLLER}/follow_joint_trajectory')

    # ----------------------------------------------------------- subscribers
    def _on_joint_states(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if any(name not in index for name in JOINTS) or len(msg.position) < len(msg.name):
            return
        q = np.array([msg.position[index[name]] for name in JOINTS], dtype=float)
        now = time.monotonic()
        with self._lock:
            if self._measured is None or np.max(np.abs(q - self._measured)) > 1e-4:
                self._moving_t = now
            self._measured = q
            self._measured_t = now

    def _on_controller_state(self, msg):
        index = {name: i for i, name in enumerate(msg.joint_names)}
        positions = msg.reference.positions
        if any(name not in index for name in JOINTS) or len(positions) < len(msg.joint_names):
            return
        q = np.array([positions[index[name]] for name in JOINTS], dtype=float)
        with self._lock:
            self._reference = q
            self._reference_t = time.monotonic()

    def _on_description(self, msg):
        try:
            hardware = parse_hardware(msg.data)
        except ET.ParseError as error:
            self._log('warn', f'robot_description tidak bisa dibaca: {error}')
            return
        with self._lock:
            changed = hardware != self._hardware
            self._hardware = hardware
        if changed:
            port = hardware['port']
            names = {'mock': 'simulasi (mock)', 'gazebo': 'simulasi Gazebo',
                     'esp32': f'robot asli ESP32-S3 di {port}'}
            self._log('info', 'Model robot diterima: ' + names.get(hardware['mode'], 'mode lain'))

    # ---------------------------------------------------------------- status
    def measured(self):
        """Posisi joint terakhir (rad, urut JOINTS) jika masih baru, selain itu None."""
        with self._lock:
            if time.monotonic() - self._measured_t > STATE_TIMEOUT_S:
                return None
            return self._measured.copy()

    def pose_now(self):
        """Posisi yang sedang dituju controller (reference), atau posisi terukur."""
        with self._lock:
            now = time.monotonic()
            if self._reference is not None and now - self._reference_t <= STATE_TIMEOUT_S:
                return self._reference.copy()
            if self._measured is not None and now - self._measured_t <= STATE_TIMEOUT_S:
                return self._measured.copy()
            return None

    def controller_ready(self):
        """Cek apakah arm_controller mendengarkan topic perintah dan action server-nya ada."""
        now = time.monotonic()
        if now - self._ready_t > READY_CHECK_S:
            self._ready = (self._pub.get_subscription_count() > 0
                           and self._action.server_is_ready())
            self._ready_t = now
        return self._ready

    def robot_alive(self):
        return self.measured() is not None

    def hardware(self):
        with self._lock:
            return None if self._hardware is None else dict(self._hardware)

    def snapshot(self):
        """Ringkasan keadaan robot untuk panel (derajat)."""
        now = time.monotonic()
        alive = self.robot_alive()
        ready = alive and self.controller_ready()
        with self._lock:
            measured = self._measured if now - self._measured_t <= STATE_TIMEOUT_S else None
            reference = self._reference if now - self._reference_t <= STATE_TIMEOUT_S else None
            goal = self._goal if self._goal is not None and self._goal.active else None
            if goal is not None:
                target = goal.target
                motion = {'label': goal.label, 'source': goal.source,
                          'duration_s': round(goal.duration, 3),
                          'elapsed_s': round(now - goal.started, 3)}
            elif now - self._stream_t < 0.5:
                target, motion = self._stream_target, {'label': 'Langsung', 'source': 'stream'}
            else:
                target, motion = None, None
            moving = alive and (goal is not None or now - self._moving_t < MOVING_HOLD_S)
            hardware = None if self._hardware is None else dict(self._hardware)

        def deg(q):
            return None if q is None else [round(math.degrees(v), 3) for v in q]

        return {
            'alive': alive,
            'ready': ready,
            'moving': moving,
            'actual_deg': deg(measured),
            'reference_deg': deg(reference),
            'goal_deg': deg(target),
            'motion': motion,
            'hardware': hardware,
        }

    # -------------------------------------------------------------- perintah
    def check_ready(self):
        if not self.robot_alive():
            raise MotionError('Robot belum berjalan (tidak ada /joint_states). '
                              'Nyalakan robot di tab Sistem.')
        if not self.controller_ready():
            raise MotionError(f'{CONTROLLER} belum aktif, perintah tidak sampai ke robot')

    def clip(self, target):
        lower = np.radians(self._planner.lower_deg)
        upper = np.radians(self._planner.upper_deg)
        target = np.asarray(target, dtype=float)
        if target.shape != (len(JOINTS),) or not np.all(np.isfinite(target)):
            raise MotionError(f'target harus berisi {len(JOINTS)} sudut joint')
        return np.clip(target, lower, upper)

    def check_floor(self, target):
        """Tolak target yang membuat lengan/TCP turun di bawah batas Z minimum."""
        lowest = self._planner.lowest_mm(np.degrees(target))
        if lowest >= self.z_min_mm - 0.5:
            return
        pose = self.pose_now()
        if pose is not None and lowest >= self._planner.lowest_mm(np.degrees(pose)) - 0.5:
            return  # sudah di bawah batas sebelumnya: gerak naik tetap boleh
        raise MotionError(f'Target ditolak: lengan turun ke z = {lowest:.0f} mm, di bawah '
                          f'batas Z minimum {self.z_min_mm:.0f} mm')

    def plan_duration(self, target, fixed=None, factor=1.0, smooth=True):
        """Durasi gerak (s) dari posisi sekarang ke target dengan batas kecepatan."""
        start = self.pose_now()
        distance = 0.0 if start is None else float(np.max(np.abs(target - start)))
        profile = SMOOTH_FACTOR if smooth else 1.0
        factor = min(max(float(factor), 0.05), 1.0)
        minimum = MOVE_MIN_S if smooth else STREAM_MIN_S
        hard = profile * distance / HARD_MAX_SPEED
        if fixed:
            duration = float(fixed) / factor
        else:
            duration = profile * distance / (self.max_speed * factor)
        return max(duration, hard, minimum)

    def _point(self, target, duration, smooth):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in target]
        if smooth:
            point.velocities = [0.0] * len(JOINTS)   # berhenti halus di target
        point.time_from_start = Duration(seconds=float(duration)).to_msg()
        return point

    def _publish(self, target, duration):
        msg = JointTrajectory()  # header.stamp = 0: dijalankan saat itu juga
        msg.joint_names = list(JOINTS)
        # hanya posisi (tanpa velocity 0): perintah beruntun tidak mengerem tiap langkah
        msg.points = [self._point(target, duration, smooth=False)]
        self._pub.publish(msg)

    def stream(self, target):
        """Perintah beruntun (mode Langsung): target baru langsung menggantikan target lama."""
        self.check_ready()
        target = self.clip(target)
        self.check_floor(target)
        with self._lock:
            self._cancel_locked()
            duration = self.plan_duration(target, smooth=False)
            self._publish(target, duration)
            self._stream_target = target
            self._stream_t = time.monotonic()
        return duration

    def move(self, target, duration=None, label='Gerak ke target', source='manual', abort=None):
        """
        Gerak halus ke target lewat action; mengembalikan GoalRecord (tidak menunggu).

        abort: fungsi yang dicek tepat sebelum goal dikirim (di dalam lock yang sama
        dengan STOP); jika True, goal tidak dikirim dan MotionAborted dilempar.
        """
        self.check_ready()
        target = self.clip(target)
        self.check_floor(target)
        if duration is None:
            duration = self.plan_duration(target)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        goal.trajectory.points = [self._point(target, duration, smooth=True)]
        record = GoalRecord(target, duration, label, source)
        with self._lock:
            if abort is not None and abort():
                raise MotionAborted('dibatalkan sebelum dikirim')
            self._cancel_locked()
            self._goal = record
            self._stream_t = -math.inf
            future = self._action.send_goal_async(goal)
        future.add_done_callback(lambda f: self._on_goal_response(record, f))
        return record

    def _on_goal_response(self, record, future):
        try:
            handle = future.result()
        except Exception as error:  # laporkan semua kegagalan ke panel
            self._finish(record, 'error', f'goal gagal dikirim: {error}')
            return
        if not handle.accepted:
            self._finish(record, 'rejected', 'goal ditolak arm_controller')
            return
        record.handle = handle
        if record.cancel_requested:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda f: self._on_result(record, f))

    def _on_result(self, record, future):
        try:
            response = future.result()
        except Exception as error:
            self._finish(record, 'error', str(error))
            return
        status = response.status
        result = response.result
        if status == GoalStatus.STATUS_SUCCEEDED and result.error_code == 0:
            self._finish(record, 'succeeded')
        elif status == GoalStatus.STATUS_CANCELED:
            self._finish(record, 'canceled', 'dibatalkan')
        else:
            text = result.error_string or f'error_code {result.error_code}'
            self._finish(record, 'aborted', text)

    def _finish(self, record, outcome, message=''):
        if record.finish(outcome, message) and outcome not in ('succeeded', 'canceled'):
            if not record.superseded and record.source == 'manual':
                self._log('error', f'{record.label} gagal: {message}')

    def _cancel_locked(self):
        record = self._goal
        if record is not None and record.active:
            record.superseded = True
            record.cancel_requested = True
            if record.handle is not None:
                record.handle.cancel_goal_async()
        self._goal = None

    def cancel(self, record=None):
        """Batalkan goal aktif (atau goal tertentu); robot berhenti di posisinya."""
        with self._lock:
            if record is None or record is self._goal:
                self._cancel_locked()
            elif record.active:
                record.cancel_requested = True
                if record.handle is not None:
                    record.handle.cancel_goal_async()

    def stop(self):
        """STOP: batalkan semua gerak lalu tahan robot di posisi yang sedang dituju."""
        with self._lock:
            self._cancel_locked()
            self._stream_t = -math.inf
            pose = self.pose_now()
            if pose is not None and self._pub.get_subscription_count() > 0:
                self._publish(pose, STREAM_MIN_S)
        return pose is not None

    def wait(self, record, interrupted):
        """Tunggu goal selesai; interrupted() True = batalkan. Mengembalikan outcome."""
        deadline = record.started + record.duration + RESULT_GRACE_S
        while not record.done.wait(0.05):
            if interrupted():
                self.cancel(record)
                record.done.wait(2.0)
                return 'interrupted'
            if time.monotonic() > deadline:
                self.cancel(record)
                record.finish('error', 'tidak ada laporan selesai dari arm_controller')
                return 'error'
        return record.outcome
