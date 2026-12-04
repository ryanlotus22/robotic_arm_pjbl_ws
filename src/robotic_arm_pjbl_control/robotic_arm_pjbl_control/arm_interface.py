"""
Antarmuka teleop ke arm_controller: baca /joint_states, kirim target sudut joint.

Target dikirim sebagai JointTrajectory satu titik ke topic
/<controller>/joint_trajectory. Target baru langsung menggantikan target lama, dan
durasi geraknya dihitung dari jarak ke posisi robot sekarang supaya kecepatan joint
tidak melebihi max_speed.
"""

import threading

import numpy as np
from rclpy.duration import Duration
from robotic_arm_pjbl_kinematics import joint_limits, load_robot_urdf
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['base', 'shoulder', 'elbow', 'wrist', 'gripper_servo']
ARM_JOINTS = 4       # base..wrist ikut dihitung kinematika; sisanya gripper
MIN_DURATION = 0.02  # s, durasi gerak terpendek per target (2 siklus controller 100 Hz)
DEFAULT_MAX_SPEED = 4.0  # rad/s, mendekati kecepatan servo MG996R tanpa beban


def declare_teleop_parameters(node):
    """Parameter bersama node teleop; mengembalikan (controller, max_speed)."""
    controller = node.declare_parameter('controller', 'arm_controller').value
    max_speed = node.declare_parameter('max_speed', DEFAULT_MAX_SPEED).value  # rad/s
    if max_speed <= 0.0:
        raise ValueError('parameter max_speed harus > 0')
    return controller, float(max_speed)


class ArmCommander:
    """Kirim target sudut joint ke JointTrajectoryController dengan kecepatan terbatas."""

    def __init__(self, node, controller='arm_controller', max_speed=DEFAULT_MAX_SPEED):
        self.max_speed = max_speed
        self.lower, self.upper = joint_limits(load_robot_urdf(), JOINTS)
        self._lock = threading.Lock()
        self._measured = None
        self._last_target = None  # target terakhir yang dikirim (rad)
        self._pub = node.create_publisher(
            JointTrajectory, f'/{controller}/joint_trajectory', 10)
        node.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)

    def _on_joint_states(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if any(name not in index for name in JOINTS) or len(msg.position) < len(msg.name):
            return
        q = np.array([msg.position[index[name]] for name in JOINTS])
        with self._lock:
            self._measured = q

    @property
    def measured(self):
        """Ambil posisi joint terakhir dari /joint_states (rad, urut JOINTS) atau None."""
        with self._lock:
            return None if self._measured is None else self._measured.copy()

    @property
    def controller_connected(self):
        """Cek apakah controller mendengarkan topic perintah."""
        return self._pub.get_subscription_count() > 0

    def clip(self, q):
        """Batasi sudut ke rentang joint dari URDF."""
        return np.clip(q, self.lower, self.upper)

    def send(self, target):
        """Kirim target (rad, urut JOINTS). Mengembalikan target setelah dibatasi."""
        target = self.clip(np.asarray(target, dtype=float))
        # jarak dihitung dari target terakhir (posisi yang sedang dituju controller),
        # bukan dari feedback: feedback ADC bisa meleset/belum dikalibrasi sehingga
        # durasi jadi terlalu panjang dan gerak terasa lambat
        current = self._last_target if self._last_target is not None else self.measured
        distance = 0.0 if current is None else float(np.max(np.abs(target - current)))
        self._last_target = target
        point = JointTrajectoryPoint()
        # hanya posisi (tanpa velocity 0): interpolasi linear, sehingga perintah yang
        # datang beruntun (tombol ditahan / slider digeser) tidak mengerem tiap langkah
        point.positions = target.tolist()
        point.time_from_start = Duration(
            seconds=max(MIN_DURATION, distance / self.max_speed)).to_msg()
        msg = JointTrajectory()  # header.stamp = 0: dijalankan saat itu juga
        msg.joint_names = list(JOINTS)
        msg.points = [point]
        self._pub.publish(msg)
        return target
