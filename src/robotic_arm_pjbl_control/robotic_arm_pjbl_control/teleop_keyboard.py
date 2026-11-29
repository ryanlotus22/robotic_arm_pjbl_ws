"""
Teleop keyboard: gerakkan lengan dari terminal, per joint atau per sumbu XYZ (IK).

Butuh input keyboard langsung, jadi jalankan di terminal sendiri (bukan lewat launch):
    ros2 run robotic_arm_pjbl_control teleop_keyboard
    ros2 run robotic_arm_pjbl_control teleop_keyboard --ros-args -p max_speed:=0.5
"""

import os
import select
import shutil
import sys
import termios
import threading
import tty

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robotic_arm_pjbl_kinematics import (forward_kinematics, inverse_kinematics,
                                         load_robot_chain, tcp_pitch)

from .arm_interface import ARM_JOINTS, ArmCommander, declare_teleop_parameters, JOINTS

ROWS = ('qa', 'ws', 'ed', 'rf', 'tg')   # tiap baris: (tombol plus, tombol minus)
JOINT_STEPS_DEG = (1, 2, 5, 10, 20)     # step mode JOINT (juga step pitch & gripper)
CART_STEPS_MM = (1, 2, 5, 10, 20)       # step mode XYZ
DEFAULT_LEVEL = 2
MAX_LEAD = 0.35     # rad: seberapa jauh target boleh mendahului posisi robot
MAX_IK_JUMP = 0.5   # rad: tolak solusi IK yang membuat joint melompat jauh

HELP = """
Teleop keyboard Robotic Arm PjBL
-----------------------------------------------------------------
 tombol   mode JOINT            mode XYZ (IK, frame base_link)
  q / a   base     + / -        x     + / -
  w / s   shoulder + / -        y     + / -
  e / d   elbow    + / -        z     + / -
  r / f   wrist    + / -        pitch gripper + / -
  t / g   gripper buka / tutup  (sama di kedua mode)

  m       ganti mode JOINT <-> XYZ
  p       mode XYZ: kunci / bebaskan pitch saat menggeser x, y, z
  + / -   perbesar / perkecil step
  h       home (semua joint 0)
  spasi   berhenti di posisi sekarang
  Ctrl-C  keluar
-----------------------------------------------------------------
Status di bawah menunjukkan target: mode, sudut joint, dan posisi TCP.
"""


class KeyboardTeleop:
    """Logika teleop tanpa ROS: satu tombol -> target sudut joint baru."""

    def __init__(self, chain, lower, upper):
        if chain.joint_names != JOINTS[:ARM_JOINTS]:
            raise ValueError(f'urutan joint kinematika {chain.joint_names} != {JOINTS}')
        self.chain = chain
        self.lower = np.asarray(lower, dtype=float)
        self.upper = np.asarray(upper, dtype=float)
        self.cartesian = False
        self.lock_pitch = False  # True: pitch gripper ditahan saat x/y/z digeser
        self.level = DEFAULT_LEVEL
        self.target = None   # rad, urut JOINTS; diisi dari posisi robot pertama kali
        self._goal = None    # (posisi, pitch) TCP yang dituju di mode XYZ

    @property
    def joint_step(self):
        return np.radians(JOINT_STEPS_DEG[self.level])

    @property
    def cart_step(self):
        return CART_STEPS_MM[self.level] / 1000.0

    @property
    def mode_text(self):
        if self.cartesian:
            return (f'XYZ, step {CART_STEPS_MM[self.level]} mm / '
                    f'{JOINT_STEPS_DEG[self.level]} deg, pitch '
                    + ('kunci' if self.lock_pitch else 'bebas'))
        return f'JOINT, step {JOINT_STEPS_DEG[self.level]} deg'

    def status(self):
        """Ringkasan target sekarang (list baris)."""
        if self.target is None:
            return ['menunggu /joint_states dari controller ...']
        T = forward_kinematics(self.chain, self.target[:ARM_JOINTS])
        x, y, z = T[:3, 3] * 1000.0
        names = ('base', 'shoulder', 'elbow', 'wrist', 'gripper')
        angles = ' '.join(f'{n} {v:.1f}' for n, v in zip(names, np.degrees(self.target)))
        return [f'mode     : {self.mode_text}',
                f'sudut deg: {angles}',
                f'TCP      : x {x:+.1f}  y {y:+.1f}  z {z:+.1f} mm  '
                f'pitch {np.degrees(tcp_pitch(T)):+.1f} deg']

    def handle_key(self, key, measured):
        """
        Proses satu tombol.

        measured adalah posisi joint robot sekarang (rad, urut JOINTS) atau None.
        Mengembalikan (send, message): send True berarti self.target berubah dan perlu
        dikirim ke controller; message berisi keterangan untuk pengguna atau None.
        """
        if measured is None:
            return False, 'belum ada /joint_states, apakah bringup sudah jalan?'
        measured = np.asarray(measured, dtype=float)
        if self.target is None:
            self.target = self.clip(measured)
        if key == 'm':
            self.cartesian = not self.cartesian
            self._goal = None
            return False, 'mode ' + self.mode_text
        if key == 'p':
            self.lock_pitch = not self.lock_pitch
            self._goal = None
            return False, 'pitch ' + ('dikunci' if self.lock_pitch else 'bebas')
        if key in ('+', '=', '-', '_'):
            step = 1 if key in ('+', '=') else -1
            self.level = int(np.clip(self.level + step, 0, len(JOINT_STEPS_DEG) - 1))
            return False, 'step ' + self.mode_text
        if key == 'h':
            self._goal = None
            self.target = self.clip(np.zeros(len(JOINTS)))
            return True, 'home: semua joint ke 0'
        if key == ' ':
            self._goal = None
            self.target = self.clip(measured)
            return True, 'berhenti di posisi sekarang'
        for row, keys in enumerate(ROWS):
            if key in keys:
                return self._move(row, 1.0 if key == keys[0] else -1.0, measured)
        return False, None

    def clip(self, q):
        return np.clip(q, self.lower, self.upper)

    def _move(self, row, direction, measured):
        goal = None
        if self.cartesian and row < ARM_JOINTS:
            candidate, goal, error = self._cartesian_target(row, direction)
            if candidate is None:
                return False, error
        else:
            candidate = self.target.copy()
            candidate[row] += direction * self.joint_step
            candidate = self.clip(candidate)
            if candidate[row] == self.target[row]:
                return False, f'{JOINTS[row]} sudah di batas joint'
        lead = np.max(np.abs(candidate - measured))
        if lead > MAX_LEAD and lead >= np.max(np.abs(self.target - measured)):
            if np.max(np.abs(candidate - self.target)) > MAX_LEAD:
                return False, 'langkah terlalu besar di posisi ini, perkecil step (-)'
            return False, None  # robot belum menyusul target; tombol diabaikan
        self.target = candidate
        self._goal = goal
        return True, None

    def _cartesian_target(self, row, direction):
        """Target joint untuk menggeser TCP satu step; (None, None, pesan) jika gagal."""
        q_arm = self.target[:ARM_JOINTS]
        if self._goal is None:
            T = forward_kinematics(self.chain, q_arm)
            self._goal = (T[:3, 3].copy(), tcp_pitch(T))
        position, pitch = self._goal[0].copy(), self._goal[1]
        hold_pitch = True
        if row < 3:
            position[row] += direction * self.cart_step
            hold_pitch = self.lock_pitch
        else:
            pitch += direction * self.joint_step
        result = inverse_kinematics(self.chain, position, pitch=pitch if hold_pitch else None,
                                    q_seed=q_arm, attempts=1)
        if not result.success:
            if row < 3 and self.lock_pitch:
                return None, None, 'tidak terjangkau dengan pitch terkunci (p = bebaskan pitch)'
            return None, None, 'tidak terjangkau (di luar jangkauan atau batas joint)'
        if np.max(np.abs(result.q - q_arm)) > MAX_IK_JUMP:
            return None, None, 'solusi IK melompat terlalu jauh, gerakan dibatalkan'
        if not hold_pitch:
            pitch = tcp_pitch(forward_kinematics(self.chain, result.q))
        candidate = self.target.copy()
        candidate[:ARM_JOINTS] = result.q
        return candidate, (position, pitch), None


class Terminal:
    """Terminal mode cbreak: tombol terbaca tanpa Enter dan tanpa echo."""

    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self._saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *exc):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self._saved)

    def read_key(self, timeout):
        """Satu tombol, atau None jika tidak ada sampai timeout (detik)."""
        if not select.select([self.fd], [], [], timeout)[0]:
            return None
        key = os.read(self.fd, 1).decode(errors='ignore')
        if key == '\x1b':  # tombol panah/fungsi: buang sisa escape sequence
            while select.select([self.fd], [], [], 0.01)[0]:
                os.read(self.fd, 32)
            return None
        return key.lower()


class StatusDisplay:
    """Blok status di bawah terminal yang ditulis ulang di tempat."""

    def __init__(self):
        self._lines = 0

    def show(self, lines, message=None):
        """Tampilkan lines; message (jika ada) dicetak permanen di atas blok status."""
        text = '\r'
        if self._lines > 1:
            text += f'\x1b[{self._lines - 1}A'  # kursor ke baris pertama blok lama
        text += '\x1b[J'  # hapus blok lama
        if message:
            text += message + '\n'
        width = max(shutil.get_terminal_size().columns - 1, 20)
        text += '\n'.join(line[:width] for line in lines)
        self._lines = len(lines)
        sys.stdout.write(text)
        sys.stdout.flush()


def main(args=None):
    if not sys.stdin.isatty():
        print('teleop_keyboard harus dijalankan langsung di terminal:\n'
              '  ros2 run robotic_arm_pjbl_control teleop_keyboard', file=sys.stderr)
        return 1
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('teleop_keyboard')
    controller, max_speed = declare_teleop_parameters(node)
    arm = ArmCommander(node, controller, max_speed)
    teleop = KeyboardTeleop(load_robot_chain(), arm.lower, arm.upper)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=_spin, args=(executor,), daemon=True)
    spinner.start()

    print(HELP)
    display = StatusDisplay()
    try:
        with Terminal() as terminal:
            display.show(teleop.status())
            while rclpy.ok():
                key = terminal.read_key(0.1)
                measured = arm.measured
                if teleop.target is None and measured is not None:
                    teleop.target = teleop.clip(measured)
                    display.show(teleop.status(), f'terhubung ke {controller}, max_speed '
                                                  f'{max_speed:.2f} rad/s')
                if key is None:
                    continue
                send, message = teleop.handle_key(key, measured)
                if send:
                    arm.send(teleop.target)
                    if not arm.controller_connected:
                        message = f'PERINGATAN: {controller} belum aktif, perintah tidak sampai'
                display.show(teleop.status(), message)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def _spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


if __name__ == '__main__':
    sys.exit(main())
