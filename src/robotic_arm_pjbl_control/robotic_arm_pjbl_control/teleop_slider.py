"""
Teleop slider: jendela berisi satu slider per joint untuk menggerakkan lengan.

Slider menentukan target sudut; robot bergerak ke sana dengan kecepatan maksimum
max_speed (rad/s). Saat terhubung, slider diisi dari posisi robot sekarang.
    ros2 run robotic_arm_pjbl_control teleop_slider
    ros2 run robotic_arm_pjbl_control teleop_slider --ros-args -p max_speed:=0.5
"""

import signal
import sys
import threading
import tkinter as tk

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robotic_arm_pjbl_kinematics import forward_kinematics, load_robot_chain, tcp_pitch

from .arm_interface import ARM_JOINTS, ArmCommander, declare_teleop_parameters, JOINTS

TICK_MS = 20          # periode cek slider dan kirim target (ms)
RESOLUTION_DEG = 0.5  # langkah slider


class SliderWindow:
    """Jendela Tk: slider target, sudut aktual, dan posisi TCP."""

    def __init__(self, root, arm, chain, controller):
        self.root, self.arm, self.chain, self.controller = root, arm, chain, controller
        self.ready = False
        self.dirty = False

        root.title('Teleop Robotic Arm PjBL')
        frame = tk.Frame(root, padx=12, pady=8)
        frame.pack(fill=tk.BOTH, expand=True)
        mono = 'TkFixedFont'
        tk.Label(frame, text='joint').grid(row=0, column=0, sticky=tk.W)
        tk.Label(frame, text='target (deg)').grid(row=0, column=1)
        tk.Label(frame, text='aktual (deg)').grid(row=0, column=2)

        self.values, self.scales, self.actual = [], [], []
        for i, name in enumerate(JOINTS):
            value = tk.DoubleVar(value=0.0)
            scale = tk.Scale(
                frame, variable=value, orient=tk.HORIZONTAL, length=380,
                from_=np.degrees(arm.lower[i]), to=np.degrees(arm.upper[i]),
                resolution=RESOLUTION_DEG, command=self._on_slide)
            label = tk.Label(frame, text='-', width=8, font=mono)
            tk.Label(frame, text=name).grid(row=i + 1, column=0, sticky=tk.W, padx=(0, 8))
            scale.grid(row=i + 1, column=1)
            label.grid(row=i + 1, column=2, sticky=tk.S, pady=(0, 4))
            self.values.append(value)
            self.scales.append(scale)
            self.actual.append(label)

        self.tcp = tk.Label(frame, font=mono, justify=tk.LEFT, anchor=tk.W)
        self.tcp.grid(row=len(JOINTS) + 1, column=0, columnspan=3, sticky=tk.W, pady=(8, 4))
        buttons = tk.Frame(frame)
        buttons.grid(row=len(JOINTS) + 2, column=0, columnspan=3, sticky=tk.W)
        tk.Button(buttons, text='Home (semua 0)', command=self.home).pack(side=tk.LEFT)
        tk.Button(buttons, text='Samakan dengan robot',
                  command=self.sync).pack(side=tk.LEFT, padx=8)
        self.status = tk.Label(frame, anchor=tk.W, fg='gray30',
                               text='menunggu /joint_states dari controller ...')
        self.status.grid(row=len(JOINTS) + 3, column=0, columnspan=3, sticky=tk.W,
                         pady=(8, 0))
        self._set_enabled(False)
        root.after(TICK_MS, self._tick)

    def target(self):
        """Target sudut dari slider (rad, urut JOINTS)."""
        return self.arm.clip(np.radians([value.get() for value in self.values]))

    def set_sliders(self, q):
        for value, angle in zip(self.values, np.degrees(q)):
            value.set(round(angle / RESOLUTION_DEG) * RESOLUTION_DEG)
        self.dirty = True

    def home(self):
        if self.ready:
            self.set_sliders(self.arm.clip(np.zeros(len(JOINTS))))

    def sync(self):
        measured = self.arm.measured
        if self.ready and measured is not None:
            self.set_sliders(measured)

    def _on_slide(self, _value):
        self.dirty = True

    def _set_enabled(self, enabled):
        for scale in self.scales:
            scale.configure(state=tk.NORMAL if enabled else tk.DISABLED)

    def _tick(self):
        measured = self.arm.measured
        if measured is not None and not self.ready:
            self.ready = True
            self._set_enabled(True)
            self.set_sliders(measured)
        if self.ready and self.dirty:
            self.dirty = False
            self.arm.send(self.target())
        self._refresh(measured)
        self.root.after(TICK_MS, self._tick)

    def _refresh(self, measured):
        if measured is None:
            return
        for label, angle in zip(self.actual, np.degrees(measured)):
            label.configure(text=f'{angle:7.1f}')
        lines = []
        for title, q in (('target', self.target()), ('aktual', measured)):
            T = forward_kinematics(self.chain, q[:ARM_JOINTS])
            x, y, z = T[:3, 3] * 1000.0
            lines.append(f'TCP {title}: x={x:+7.1f}  y={y:+7.1f}  z={z:+7.1f} mm'
                         f'  pitch={np.degrees(tcp_pitch(T)):+6.1f} deg')
        self.tcp.configure(text='\n'.join(lines))
        if self.arm.controller_connected:
            self.status.configure(text=f'terhubung ke {self.controller}: geser slider '
                                       'untuk menggerakkan robot', fg='gray30')
        else:
            self.status.configure(text=f'{self.controller} belum aktif, perintah tidak '
                                       'sampai ke robot', fg='red3')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('teleop_slider')
    controller, max_speed = declare_teleop_parameters(node)
    arm = ArmCommander(node, controller, max_speed)
    chain = load_robot_chain()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=_spin, args=(executor,), daemon=True)
    spinner.start()

    try:
        root = tk.Tk()
    except tk.TclError as error:
        node.get_logger().error(f'tidak bisa membuka jendela (cek DISPLAY): {error}')
        root = None
    if root is not None:
        SliderWindow(root, arm, chain, controller)
        root.protocol('WM_DELETE_WINDOW', root.quit)
        # Ctrl-C di terminal menutup jendela (dicek tiap TICK_MS saat Python aktif)
        signal.signal(signal.SIGINT, lambda *_: root.quit())
        root.mainloop()
        root.destroy()
    executor.shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if root is not None else 1


def _spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


if __name__ == '__main__':
    sys.exit(main())
