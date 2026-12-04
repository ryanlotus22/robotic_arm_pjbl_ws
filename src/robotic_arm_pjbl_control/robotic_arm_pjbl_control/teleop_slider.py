"""
Teleop slider: jendela berisi satu slider per joint untuk menggerakkan lengan.

Slider menentukan target sudut; robot bergerak ke sana dengan kecepatan maksimum
max_speed (rad/s). Saat terhubung, slider diisi dari posisi robot sekarang.

Tombol "Simpan sebagai posisi awal" menulis posisi slider ke nilai init di
ros2_control.xacro, sehingga robot mulai dari posisi itu setiap dijalankan ulang.
Tombol "Ke posisi awal" menggerakkan robot ke posisi awal yang tersimpan.
    ros2 run robotic_arm_pjbl_control teleop_slider
    ros2 run robotic_arm_pjbl_control teleop_slider --ros-args -p max_speed:=0.5
"""

import signal
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from robotic_arm_pjbl_kinematics import forward_kinematics, load_robot_chain, tcp_pitch

from .arm_interface import ARM_JOINTS, ArmCommander, declare_teleop_parameters, JOINTS
from .posisi_awal import baca_posisi_awal, simpan_posisi_awal

TICK_MS = 20          # periode cek slider dan kirim target (ms)
RESOLUTION_DEG = 0.5  # langkah slider
PESAN_S = 8.0         # lama pesan tombol tampil di baris status (detik)


class SliderWindow:
    """Jendela Tk: slider target, sudut aktual, dan posisi TCP."""

    def __init__(self, root, arm, chain, controller):
        self.root, self.arm, self.chain, self.controller = root, arm, chain, controller
        self.ready = False
        self.dirty = False
        self._pesan = None  # (teks, warna, waktu habis) pesan tombol di baris status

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
        awal = tk.Frame(frame)
        awal.grid(row=len(JOINTS) + 3, column=0, columnspan=3, sticky=tk.W, pady=(6, 0))
        tk.Button(awal, text='Ke posisi awal', command=self.ke_posisi_awal).pack(side=tk.LEFT)
        tk.Button(awal, text='Simpan sebagai posisi awal',
                  command=self.simpan_posisi_awal).pack(side=tk.LEFT, padx=8)
        self.status = tk.Label(frame, anchor=tk.W, justify=tk.LEFT, fg='gray30',
                               text='menunggu /joint_states dari controller ...')
        self.status.grid(row=len(JOINTS) + 4, column=0, columnspan=3, sticky=tk.W,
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

    def ke_posisi_awal(self):
        """Gerakkan robot ke posisi awal yang tersimpan di ros2_control.xacro."""
        if not self.ready:
            return
        try:
            q = baca_posisi_awal(JOINTS)
        except (OSError, ValueError) as error:
            self._tampilkan_pesan(f'gagal membaca posisi awal: {error}', 'red3')
            return
        self.set_sliders(self.arm.clip(q))
        self._tampilkan_pesan('bergerak ke posisi awal', 'gray30')

    def simpan_posisi_awal(self):
        """Simpan posisi slider sekarang sebagai posisi awal (nilai init di xacro)."""
        if not self.ready:
            self._tampilkan_pesan('tunggu robot terhubung dulu', 'red3')
            return
        q = self.target()
        daftar = '\n'.join(f'  {name:<14} {angle:6.1f}°'
                           for name, angle in zip(JOINTS, np.degrees(q)))
        if not messagebox.askyesno(
                'Simpan posisi awal',
                'Jadikan posisi slider sekarang sebagai posisi awal robot?\n\n'
                f'{daftar}\n\n'
                'File ros2_control.xacro akan diubah. Posisi awal baru berlaku saat '
                'robot dijalankan ulang.',
                parent=self.root):
            return
        try:
            path = simpan_posisi_awal(JOINTS, q)
        except (OSError, ValueError) as error:
            messagebox.showerror('Gagal menyimpan', str(error), parent=self.root)
            self._tampilkan_pesan(f'gagal menyimpan posisi awal: {error}', 'red3')
            return
        if '/install/' in path:
            # bukan build --symlink-install: file ini tertimpa lagi saat build berikutnya
            self._tampilkan_pesan(f'disimpan ke {path}\nPERHATIAN: ini folder install, akan '
                                  'tertimpa saat build. Build dengan ./run.sh build.', 'orange3')
        else:
            self._tampilkan_pesan('posisi awal disimpan ke ros2_control.xacro\n'
                                  'berlaku saat robot dijalankan ulang (Ctrl+C, lalu ./run.sh)',
                                  'dark green')

    def _tampilkan_pesan(self, teks, warna):
        self._pesan = (teks, warna, time.monotonic() + PESAN_S)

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
        if self._pesan is not None and time.monotonic() < self._pesan[2]:
            self.status.configure(text=self._pesan[0], fg=self._pesan[1])
        elif self.arm.controller_connected:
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
