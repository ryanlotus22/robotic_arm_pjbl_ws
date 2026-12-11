"""
Jalankan robot otomatis dari perhitungan sendiri (tanpa slider).

Isi fungsi hitung_waypoint() dengan perhitungan Anda: fungsi itu mengembalikan
daftar titik, dan program ini mengirim semuanya sekaligus ke arm_controller.
Robot berhenti sebentar di setiap titik, SEGMENT_S detik per titik.
Sudut hasil perhitungan dan koordinat x y z ujung gripper (TCP) dicetak di terminal
sebelum dikirim, lalu sudut aktual robot beserta x y z-nya dicetak setiap PRINT_PERIOD_S
detik selama robot bergerak. Koordinat x y z dihitung dengan forward kinematics, dalam
milimeter terhadap base_link.

Jalankan (robot harus sudah berjalan, mock / Gazebo / ESP32):
    ros2 run robotic_arm_pjbl_control send_trajectory
"""

import math
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from robotic_arm_pjbl_kinematics import (forward_kinematics, inverse_kinematics,
                                         load_robot_chain)
from trajectory_msgs.msg import JointTrajectoryPoint

ACTION_NAME = '/arm_controller/follow_joint_trajectory'
JOINTS = ['base', 'shoulder', 'elbow', 'wrist', 'gripper_servo']
SEGMENT_S = 3.0  # detik untuk berpindah dari satu titik ke titik berikutnya
PRINT_PERIOD_S = 0.5  # detik antar cetak sudut aktual selama robot bergerak

GRIP_BUKA = math.radians(30)   # rad, batas gripper 33 derajat (servo asli: buka di ~30 derajat)
GRIP_TUTUP = 0.0               # rad (servo asli: tutup di 0 derajat)
HOME_DEG = [90, 90, 90, 90]    # posisi awal/akhir lengan (derajat): tegak lurus ke atas


def hitung_waypoint():
    """
    Hitung daftar titik yang akan dilewati robot.

    Mengembalikan list; setiap titik = 5 sudut joint dalam RADIAN dengan urutan
    [base, shoulder, elbow, wrist, gripper_servo].
    """
    # ==================== PERHITUNGAN ANDA DI SINI ====================
    # Contoh: pick and place memakai inverse kinematics dari paket kinematika.
    # Posisi TCP (ujung gripper) dalam meter terhadap base_link.
    chain = load_robot_chain()
    tugas = [
        ([-0.186, 0.186, 0.267], GRIP_BUKA),   # 1. di atas benda
        ([-0.209, 0.207, 0.161], GRIP_BUKA),   # 2. turun ke benda
        ([-0.209, 0.207, 0.161], GRIP_TUTUP),  # 3. jepit
        ([-0.186, 0.186, 0.267], GRIP_TUTUP),  # 4. angkat
        ([-0.186, -0.186, 0.267], GRIP_TUTUP),  # 5. pindah ke atas tujuan
        ([-0.207, -0.209, 0.161], GRIP_TUTUP),  # 6. turun
        ([-0.207, -0.209, 0.161], GRIP_BUKA),  # 7. lepas
        ([-0.186, -0.186, 0.267], GRIP_BUKA),  # 8. angkat
    ]
    home = [math.radians(d) for d in HOME_DEG]

    waypoints = [home + [GRIP_BUKA]]
    q_prev = home  # tebakan awal IK = titik sebelumnya, agar gerakan tidak melompat
    for xyz, grip in tugas:
        hasil = inverse_kinematics(chain, xyz, q_seed=q_prev)
        if not hasil.success:
            raise RuntimeError(f'IK gagal di titik {xyz}: di luar jangkauan robot?')
        q_prev = list(hasil.q)
        waypoints.append(q_prev + [grip])
    waypoints.append(home + [GRIP_BUKA])

    # Kalau memakai rumus sendiri (misalnya DH), hitung sudutnya lalu tambahkan
    # langsung, misalnya: waypoints.append([math.radians(d) for d in (90, 45, 60, 30, 0)])
    # ==================================================================
    return waypoints


_chain = None  # rantai kinematik dari URDF, dibaca sekali saat pertama dipakai


def posisi_tcp_mm(q):
    """Posisi x y z ujung gripper (mm, frame base_link) dari sudut joint (radian)."""
    global _chain
    if _chain is None:
        _chain = load_robot_chain()
    T = forward_kinematics(_chain, list(q[:len(_chain.joint_names)]))
    return [v * 1000.0 for v in T[:3, 3]]


def format_sudut(q):
    """Sudut (radian, urut JOINTS) -> teks derajat per kolom joint, lalu x y z TCP (mm)."""
    sudut = ' '.join(f'{math.degrees(v):>8.1f}' for v in q)
    xyz = ' '.join(f'{v:>+8.1f}' for v in posisi_tcp_mm(q))
    return f'{sudut} | {xyz}'


HEADER_SUDUT = (' '.join(f"{name.replace('_servo', ''):>8}" for name in JOINTS)
                + ' | ' + ' '.join(f'{a + " mm":>8}' for a in 'xyz'))


def cetak_waypoint(waypoints):
    """Tabel sudut hasil perhitungan (derajat) untuk setiap titik."""
    print('\nSudut hasil perhitungan (derajat) dan posisi ujung gripper (mm):')
    print(f'  titik  {HEADER_SUDUT}')
    for i, q in enumerate(waypoints, start=1):
        print(f'  {i:>5}  {format_sudut(q)}')
    print(flush=True)


class PencetakSudut:
    """Cetak sudut aktual robot dari feedback controller, paling cepat tiap PRINT_PERIOD_S."""

    def __init__(self, jumlah_titik):
        self.jumlah_titik = jumlah_titik
        self.mulai = None
        self.terakhir_cetak = 0.0
        self.sudut_terakhir = None

    def mulai_gerak(self):
        self.mulai = time.monotonic()
        print('Sudut aktual robot selama bergerak (derajat) dan posisi ujung gripper (mm):')
        print(f'  waktu  titik  {HEADER_SUDUT}', flush=True)

    def feedback(self, msg):
        fb = msg.feedback
        posisi = dict(zip(fb.joint_names, fb.actual.positions))
        if not all(name in posisi for name in JOINTS):
            return
        self.sudut_terakhir = [posisi[name] for name in JOINTS]
        sekarang = time.monotonic()
        if self.mulai is None or sekarang - self.terakhir_cetak < PRINT_PERIOD_S:
            return
        self.terakhir_cetak = sekarang
        self.cetak(sekarang - self.mulai)

    def cetak(self, waktu):
        titik = min(int(waktu // SEGMENT_S) + 1, self.jumlah_titik)
        print(f'  {waktu:4.1f}s  {titik:>2}/{self.jumlah_titik:<2} '
              f'{format_sudut(self.sudut_terakhir)}', flush=True)


def build_goal(waypoints):
    """Susun goal FollowJointTrajectory dari daftar titik (radian)."""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    for k, q in enumerate(waypoints, start=1):
        t = SEGMENT_S * k
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.velocities = [0.0] * len(JOINTS)  # berhenti sebentar di setiap titik
        pt.time_from_start = Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)))
        goal.trajectory.points.append(pt)
    return goal


def main():
    rclpy.init()
    node = Node('send_trajectory')
    log = node.get_logger()
    try:
        waypoints = hitung_waypoint()
    except RuntimeError as e:
        log.error(str(e))
        node.destroy_node()
        rclpy.shutdown()
        return
    cetak_waypoint(waypoints)

    client = ActionClient(node, FollowJointTrajectory, ACTION_NAME)
    log.info('Menunggu arm_controller ...')
    client.wait_for_server()
    log.info(f'Mengirim {len(waypoints)} titik, perkiraan {SEGMENT_S * len(waypoints):.0f} detik')
    pencetak = PencetakSudut(len(waypoints))
    fut = client.send_goal_async(build_goal(waypoints), feedback_callback=pencetak.feedback)
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        log.error('Goal ditolak (cek nama joint dan batas sudut)')
    else:
        pencetak.mulai_gerak()
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res)
        if pencetak.sudut_terakhir is not None:
            print('\nSudut akhir robot (derajat) dan posisi ujung gripper (mm):\n'
                  f'  {HEADER_SUDUT}\n'
                  f'  {format_sudut(pencetak.sudut_terakhir)}', flush=True)
        log.info(f'Selesai, error_code = {res.result().result.error_code}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
