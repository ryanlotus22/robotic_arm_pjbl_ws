"""
Jalankan robot otomatis dari perhitungan sendiri (tanpa slider).

Isi fungsi hitung_waypoint() dengan perhitungan Anda: fungsi itu mengembalikan
daftar titik, dan program ini mengirim semuanya sekaligus ke arm_controller.
Robot berhenti sebentar di setiap titik, SEGMENT_S detik per titik.

Jalankan (robot harus sudah berjalan, mock / Gazebo / ESP32):
    ros2 run robotic_arm_pjbl_control send_trajectory
"""

import math

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from robotic_arm_pjbl_kinematics import inverse_kinematics, load_robot_chain
from trajectory_msgs.msg import JointTrajectoryPoint

ACTION_NAME = '/arm_controller/follow_joint_trajectory'
JOINTS = ['base', 'shoulder', 'elbow', 'wrist', 'gripper_servo']
SEGMENT_S = 3.0  # detik untuk berpindah dari satu titik ke titik berikutnya

GRIP_BUKA = 0.0                # rad
GRIP_TUTUP = math.radians(30)  # rad, batas gripper 33 derajat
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
    for i, q in enumerate(waypoints, start=1):
        log.info(f'titik {i}: ' + ', '.join(f'{math.degrees(v):6.1f}' for v in q) + ' (derajat)')

    client = ActionClient(node, FollowJointTrajectory, ACTION_NAME)
    log.info('Menunggu arm_controller ...')
    client.wait_for_server()
    log.info(f'Mengirim {len(waypoints)} titik, perkiraan {SEGMENT_S * len(waypoints):.0f} detik')
    fut = client.send_goal_async(build_goal(waypoints))
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        log.error('Goal ditolak (cek nama joint dan batas sudut)')
    else:
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res)
        log.info(f'Selesai, error_code = {res.result().result.error_code}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
