"""Perintah terminal: ros2 run robotic_arm_pjbl_kinematics fk | ik."""

# =============================================================================
# CATATAN UNTUK YANG INGIN MENGUBAH
# -----------------------------------------------------------------------------
# File ini hanya tampilan di terminal (membaca argumen dan mencetak hasil).
# Perhitungannya ada di forward_kinematics.py dan inverse_kinematics.py.
#   - fk_main : dipanggil oleh `ros2 run robotic_arm_pjbl_kinematics fk ...`
#   - ik_main : dipanggil oleh `ros2 run robotic_arm_pjbl_kinematics ik ...`
# Input dari pengguna dalam DERAJAT dan METER, lalu diubah ke radian di sini.
# =============================================================================

import argparse

import numpy as np

from .forward_kinematics import forward_kinematics, joint_frames, tcp_pitch
from .inverse_kinematics import inverse_kinematics
from .robot_model import load_robot_chain


def _xyz(p):
    # format posisi: x=+0.1234  y=...  z=...  (meter, 4 angka di belakang koma)
    return f'x={p[0]:+.4f}  y={p[1]:+.4f}  z={p[2]:+.4f}'


def _joints(names, q):
    # format sudut joint dalam derajat: base=90.00  shoulder=...
    return '  '.join(f'{name}={np.degrees(v):.2f}' for name, v in zip(names, q))


def _print_chain(chain):
    # tabel posisi dan sumbu tiap joint saat semua sudut = 0 (opsi --chain)
    frames = joint_frames(chain, np.zeros(len(chain.joints)))
    row = '  {:<10} {:<26} {:<26} {}'
    print(f'Rantai kinematik {chain.base_link} -> {chain.tip_link} (saat semua joint = 0):')
    print(row.format('joint', 'posisi (m)', 'sumbu putar', 'batas (deg)'))
    for joint, T in zip(chain.joints, frames):
        position = ' '.join(f'{v:+.4f}' for v in T[:3, 3])
        axis = ' '.join(f'{v:+.4f}' for v in T[:3, :3] @ joint.axis)
        limits = f'{np.degrees(joint.lower):.0f} .. {np.degrees(joint.upper):.0f}'
        print(row.format(joint.name, position, axis, limits))
    print(row.format('TCP', ' '.join(f'{v:+.4f}' for v in frames[-1][:3, 3]), '', ''))
    print()


def fk_main(argv=None):
    """Forward kinematics: sudut joint (derajat) -> pose TCP."""
    # --- argumen terminal: 4 sudut (derajat) dan opsi --chain ---
    parser = argparse.ArgumentParser(
        prog='fk', description='Forward kinematics: sudut joint (derajat) -> pose TCP.')
    parser.add_argument('angles', nargs='*', type=float, metavar='DERAJAT',
                        help='sudut base shoulder elbow wrist (default: semua 0)')
    parser.add_argument('--chain', action='store_true',
                        help='tampilkan juga parameter rantai kinematik dari URDF')
    args = parser.parse_args(argv)

    # --- hitung ---
    chain = load_robot_chain()  # baca ukuran robot dari URDF
    names = chain.joint_names
    angles = args.angles or [0.0] * len(names)
    if len(angles) != len(names):
        expected = ' '.join(names)
        parser.error(f'butuh {len(names)} sudut ({expected}), didapat {len(angles)}')
    q = np.radians(angles)  # derajat -> radian
    T = forward_kinematics(chain, q)

    # --- tampilkan hasil ---
    if args.chain:
        _print_chain(chain)
    print(f'Sudut joint (deg) : {_joints(names, q)}')
    print(f'Posisi TCP (m)    : {_xyz(T[:3, 3])}')
    print(f'Pitch gripper     : {np.degrees(tcp_pitch(T)):+.2f} deg')
    print(f'Matriks T {chain.base_link} -> {chain.tip_link}:')
    print(np.array2string(T, precision=4, suppress_small=True))
    # peringatan jika ada sudut di luar batas joint URDF (FK tetap dihitung)
    outside = [n for n, v, lo, hi in zip(names, q, chain.lower, chain.upper) if not lo <= v <= hi]
    if outside:
        print('PERINGATAN: di luar batas joint: ' + ', '.join(outside))
    return 0


def ik_main(argv=None):
    """Inverse kinematics: posisi TCP (meter) [+ pitch] -> sudut joint."""
    # --- argumen terminal: x y z (meter), opsi --pitch dan --seed (derajat) ---
    parser = argparse.ArgumentParser(
        prog='ik',
        description='Inverse kinematics: posisi TCP (meter, frame base_link) -> sudut joint.')
    for axis in 'xyz':
        parser.add_argument(axis, type=float, help=f'posisi {axis} target (m)')
    parser.add_argument('--pitch', type=float, metavar='DERAJAT',
                        help='sudut gripper terhadap horizontal: 0 = mendatar, '
                             '-90 = menghadap bawah (default: bebas)')
    parser.add_argument('--seed', type=float, nargs='+', metavar='DERAJAT',
                        help='tebakan awal sudut base shoulder elbow wrist')
    args = parser.parse_args(argv)

    # --- hitung ---
    chain = load_robot_chain()
    names = chain.joint_names
    if args.seed is not None and len(args.seed) != len(names):
        parser.error(f'--seed butuh {len(names)} sudut')
    target = np.array([args.x, args.y, args.z])
    pitch = None if args.pitch is None else np.radians(args.pitch)
    q_seed = None if args.seed is None else np.radians(args.seed)
    result = inverse_kinematics(chain, target, pitch=pitch, q_seed=q_seed)
    T = forward_kinematics(chain, result.q)  # cek ulang: posisi TCP dari solusi IK

    # --- tampilkan hasil ---
    pitch_text = 'bebas' if pitch is None else f'{args.pitch:+.2f} deg'
    print(f'Target (m)        : {_xyz(target)}  pitch={pitch_text}')
    if result.success:
        print('Status            : BERHASIL')
    else:
        print('Status            : GAGAL, target di luar jangkauan/batas joint '
              '(ditampilkan solusi terdekat)')
    print(f'Sudut joint (deg) : {_joints(names, result.q)}')
    print(f'Sudut joint (rad) : {np.array2string(result.q, precision=4)}')
    print(f'TCP tercapai (m)  : {_xyz(T[:3, 3])}  pitch={np.degrees(tcp_pitch(T)):+.2f} deg')
    print(f'Error             : posisi {result.position_error * 1000:.3f} mm, '
          f'pitch {np.degrees(result.pitch_error):.3f} deg')
    # exit code 0 = berhasil, 1 = gagal (berguna untuk skrip)
    return 0 if result.success else 1
