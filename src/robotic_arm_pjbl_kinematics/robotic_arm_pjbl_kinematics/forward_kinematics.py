"""
Forward kinematics: sudut joint -> pose TCP terhadap base_link.

T_base_tcp = O1 R1(q1) O2 R2(q2) O3 R3(q3) O4 R4(q4) T_tip
dengan Oi = origin joint ke-i (konstan, dari URDF) dan Ri = rotasi terhadap sumbu
joint ke-i sebesar qi.
"""

# =============================================================================
# CATATAN UNTUK YANG INGIN MENGUBAH
# -----------------------------------------------------------------------------
# Urutan sudut q selalu: [base, shoulder, elbow, wrist], dalam RADIAN.
#   (derajat -> radian: np.radians(derajat))
#
# Ukuran lengan (Oi) dan arah sumbu (Ri) TIDAK ditulis di sini, tetapi dibaca
# dari URDF lewat robot_model.load_robot_chain(). Untuk mengubah ukuran robot,
# ubah URDF-nya, bukan file ini.
#
# Hasil forward_kinematics() adalah matriks 4x4:
#   T[:3, 3]  -> posisi TCP [x, y, z] dalam meter (frame base_link)
#   T[:3, 2]  -> arah hadap gripper (sumbu Z TCP)
#   T[:3, :3] -> orientasi TCP (matriks rotasi 3x3)
# =============================================================================

import numpy as np

from .robot_model import rotation_about_axis


def joint_frames(chain, q):
    """
    Pose setiap frame joint lalu frame TCP, semuanya terhadap base_link.

    Hasilnya list berisi len(q) + 1 matriks 4x4: elemen ke-i adalah frame joint ke-i
    (posisi dan arah sumbu putarnya), elemen terakhir adalah frame TCP.
    """
    q = np.asarray(q, dtype=float)
    # jumlah sudut harus sama dengan jumlah joint putar di rantai (4)
    if q.shape != (len(chain.joints),):
        raise ValueError(f'q harus berisi {len(chain.joints)} sudut, didapat bentuk {q.shape}')
    frames = []
    T = np.eye(4)  # mulai dari frame base_link
    for joint, angle in zip(chain.joints, q):
        T = T @ joint.origin   # geser ke posisi joint ini (Oi, konstan dari URDF)
        frames.append(T)       # simpan frame joint (sebelum diputar)
        T = T @ rotation_about_axis(joint.axis, angle)  # putar sebesar qi (Ri)
    frames.append(T @ chain.tip)  # terakhir: geser dari joint wrist ke titik TCP
    return frames


def forward_kinematics(chain, q):
    """Matriks homogen 4x4 pose TCP terhadap base_link untuk sudut joint q (rad)."""
    # cukup ambil frame terakhir (TCP) dari joint_frames
    return joint_frames(chain, q)[-1]


def tcp_pitch(T):
    """
    Sudut pitch gripper (rad) dari pose TCP T.

    Pitch adalah sudut arah hadap gripper (sumbu Z TCP) terhadap bidang horizontal,
    diukur pada bidang vertikal yang melewati sumbu base (sumbu Z base_link) dan TCP:
    0 = mendatar menjauhi base, -pi/2 = menghadap ke bawah, +pi/2 = menghadap ke atas.
    """
    approach = T[:3, 2]  # arah hadap gripper (sumbu Z TCP)
    radial = T[:2, 3]    # arah dari sumbu base ke TCP, dilihat dari atas (x, y)
    r = np.linalg.norm(radial)
    if r < 1e-9:  # TCP tepat di atas sumbu base: arah radial tidak terdefinisi
        horizontal = np.linalg.norm(approach[:2])
    else:
        # komponen arah hadap yang menjauhi base (bisa negatif jika menghadap ke base)
        horizontal = approach[:2] @ radial / r
    # sudut naik/turun = atan2(komponen vertikal, komponen horizontal)
    return float(np.arctan2(approach[2], horizontal))
