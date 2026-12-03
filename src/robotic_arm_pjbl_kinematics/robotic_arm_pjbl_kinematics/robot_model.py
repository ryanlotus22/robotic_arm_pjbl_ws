"""
Model kinematik lengan: rantai joint dari base_link sampai gripper_tcp.

Rantai dibaca langsung dari URDF paket robotic_arm_pjbl_description, jadi
kinematika selalu sama dengan model yang tampil di RViz dan Gazebo. Joint fixed
di antara dua joint putar digabung menjadi satu transformasi konstan.
"""

# =============================================================================
# CATATAN UNTUK YANG INGIN MENGUBAH
# -----------------------------------------------------------------------------
# File ini TIDAK menyimpan ukuran lengan (panjang link, posisi joint, batas
# sudut). Semua angka itu dibaca dari URDF: paket robotic
#     robotic_arm_pjbl_description/urdf/robot_body.urdf
#     robotic_arm_pjbl_description/urdf/robotic_arm_pjbl.urdf.xacro
#
# Jadi kalau ingin mengubah:
#   - panjang link / posisi joint  -> ubah <origin xyz="..."> joint di URDF
#   - arah sumbu putar joint        -> ubah <axis xyz="..."> joint di URDF
#   - batas sudut joint             -> ubah <limit lower=".." upper=".."> di URDF
#   - posisi titik ujung gripper    -> ubah joint "gripper_tcp_joint" di xacro
# Setelah itu jalankan `colcon build`, kinematika otomatis ikut berubah.
#
# Yang bisa diubah langsung di file ini hanya konstanta di bawah: paket URDF,
# file xacro, serta link awal (BASE_LINK) dan link ujung (TIP_LINK) rantai.
# =============================================================================

from dataclasses import dataclass
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import xacro

# --- KONSTANTA YANG BISA DIUBAH ----------------------------------------------
DESCRIPTION_PKG = 'robotic_arm_pjbl_description'               # paket yang berisi URDF
URDF_XACRO = os.path.join('urdf', 'robotic_arm_pjbl.urdf.xacro')  # file xacro robot
BASE_LINK = 'base_link'   # link awal rantai: posisi TCP dihitung relatif ke frame ini
TIP_LINK = 'gripper_tcp'  # link ujung rantai (end-effector / TCP)
# -----------------------------------------------------------------------------


# =============================================================================
# FUNGSI MATEMATIKA DASAR (matriks transformasi homogen 4x4)
# Matriks 4x4: [R p; 0 1], R = rotasi 3x3, p = posisi/translasi 3x1.
# Biasanya tidak perlu diubah.
# =============================================================================

def translation(xyz):
    """Matriks homogen 4x4 untuk translasi murni."""
    T = np.eye(4)      # mulai dari matriks identitas (tanpa rotasi, tanpa geser)
    T[:3, 3] = xyz     # isi kolom terakhir dengan pergeseran x, y, z (meter)
    return T


def rpy_to_matrix(roll, pitch, yaw):
    """Matriks rotasi 3x3 dari roll-pitch-yaw versi URDF: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    # c = cos, s = sin dari tiap sudut (radian)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    # hasil perkalian Rz(yaw) @ Ry(pitch) @ Rx(roll) yang sudah dijabarkan
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def rotation_about_axis(axis, angle):
    """Matriks homogen 4x4 rotasi sebesar angle (rad) terhadap axis satuan (Rodrigues)."""
    x, y, z = axis
    # k = matriks skew-symmetric dari sumbu (k @ v sama dengan cross(axis, v))
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    T = np.eye(4)
    # rumus Rodrigues: R = I + sin(q) K + (1 - cos(q)) K^2
    T[:3, :3] = np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)
    return T


# =============================================================================
# STRUKTUR DATA RANTAI KINEMATIK
# =============================================================================

@dataclass(frozen=True, eq=False)
class ArmJoint:
    """Satu joint putar pada rantai kinematik."""

    name: str
    origin: np.ndarray  # 4x4: frame joint sebelumnya -> frame joint ini (saat q = 0)
    axis: np.ndarray    # vektor satuan sumbu putar, dinyatakan di frame joint ini
    lower: float        # batas bawah (rad)
    upper: float        # batas atas (rad)


@dataclass(frozen=True, eq=False)
class KinematicChain:
    """Rantai joint putar dari base_link sampai TCP."""

    joints: tuple       # tuple ArmJoint, urut dari base ke ujung (base, shoulder, elbow, wrist)
    tip: np.ndarray  # 4x4: frame joint terakhir -> TCP
    base_link: str = BASE_LINK
    tip_link: str = TIP_LINK

    # Properti bantu: nama dan batas semua joint sebagai list/array
    @property
    def joint_names(self):
        return [j.name for j in self.joints]

    @property
    def lower(self):
        return np.array([j.lower for j in self.joints])

    @property
    def upper(self):
        return np.array([j.upper for j in self.joints])

    def clip(self, q):
        """Batasi sudut joint ke rentang [lower, upper]."""
        return np.clip(q, self.lower, self.upper)


# =============================================================================
# MEMBACA URDF
# =============================================================================

def _floats(text, default):
    # ubah teks "0.1 0.2 0.3" menjadi array angka; pakai default jika atribut kosong
    return np.array([float(v) for v in (text or default).split()])


def _origin(joint_el):
    # ambil <origin xyz=".." rpy=".."> sebuah joint, jadikan matriks 4x4
    origin = joint_el.find('origin')
    xyz = _floats(None if origin is None else origin.get('xyz'), '0 0 0')
    rpy = _floats(None if origin is None else origin.get('rpy'), '0 0 0')
    T = translation(xyz)
    T[:3, :3] = rpy_to_matrix(*rpy)
    return T


def load_chain(urdf_xml, base_link=BASE_LINK, tip_link=TIP_LINK):
    """Bangun KinematicChain dari teks URDF (sudah diproses xacro)."""
    robot = ET.fromstring(urdf_xml)
    # hanya <joint> anak langsung <robot>; <ros2_control> juga punya tag <joint>
    joint_of_child = {j.find('child').get('link'): j for j in robot.findall('joint')}

    # Langkah 1: telusuri dari link ujung (TCP) mundur ke base_link,
    # lalu balik urutannya supaya menjadi base -> TCP.
    path = []
    link = tip_link
    while link != base_link:
        if link not in joint_of_child:
            raise ValueError(f'link {tip_link!r} tidak terhubung ke {base_link!r}')
        path.append(joint_of_child[link])
        link = path[-1].find('parent').get('link')
    path.reverse()

    # Langkah 2: gabungkan joint fixed ke dalam origin joint putar berikutnya.
    # Contoh: base_link -(fixed)-> servo1 -(base)-> ... menjadi satu origin untuk "base".
    joints = []
    pending = np.eye(4)  # gabungan transformasi sejak joint putar sebelumnya
    for el in path:
        pending = pending @ _origin(el)
        name, kind = el.get('name'), el.get('type')
        if kind == 'fixed':
            continue  # joint fixed hanya menambah transformasi konstan
        # joint prismatic / mimic belum didukung; tambahkan di sini jika diperlukan
        if kind not in ('revolute', 'continuous') or el.find('mimic') is not None:
            raise ValueError(f'joint {name!r} bertipe {kind!r} belum didukung')
        axis_el = el.find('axis')
        axis = _floats(None if axis_el is None else axis_el.get('xyz'), '1 0 0')
        limit = el.find('limit')
        # joint continuous atau tanpa <limit> dianggap bebas berputar
        if kind == 'continuous' or limit is None:
            lower, upper = -np.inf, np.inf
        else:
            lower, upper = float(limit.get('lower', 0)), float(limit.get('upper', 0))
        # sumbu dinormalkan menjadi vektor satuan (panjang 1)
        joints.append(ArmJoint(name, pending, axis / np.linalg.norm(axis), lower, upper))
        pending = np.eye(4)
    # sisa transformasi setelah joint putar terakhir = joint terakhir -> TCP
    return KinematicChain(tuple(joints), pending, base_link, tip_link)


def joint_limits(urdf_xml, names):
    """Batas bawah dan atas (rad) joint-joint bernama names, berurutan sesuai names."""
    # dipakai teleop untuk joint di luar rantai kinematik (misalnya gripper_servo)
    robot = ET.fromstring(urdf_xml)
    joints = {j.get('name'): j for j in robot.findall('joint')}
    lower, upper = [], []
    for name in names:
        if name not in joints:
            raise ValueError(f'joint {name!r} tidak ada di URDF')
        limit = joints[name].find('limit')
        if joints[name].get('type') == 'continuous' or limit is None:
            lower.append(-np.inf)
            upper.append(np.inf)
        else:
            lower.append(float(limit.get('lower', 0)))
            upper.append(float(limit.get('upper', 0)))
    return np.array(lower), np.array(upper)


def load_robot_urdf():
    """Teks URDF robot (hasil xacro) dari paket robotic_arm_pjbl_description."""
    # cari folder share paket, lalu jalankan xacro untuk menghasilkan URDF lengkap
    path = os.path.join(get_package_share_directory(DESCRIPTION_PKG), URDF_XACRO)
    return xacro.process_file(path).toxml()


def load_robot_chain(base_link=BASE_LINK, tip_link=TIP_LINK):
    """Muat rantai kinematik robot dari paket robotic_arm_pjbl_description."""
    # fungsi utama yang dipakai program lain: chain = load_robot_chain()
    return load_chain(load_robot_urdf(), base_link, tip_link)
