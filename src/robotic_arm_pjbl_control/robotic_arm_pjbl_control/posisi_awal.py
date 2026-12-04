"""
Baca dan simpan posisi awal robot: nilai init tiap joint di ros2_control.xacro.

Posisi awal dipakai setiap robot dijalankan: simulasi mulai di posisi ini, robot asli
bergerak ke posisi ini begitu terhubung. Teleop slider memakai modul ini untuk tombol
"Simpan sebagai posisi awal" dan "Ke posisi awal".
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory

XACRO_PACKAGE = 'robotic_arm_pjbl_description'
XACRO_FILE = os.path.join('urdf', 'ros2_control.xacro')


def lokasi_xacro():
    """
    Path file ros2_control.xacro yang asli.

    Workspace di-build dengan --symlink-install, jadi file di folder install hanya link ke
    file di folder src; realpath mengikuti link itu supaya yang diubah file di src.
    """
    share = get_package_share_directory(XACRO_PACKAGE)
    return os.path.realpath(os.path.join(share, XACRO_FILE))


def _pola(joint):
    """Regex atribut init dari baris <xacro:ctrl_joint name="joint" ... init="..."/>."""
    return re.compile(r'(<xacro:ctrl_joint\s+name="' + re.escape(joint)
                      + r'"[^>]*?\binit=")([^"]*)(")')


def baca_teks_posisi_awal(teks, joints):
    """Nilai init (radian) tiap joint dari teks xacro, urut sesuai joints."""
    hasil = []
    for joint in joints:
        cocok = _pola(joint).findall(teks)
        if len(cocok) != 1:
            raise ValueError(f'init joint "{joint}" tidak ditemukan tepat satu kali di xacro')
        hasil.append(float(cocok[0][1]))
    return hasil


def ubah_teks_posisi_awal(teks, joints, q):
    """Ganti nilai init tiap joint di teks xacro dengan q (radian). Mengembalikan teks baru."""
    if len(joints) != len(q):
        raise ValueError('jumlah joint dan jumlah sudut harus sama')
    for joint, nilai in zip(joints, q):
        pola = _pola(joint)
        if len(pola.findall(teks)) != 1:
            raise ValueError(f'init joint "{joint}" tidak ditemukan tepat satu kali di xacro')
        angka = f'{float(nilai) + 0.0:.4f}'  # + 0.0: hindari "-0.0000"
        teks = pola.sub(lambda m, angka=angka: m.group(1) + angka + m.group(3), teks)
    return teks


def baca_posisi_awal(joints, path=None):
    """Posisi awal (radian, urut joints) dari ros2_control.xacro."""
    with open(path or lokasi_xacro(), encoding='utf-8') as f:
        return baca_teks_posisi_awal(f.read(), joints)


def simpan_posisi_awal(joints, q, path=None):
    """Tulis q (radian, urut joints) sebagai posisi awal di ros2_control.xacro; kembalikan path."""
    path = path or lokasi_xacro()
    with open(path, encoding='utf-8') as f:
        baru = ubah_teks_posisi_awal(f.read(), joints, q)
    # tulis ke file sementara dulu, lalu ganti sekaligus: file tidak rusak jika gagal di tengah
    folder = os.path.dirname(path)
    fd, sementara = tempfile.mkstemp(dir=folder, prefix='.ros2_control.', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(baru)
        os.chmod(sementara, os.stat(path).st_mode & 0o777)
        os.replace(sementara, path)
    except BaseException:
        if os.path.exists(sementara):
            os.remove(sementara)
        raise
    return path
