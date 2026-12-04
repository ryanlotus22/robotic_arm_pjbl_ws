"""Uji baca/simpan posisi awal di ros2_control.xacro (tanpa ROS berjalan)."""

import math
import re

import pytest
from robotic_arm_pjbl_control.arm_interface import JOINTS
from robotic_arm_pjbl_control.posisi_awal import (baca_posisi_awal, baca_teks_posisi_awal,
                                                  lokasi_xacro, simpan_posisi_awal,
                                                  ubah_teks_posisi_awal)

CONTOH = """<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
      <!-- init = posisi awal -->
      <xacro:ctrl_joint name="base"          lower="0.0000" upper="3.1416" init="0.0"/>
      <xacro:ctrl_joint name="shoulder"      lower="0.0000" upper="3.1416" init="1.3265"/>
      <xacro:ctrl_joint name="elbow"         lower="0.0000" upper="3.1416" init="1.9460"/>
      <xacro:ctrl_joint name="wrist"         lower="0.0000" upper="3.1416" init="0.0"/>
      <xacro:ctrl_joint name="gripper_servo" lower="0.0000" upper="0.5735" init="0.0"/>
</robot>
"""


def test_baca_teks():
    assert baca_teks_posisi_awal(CONTOH, JOINTS) == [0.0, 1.3265, 1.946, 0.0, 0.0]


def test_ubah_teks_hanya_mengganti_init():
    q = [math.radians(d) for d in (90, 45, 30, 10, 20)]
    baru = ubah_teks_posisi_awal(CONTOH, JOINTS, q)
    assert baca_teks_posisi_awal(baru, JOINTS) == pytest.approx(q, abs=1e-4)
    # selain angka init, isi file (komentar, batas sudut, spasi) tidak berubah

    def tanpa_init(teks):
        return re.sub(r'init="[^"]*"', 'init=""', teks)
    assert tanpa_init(baru) == tanpa_init(CONTOH)


def test_nol_negatif_ditulis_nol():
    baru = ubah_teks_posisi_awal(CONTOH, JOINTS, [-0.0] * len(JOINTS))
    assert '-0.0000' not in baru


def test_joint_tidak_ada():
    with pytest.raises(ValueError):
        ubah_teks_posisi_awal(CONTOH, ['siku_tidak_ada'], [0.0])
    with pytest.raises(ValueError):
        baca_teks_posisi_awal(CONTOH, ['siku_tidak_ada'])


def test_jumlah_sudut_salah():
    with pytest.raises(ValueError):
        ubah_teks_posisi_awal(CONTOH, JOINTS, [0.0])


def test_simpan_lalu_baca_file(tmp_path):
    path = tmp_path / 'ros2_control.xacro'
    path.write_text(CONTOH, encoding='utf-8')
    q = [0.5, 1.0, 1.5, 2.0, 0.3]
    assert simpan_posisi_awal(JOINTS, q, path=str(path)) == str(path)
    assert baca_posisi_awal(JOINTS, path=str(path)) == pytest.approx(q)
    assert [p.name for p in tmp_path.iterdir()] == ['ros2_control.xacro']  # tanpa sisa file


def test_xacro_asli_terbaca():
    q = baca_posisi_awal(JOINTS, path=lokasi_xacro())
    assert len(q) == len(JOINTS)
