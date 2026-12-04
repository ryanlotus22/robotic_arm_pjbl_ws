"""
Perhitungan untuk panel operator, memakai paket robotic_arm_pjbl_kinematics.

Panel bekerja dalam DERAJAT dan MILIMETER; modul ini mengubahnya ke radian/meter
untuk FK dan IK, lalu mengembalikan hasilnya dalam satuan panel. Di sini juga ada
pembuat sequence pick and place dari dua titik (ambil dan taruh).
"""

import math
import xml.etree.ElementTree as ET

import numpy as np
from robotic_arm_pjbl_control.arm_interface import ARM_JOINTS, JOINTS
from robotic_arm_pjbl_kinematics import (forward_kinematics, inverse_kinematics, joint_frames,
                                         joint_limits, load_chain, load_robot_urdf, tcp_pitch)

# Keterangan tiap joint untuk tampilan panel (urutan sama dengan JOINTS).
JOINT_INFO = (
    {'name': 'base', 'label': 'Base', 'code': 'J1', 'servo': 'MG996R'},
    {'name': 'shoulder', 'label': 'Shoulder', 'code': 'J2', 'servo': 'MG996R'},
    {'name': 'elbow', 'label': 'Elbow', 'code': 'J3', 'servo': 'MG90S'},
    {'name': 'wrist', 'label': 'Wrist', 'code': 'J4', 'servo': 'MG90S'},
    {'name': 'gripper_servo', 'label': 'Gripper', 'code': 'G', 'servo': 'SG90'},
)

# Pose cepat bawaan (hanya 4 joint lengan, gripper tidak diubah).
# 'awal' diisi dari nilai init ros2_control (posisi robot saat baru terhubung).
FIXED_PRESETS = (
    {'id': 'tegak', 'name': 'Tegak (90°)', 'joints_deg': [90.0, 90.0, 90.0, 90.0]},
    {'id': 'nol', 'name': 'Nol (semua 0°)', 'joints_deg': [0.0, 0.0, 0.0, 0.0]},
)

IK_ATTEMPTS = 20            # percobaan IK untuk perhitungan biasa
JOG_MAX_JUMP_DEG = 28.6     # 0.5 rad, sama dengan teleop keyboard: tolak IK yang melompat
APPROACH_RANGE_MM = (5.0, 250.0)
PITCH_RANGE_DEG = (-90.0, 90.0)


class PlanError(ValueError):
    """Perhitungan tidak bisa dilakukan (pesan untuk operator)."""


def _vec3(value, what):
    try:
        out = np.array([float(v) for v in value], dtype=float)
    except (TypeError, ValueError):
        raise PlanError(f'{what} harus berisi 3 angka (x, y, z dalam mm)') from None
    if out.shape != (3,) or not np.all(np.isfinite(out)):
        raise PlanError(f'{what} harus berisi 3 angka (x, y, z dalam mm)')
    return out


def _optional_pitch(value):
    if value is None or value == '':
        return None
    try:
        pitch = float(value)
    except (TypeError, ValueError):
        raise PlanError('pitch harus berupa angka (derajat)') from None
    if not math.isfinite(pitch):
        raise PlanError('pitch harus berupa angka (derajat)')
    return min(max(pitch, PITCH_RANGE_DEG[0]), PITCH_RANGE_DEG[1])


def _fmt_mm(p):
    return '(' + ', '.join(f'{v:.0f}' for v in p) + ') mm'


class Planner:
    """FK, IK, dan pembuat sequence dari model URDF robot."""

    def __init__(self, urdf_xml=None):
        self.urdf = urdf_xml or load_robot_urdf()
        self.chain = load_chain(self.urdf)
        if self.chain.joint_names != list(JOINTS[:ARM_JOINTS]):
            raise RuntimeError(f'urutan joint kinematika {self.chain.joint_names} != {JOINTS}')
        lower, upper = joint_limits(self.urdf, JOINTS)
        self.lower_deg = np.degrees(lower)
        self.upper_deg = np.degrees(upper)
        self.initial_deg = np.array(self._initial_positions())

    def _initial_positions(self):
        """Posisi awal tiap joint (derajat) dari <param name="initial_value"> ros2_control."""
        init = {}
        for joint in ET.fromstring(self.urdf).findall('ros2_control/joint'):
            for state in joint.findall('state_interface'):
                if state.get('name') != 'position':
                    continue
                for param in state.findall('param'):
                    if param.get('name') == 'initial_value':
                        try:
                            init[joint.get('name')] = float(param.text)
                        except (TypeError, ValueError):
                            pass
        return [math.degrees(init.get(name, 0.0)) for name in JOINTS]

    # ------------------------------------------------------------------ info
    def robot_info(self):
        """Keterangan robot untuk panel: joint, batas, pose cepat, dan URDF."""
        joints = []
        for info, lower, upper, init in zip(JOINT_INFO, self.lower_deg, self.upper_deg,
                                            self.initial_deg):
            joints.append({**info, 'lower_deg': round(float(lower), 3),
                           'upper_deg': round(float(upper), 3),
                           'initial_deg': round(float(init), 3)})
        presets = [{'id': 'awal', 'name': 'Posisi awal',
                    'joints_deg': [round(float(v), 3) for v in self.initial_deg[:ARM_JOINTS]]}]
        presets += [dict(p) for p in FIXED_PRESETS]
        return {'joints': joints, 'arm_joints': ARM_JOINTS, 'presets': presets,
                'base_link': self.chain.base_link, 'tcp_link': self.chain.tip_link,
                'urdf': self.urdf}

    def clip_deg(self, q_deg):
        q = np.asarray(q_deg, dtype=float)
        return np.clip(q, self.lower_deg[:len(q)], self.upper_deg[:len(q)])

    # -------------------------------------------------------------------- FK
    def fk(self, q_deg):
        """Forward kinematics: sudut (derajat, 4 atau 5 joint) -> TCP (mm) dan pitch (derajat)."""
        q = np.radians(np.asarray(q_deg, dtype=float)[:ARM_JOINTS])
        frames = joint_frames(self.chain, q)
        T = frames[-1]
        matrix = T.copy()
        matrix[:3, 3] *= 1000.0
        return {
            'tcp_mm': [round(float(v), 3) for v in T[:3, 3] * 1000.0],
            'pitch_deg': round(math.degrees(tcp_pitch(T)), 3),
            'matrix': [[round(float(v), 5) for v in row] for row in matrix],
            'lowest_mm': round(float(min(F[2, 3] for F in frames)) * 1000.0, 3),
        }

    def lowest_mm(self, q_deg):
        """Titik terendah (mm) di antara frame joint dan TCP, untuk cek batas Z / lantai."""
        q = np.radians(np.asarray(q_deg, dtype=float)[:ARM_JOINTS])
        return float(min(F[2, 3] for F in joint_frames(self.chain, q))) * 1000.0

    # -------------------------------------------------------------------- IK
    def ik(self, xyz_mm, pitch_deg=None, seed_deg=None, attempts=IK_ATTEMPTS,
           max_jump_deg=None):
        """
        Inverse kinematics: posisi TCP (mm) [+ pitch derajat] -> sudut 4 joint (derajat).

        max_jump_deg: jika diisi (dipakai saat jog), solusi yang membuat salah satu joint
        berubah lebih dari nilai ini dibanding seed dianggap gagal.
        """
        target = _vec3(xyz_mm, 'target') / 1000.0
        pitch = _optional_pitch(pitch_deg)
        seed = None
        if seed_deg is not None:
            seed = self.clip_deg(np.asarray(seed_deg, dtype=float)[:ARM_JOINTS])
        result = inverse_kinematics(
            self.chain, target, pitch=None if pitch is None else math.radians(pitch),
            q_seed=None if seed is None else np.radians(seed), attempts=max(1, int(attempts)))
        q_deg = np.degrees(result.q)
        T = forward_kinematics(self.chain, result.q)
        ok = bool(result.success)
        if ok:
            message = 'IK berhasil'
        elif pitch is not None:
            message = 'Tidak terjangkau dengan pitch ini (coba pitch bebas atau titik lain)'
        else:
            message = 'Tidak terjangkau (di luar jangkauan atau batas joint)'
        if ok and max_jump_deg is not None and seed is not None:
            jump = float(np.max(np.abs(q_deg - seed)))
            if jump > max_jump_deg:
                ok = False
                message = f'Solusi IK melompat {jump:.0f}°, gerakan dibatalkan (perkecil step)'
        return {
            'success': ok,
            'message': message,
            'joints_deg': [round(float(v), 3) for v in q_deg],
            'tcp_mm': [round(float(v), 3) for v in T[:3, 3] * 1000.0],
            'pitch_deg': round(math.degrees(tcp_pitch(T)), 3),
            'position_error_mm': round(result.position_error * 1000.0, 4),
            'pitch_error_deg': round(math.degrees(result.pitch_error), 4),
            'iterations': int(result.iterations),
            'lowest_mm': round(self.lowest_mm(q_deg), 3),
        }

    # -------------------------------------------------------- pick and place
    def pick_place(self, params, settings, z_min_mm=0.0):
        """
        Susun langkah sequence pick and place dari titik ambil dan titik taruh.

        params: pick_mm [x,y,z], place_mm [x,y,z], approach_mm (tinggi pendekatan di atas
        titik), pitch_deg (None = bebas), grip_open_deg, grip_close_deg,
        home_deg (4 sudut, atau None jika tanpa posisi awal/akhir).
        Mengembalikan list langkah (format sequence panel). PlanError jika ada titik yang
        tidak terjangkau.
        """
        pick = _vec3(params.get('pick_mm'), 'titik ambil')
        place = _vec3(params.get('place_mm'), 'titik taruh')
        try:
            approach = float(params.get('approach_mm', 60.0))
        except (TypeError, ValueError):
            raise PlanError('tinggi pendekatan harus berupa angka (mm)') from None
        if not math.isfinite(approach):
            raise PlanError('tinggi pendekatan harus berupa angka (mm)')
        approach = min(max(approach, APPROACH_RANGE_MM[0]), APPROACH_RANGE_MM[1])
        pitch = _optional_pitch(params.get('pitch_deg'))
        grip_lo, grip_hi = float(self.lower_deg[-1]), float(self.upper_deg[-1])

        def grip(key, fallback):
            value = params.get(key)
            value = fallback if value is None or value == '' else value
            try:
                value = float(value)
            except (TypeError, ValueError):
                raise PlanError('sudut gripper harus berupa angka') from None
            return round(min(max(value, grip_lo), grip_hi), 3)

        grip_open = grip('grip_open_deg', settings.get('gripper_open_deg', grip_hi))
        grip_close = grip('grip_close_deg', settings.get('gripper_close_deg', grip_lo))

        home = params.get('home_deg')
        if home is not None:
            try:
                home = self.clip_deg([float(v) for v in home][:ARM_JOINTS])
            except (TypeError, ValueError):
                raise PlanError('posisi awal harus berisi 4 sudut') from None
            if home.shape != (ARM_JOINTS,):
                raise PlanError('posisi awal harus berisi 4 sudut')

        up = np.array([0.0, 0.0, approach])
        plan = [
            ('move', 'Di atas benda', pick + up, grip_open),
            ('move', 'Turun ke benda', pick, grip_open),
            ('gripper', 'Jepit benda', None, grip_close),
            ('move', 'Angkat benda', pick + up, grip_close),
            ('move', 'Di atas tujuan', place + up, grip_close),
            ('move', 'Turun ke tujuan', place, grip_close),
            ('gripper', 'Lepas benda', None, grip_open),
            ('move', 'Naik dari tujuan', place + up, grip_open),
        ]
        seed = home if home is not None else self.initial_deg[:ARM_JOINTS]
        steps = []
        if home is not None:
            steps.append(self._move_step('Posisi awal', home, grip_open))
        for kind, label, point, gripper in plan:
            if kind == 'gripper':
                steps.append({'type': 'gripper', 'label': label, 'value_deg': gripper,
                              'duration_s': 1.0})
                continue
            if point[2] < z_min_mm:
                raise PlanError(f'"{label}" {_fmt_mm(point)} di bawah batas Z minimum '
                                f'({z_min_mm:.0f} mm)')
            result = self.ik(point, pitch, seed)
            if not result['success']:
                reason = result['message']
                raise PlanError(f'"{label}" {_fmt_mm(point)} tidak terjangkau: {reason}')
            if result['lowest_mm'] < z_min_mm - 0.5:
                raise PlanError(f'"{label}": bagian lengan turun di bawah batas Z minimum')
            seed = np.array(result['joints_deg'])
            steps.append(self._move_step(label, seed, gripper))
        if home is not None:
            steps.append(self._move_step('Kembali ke posisi awal', home, grip_open))
        return steps

    @staticmethod
    def _move_step(label, arm_deg, gripper_deg):
        joints = [round(float(v), 3) for v in arm_deg] + [round(float(gripper_deg), 3)]
        return {'type': 'move', 'label': label, 'joints_deg': joints, 'duration_s': None}
