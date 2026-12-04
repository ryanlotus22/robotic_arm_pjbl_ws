"""Uji FK, IK, dan pembuat sequence pick and place dengan model URDF robot."""

import numpy as np
import pytest
from robotic_arm_pjbl_ui.planner import PlanError, Planner

HOME = [0.0, 76.0, 111.5, 0.0]
PICK = [-180.0, 100.0, 20.0]
PLACE = [-180.0, -100.0, 20.0]


@pytest.fixture(scope='module')
def planner():
    return Planner()


def test_robot_info(planner):
    info = planner.robot_info()
    assert [j['name'] for j in info['joints']] == [
        'base', 'shoulder', 'elbow', 'wrist', 'gripper_servo']
    assert info['tcp_link'] == 'gripper_tcp'
    assert info['presets'][0]['id'] == 'awal'
    # posisi awal dibaca dari initial_value ros2_control di URDF
    awal = info['presets'][0]['joints_deg']
    np.testing.assert_allclose(awal, planner.initial_deg[:4], atol=0.01)


@pytest.mark.parametrize('q', [
    [30, 80, 100, 20], [150, 60, 120, 40], [120, 45, 140, 60], HOME,
])
def test_fk_ik_roundtrip(planner, q):
    fk = planner.fk(q)
    ik = planner.ik(fk['tcp_mm'], pitch_deg=fk['pitch_deg'], seed_deg=[90, 90, 90, 90])
    assert ik['success'], ik['message']
    assert ik['position_error_mm'] < 1.0
    np.testing.assert_allclose(planner.fk(ik['joints_deg'])['tcp_mm'], fk['tcp_mm'], atol=1.0)
    assert abs(ik['pitch_deg'] - fk['pitch_deg']) < 0.5


def test_ik_free_pitch(planner):
    ik = planner.ik([-180, 0, 60])
    assert ik['success'], ik['message']
    np.testing.assert_allclose(ik['tcp_mm'], [-180, 0, 60], atol=1.0)


def test_ik_unreachable(planner):
    ik = planner.ik([1000, 0, 0])
    assert not ik['success']
    assert 'Tidak terjangkau' in ik['message']


def test_ik_jog_rejects_jump(planner):
    ik = planner.ik([-180, 0, 60], seed_deg=HOME, max_jump_deg=1.0)
    assert not ik['success']
    assert 'melompat' in ik['message']


def test_pick_place_steps(planner):
    params = {'pick_mm': PICK, 'place_mm': PLACE, 'approach_mm': 60, 'home_deg': HOME}
    steps = planner.pick_place(params, {'gripper_open_deg': 32.0, 'gripper_close_deg': 0.0})
    assert [s['type'] for s in steps] == ['move'] * 3 + ['gripper'] + ['move'] * 3 + [
        'gripper'] + ['move'] * 2
    expected = {
        'Di atas benda': [-180, 100, 80], 'Turun ke benda': PICK, 'Angkat benda': [-180, 100, 80],
        'Di atas tujuan': [-180, -100, 80], 'Turun ke tujuan': PLACE,
        'Naik dari tujuan': [-180, -100, 80],
    }
    for step in steps:
        if step['label'] in expected:
            tcp = planner.fk(step['joints_deg'])['tcp_mm']
            np.testing.assert_allclose(tcp, expected[step['label']], atol=1.0)
    by_label = {s['label']: s for s in steps}
    assert by_label['Jepit benda']['value_deg'] == 0.0
    assert by_label['Lepas benda']['value_deg'] == 32.0
    assert by_label['Angkat benda']['joints_deg'][4] == 0.0  # gripper tetap menjepit
    assert by_label['Turun ke benda']['joints_deg'][4] == 32.0  # gripper terbuka saat turun
    assert steps[0]['joints_deg'][:4] == steps[-1]['joints_deg'][:4] == HOME


def test_pick_place_without_home(planner):
    steps = planner.pick_place({'pick_mm': PICK, 'place_mm': PLACE, 'home_deg': None}, {})
    assert len(steps) == 8
    assert steps[0]['label'] == 'Di atas benda'


def test_pick_place_below_floor(planner):
    with pytest.raises(PlanError, match='batas Z'):
        planner.pick_place({'pick_mm': [-180, 100, -10], 'place_mm': PLACE}, {}, z_min_mm=0.0)


def test_pick_place_unreachable(planner):
    with pytest.raises(PlanError, match='tidak terjangkau'):
        planner.pick_place({'pick_mm': [-600, 0, 20], 'place_mm': PLACE}, {})


@pytest.mark.parametrize('params', [
    {'pick_mm': [1, 2], 'place_mm': PLACE},
    {'pick_mm': 'abc', 'place_mm': PLACE},
    {'pick_mm': PICK, 'place_mm': PLACE, 'approach_mm': 'x'},
    {'pick_mm': PICK, 'place_mm': PLACE, 'grip_open_deg': 'x'},
    {'pick_mm': PICK, 'place_mm': PLACE, 'home_deg': [1, 2]},
])
def test_pick_place_bad_input(planner, params):
    with pytest.raises(PlanError):
        planner.pick_place(params, {})
