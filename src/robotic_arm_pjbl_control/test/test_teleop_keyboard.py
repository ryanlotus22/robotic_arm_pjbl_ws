"""Uji logika teleop keyboard (tanpa ROS dan tanpa terminal)."""

import numpy as np
import pytest
from robotic_arm_pjbl_control.arm_interface import JOINTS
from robotic_arm_pjbl_control.teleop_keyboard import KeyboardTeleop, MAX_LEAD
from robotic_arm_pjbl_kinematics import (forward_kinematics, joint_limits, load_robot_chain,
                                         load_robot_urdf, tcp_pitch)

START = np.radians([90.0, 45.0, 30.0, 10.0, 10.0])


@pytest.fixture(scope='module')
def chain():
    return load_robot_chain()


@pytest.fixture
def teleop(chain):
    lower, upper = joint_limits(load_robot_urdf(), JOINTS)
    return KeyboardTeleop(chain, lower, upper)


def press(teleop, key, times=1):
    """Tekan tombol berulang; robot dianggap langsung sampai ke target."""
    results = []
    for _ in range(times):
        measured = START if teleop.target is None else teleop.target
        results.append(teleop.handle_key(key, measured))
    return results


def test_no_joint_states_no_motion(teleop):
    send, message = teleop.handle_key('q', None)
    assert not send and teleop.target is None and 'joint_states' in message


def test_joint_keys_step_each_joint(teleop):
    for row, (plus, minus) in enumerate(('qa', 'ws', 'ed', 'rf', 'tg')):
        before = START.copy() if teleop.target is None else teleop.target.copy()
        assert press(teleop, plus)[0][0]
        expected = before.copy()
        expected[row] += np.radians(5.0)
        np.testing.assert_allclose(teleop.target, expected)
        assert press(teleop, minus)[0][0]
        np.testing.assert_allclose(teleop.target, before)


def test_step_size_levels(teleop):
    press(teleop, '+')
    press(teleop, 'q')
    np.testing.assert_allclose(teleop.target[0] - START[0], np.radians(10.0))
    press(teleop, '-', times=10)  # tidak boleh di bawah level terkecil
    press(teleop, 'q')
    np.testing.assert_allclose(teleop.target[0] - START[0], np.radians(11.0))


def test_joint_limit_is_respected(teleop):
    lower_limit = np.zeros(len(JOINTS))
    send, message = teleop.handle_key('a', lower_limit)
    assert not send and 'batas' in message
    np.testing.assert_allclose(teleop.target, lower_limit)


def test_target_cannot_run_far_ahead_of_robot(teleop):
    """Robot tidak bergerak: tombol yang ditahan tidak menumpuk target tanpa batas."""
    sends = [teleop.handle_key('q', START)[0] for _ in range(30)]
    assert sends[0] and not all(sends)
    assert np.max(np.abs(teleop.target - START)) <= MAX_LEAD + 1e-9
    send, _ = teleop.handle_key('a', START)  # arah balik (mendekati robot) tetap diterima
    assert send


def test_home_and_stop(teleop):
    send, _ = teleop.handle_key('h', START)
    assert send
    np.testing.assert_allclose(teleop.target, np.zeros(len(JOINTS)))
    send, _ = teleop.handle_key(' ', START)
    assert send
    np.testing.assert_allclose(teleop.target, START)


@pytest.mark.parametrize('key, axis, sign', [
    ('q', 0, 1), ('a', 0, -1), ('w', 1, 1), ('s', 1, -1), ('e', 2, 1), ('d', 2, -1)])
@pytest.mark.parametrize('lock_pitch', [True, False])
def test_cartesian_moves_tcp_along_axis(teleop, chain, key, axis, sign, lock_pitch):
    press(teleop, 'm')
    if lock_pitch:
        press(teleop, 'p')
    assert teleop.lock_pitch == lock_pitch
    T0 = forward_kinematics(chain, START[:4])
    results = press(teleop, key, times=4)
    assert all(send for send, _ in results), results
    T1 = forward_kinematics(chain, teleop.target[:4])
    expected = np.zeros(3)
    expected[axis] = sign * 0.020  # 4 x 5 mm
    np.testing.assert_allclose(T1[:3, 3] - T0[:3, 3], expected, atol=2e-4)
    if lock_pitch:
        assert abs(tcp_pitch(T1) - tcp_pitch(T0)) < np.radians(0.2)
    assert teleop.target[4] == START[4]  # gripper tidak ikut berubah


def test_free_pitch_reaches_further_than_locked_pitch(chain):
    lower, upper = joint_limits(load_robot_urdf(), JOINTS)
    reach = {}
    for lock_pitch in (True, False):
        teleop = KeyboardTeleop(chain, lower, upper)
        press(teleop, 'm')
        if lock_pitch:
            press(teleop, 'p')
        reach[lock_pitch] = sum(send for send, _ in press(teleop, 'd', times=60))
    assert reach[False] > reach[True]


def test_cartesian_pitch_keys(teleop, chain):
    press(teleop, 'm')  # r/f mengubah pitch meski pitch tidak dikunci
    T0 = forward_kinematics(chain, START[:4])
    assert all(send for send, _ in press(teleop, 'r', times=2))
    T1 = forward_kinematics(chain, teleop.target[:4])
    np.testing.assert_allclose(T1[:3, 3], T0[:3, 3], atol=2e-4)
    assert tcp_pitch(T1) - tcp_pitch(T0) == pytest.approx(np.radians(10.0), abs=np.radians(0.2))


def test_cartesian_unreachable_target_is_rejected(teleop):
    press(teleop, 'm')
    results = press(teleop, 'e', times=60)  # naik 5 mm terus sampai di luar jangkauan
    failures = [message for send, message in results if not send]
    assert failures and all(failures), 'penolakan harus selalu disertai pesan'
    assert any('terjangkau' in message for message in failures)
    assert np.all(teleop.target >= teleop.lower) and np.all(teleop.target <= teleop.upper)
