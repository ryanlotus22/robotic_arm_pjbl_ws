"""Uji penyimpanan posisi, sequence, dan pengaturan panel operator (tanpa ROS)."""

import json
import os

import pytest
from robotic_arm_pjbl_ui.store import Store, StoreError

# Batas joint (derajat) sama dengan URDF: J1-J4 0..180, gripper 0..32.86
LOWER = [0.0, 0.0, 0.0, 0.0, 0.0]
UPPER = [180.0, 180.0, 180.0, 180.0, 32.86]


def make_store(path, logs=None):
    def log(level, text):
        if logs is not None:
            logs.append((level, text))
    return Store(str(path), LOWER, UPPER, log=log)


def test_position_saved_and_reloaded(tmp_path):
    store = make_store(tmp_path)
    pos = store.add_position({'name': '  Ambil   benda ', 'joints_deg': [10, 20, 30, 40, 5]})
    assert pos['name'] == 'Ambil benda'
    assert pos['joints_deg'] == [10.0, 20.0, 30.0, 40.0, 5.0]
    assert make_store(tmp_path).positions() == [pos]
    assert not os.path.exists(tmp_path / 'positions.json.tmp')


def test_joints_clamped_to_limits(tmp_path):
    pos = make_store(tmp_path).add_position({'name': 'x', 'joints_deg': [-10, 200, 90, 90, 50]})
    assert pos['joints_deg'] == [0.0, 180.0, 90.0, 90.0, 32.86]


@pytest.mark.parametrize('joints', [
    None, [1, 2, 3], [1, 2, 3, 4, 'a'], [1, 2, 3, 4, float('nan')], [True, 2, 3, 4, 5],
])
def test_invalid_joints_rejected(tmp_path, joints):
    store = make_store(tmp_path)
    with pytest.raises(StoreError):
        store.add_position({'name': 'x', 'joints_deg': joints})
    assert store.positions() == []


def test_sequence_steps_cleaned(tmp_path):
    seq = make_store(tmp_path).add_sequence({'name': 'Uji', 'loops': 3, 'steps': [
        {'type': 'move', 'label': 'Atas', 'joints_deg': [90, 90, 90, 90, 0]},
        {'type': 'move', 'joints_deg': [90, 90, 90, 90, 0], 'duration_s': '2.5'},
        {'type': 'gripper', 'value_deg': 99},
        {'type': 'wait', 'duration_s': 1000},
    ]})
    move, timed, grip, wait = seq['steps']
    assert move['label'] == 'Atas'
    assert move['duration_s'] is None  # otomatis dari batas kecepatan
    assert timed == {'type': 'move', 'label': 'Gerak',
                     'joints_deg': [90.0, 90.0, 90.0, 90.0, 0.0], 'duration_s': 2.5}
    assert grip == {'type': 'gripper', 'label': 'Gripper', 'value_deg': 32.86, 'duration_s': 1.0}
    assert wait['duration_s'] == 600.0
    assert seq['loops'] == 3


@pytest.mark.parametrize('steps', [
    [{'type': 'lompat'}], [{'type': 'move', 'joints_deg': [1, 2]}], 'bukan daftar',
])
def test_invalid_sequence_rejected(tmp_path, steps):
    store = make_store(tmp_path)
    with pytest.raises(StoreError):
        store.add_sequence({'name': 'x', 'steps': steps})
    assert store.sequences() == []


def test_update_sequence_keeps_identity(tmp_path):
    store = make_store(tmp_path)
    seq = store.add_sequence({'name': 'Lama', 'steps': []})
    new = store.update_sequence(seq['id'], {'name': 'Baru', 'loops': 0, 'id': 'lain',
                                            'steps': [{'type': 'wait'}]})
    assert new['id'] == seq['id']
    assert new['created'] == seq['created']
    assert (new['name'], new['loops'], len(new['steps'])) == ('Baru', 0, 1)
    assert make_store(tmp_path).sequence(seq['id']) == new


def test_delete_and_missing(tmp_path):
    store = make_store(tmp_path)
    pos = store.add_position({'name': 'a', 'joints_deg': [0, 0, 0, 0, 0]})
    store.delete_position(pos['id'])
    assert store.positions() == []
    with pytest.raises(StoreError):
        store.delete_position(pos['id'])
    with pytest.raises(StoreError):
        store.sequence('seq_tidakada')


def test_corrupt_file_backed_up(tmp_path):
    (tmp_path / 'sequences.json').write_text('{rusak', encoding='utf-8')
    logs = []
    store = make_store(tmp_path, logs)
    assert store.sequences() == []
    assert any(level == 'error' for level, _ in logs)
    backups = [name for name in os.listdir(tmp_path) if name.startswith('sequences.json.rusak-')]
    assert len(backups) == 1


def test_invalid_item_in_file_skipped(tmp_path):
    data = {'version': 1, 'positions': [
        {'id': 'pos_baik', 'name': 'Baik', 'joints_deg': [1, 2, 3, 4, 5]},
        {'id': 'pos_buruk', 'name': 'Buruk', 'joints_deg': [1, 2]},
    ]}
    (tmp_path / 'positions.json').write_text(json.dumps(data), encoding='utf-8')
    logs = []
    store = make_store(tmp_path, logs)
    assert [p['id'] for p in store.positions()] == ['pos_baik']
    assert any(level == 'warn' for level, _ in logs)


def test_settings_clamped_and_saved(tmp_path):
    store = make_store(tmp_path)
    assert store.settings()['gripper_open_deg'] == 32.0
    out = store.update_settings({'gripper_open_deg': 90, 'z_min_mm': -1000,
                                 'max_speed_deg_s': 1000, 'lain': 1})
    assert out['gripper_open_deg'] == 32.86  # dibatasi batas joint gripper
    assert out['z_min_mm'] == -200.0
    assert out['max_speed_deg_s'] == 229.0
    assert 'lain' not in out
    assert make_store(tmp_path).settings() == out
    with pytest.raises(StoreError):
        store.update_settings({'z_min_mm': 'abc'})
    assert store.settings() == out
