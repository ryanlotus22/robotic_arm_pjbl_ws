"""
Penyimpanan data panel operator: posisi tersimpan, sequence gerakan, dan pengaturan.

Data disimpan sebagai file JSON di folder data (default: <workspace>/data):
    positions.json   posisi tersimpan (teach point)
    sequences.json   sequence gerakan (daftar langkah)
    settings.json    pengaturan panel (kecepatan, sudut gripper, batas Z)
Semua sudut dalam DERAJAT dan jarak dalam MILIMETER supaya mudah dibaca/diubah manual.
File ditulis secara atomik (tulis file sementara lalu rename), jadi tidak rusak
walaupun program mati di tengah penyimpanan.
"""

import copy
import json
import math
import os
import secrets
import threading
import time

FORMAT_VERSION = 1
MAX_NAME = 60
MAX_ITEMS = 1000      # jumlah maksimum posisi / sequence
MAX_STEPS = 500       # jumlah maksimum langkah per sequence
MAX_LOOPS = 10000
DURATION_RANGE = (0.1, 600.0)  # detik, untuk durasi langkah

STEP_TYPES = ('move', 'gripper', 'wait')
DEFAULT_LABEL = {'move': 'Gerak', 'gripper': 'Gripper', 'wait': 'Tunggu'}

# Pengaturan bawaan. Sudut gripper mengikuti model URDF: 0 derajat = jari menutup,
# sudut besar = jari membuka (lihat README paket ini).
DEFAULT_SETTINGS = {
    'max_speed_deg_s': 90.0,
    'gripper_open_deg': 32.0,
    'gripper_close_deg': 0.0,
    'z_min_mm': 0.0,
}
SETTING_RANGE = {
    'max_speed_deg_s': (5.0, 229.0),    # 229 deg/s = 4 rad/s, batas servo MG996R
    'gripper_open_deg': (0.0, 180.0),   # dibatasi lagi oleh batas joint gripper
    'gripper_close_deg': (0.0, 180.0),
    'z_min_mm': (-200.0, 400.0),
}


class StoreError(ValueError):
    """Data dari panel tidak valid (pesan untuk ditampilkan ke operator)."""


def _now():
    return time.strftime('%Y-%m-%dT%H:%M:%S')


def _new_id(prefix):
    return f'{prefix}_{secrets.token_hex(4)}'


def clean_name(value, fallback):
    """Nama satu baris, tanpa spasi berlebih, maksimum MAX_NAME karakter."""
    text = ' '.join(str('' if value is None else value).split())
    return (text or fallback)[:MAX_NAME]


def clean_number(value, what, lower=None, upper=None):
    """Angka float terbatas; dipotong ke [lower, upper] jika diberikan."""
    if isinstance(value, bool):
        raise StoreError(f'{what} harus berupa angka')
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise StoreError(f'{what} harus berupa angka') from None
    if not math.isfinite(number):
        raise StoreError(f'{what} harus berupa angka')
    if lower is not None:
        number = max(lower, number)
    if upper is not None:
        number = min(upper, number)
    return number


def clean_duration(value, what='durasi', allow_auto=False, default=1.0):
    """Durasi langkah (detik). None/'' berarti otomatis jika allow_auto."""
    if value is None or value == '':
        return None if allow_auto else default
    return round(clean_number(value, what, *DURATION_RANGE), 3)


class Store:
    """Data posisi, sequence, dan pengaturan; aman dipakai dari banyak thread."""

    def __init__(self, data_dir, lower_deg, upper_deg, log=None):
        self.data_dir = data_dir
        self.lower = [float(v) for v in lower_deg]
        self.upper = [float(v) for v in upper_deg]
        self._log = log or (lambda level, text: None)
        self._lock = threading.Lock()
        os.makedirs(data_dir, exist_ok=True)
        self._positions = self._load_list('positions.json', 'positions')
        self._sequences = self._load_list('sequences.json', 'sequences')
        self._settings = dict(DEFAULT_SETTINGS)
        stored = self._load_json('settings.json')
        if isinstance(stored, dict):
            try:
                self._settings.update(self._clean_settings(stored.get('settings', stored)))
            except StoreError as error:
                self._log('warn', f'settings.json diabaikan: {error}')

    # ------------------------------------------------------------------ file
    def _path(self, name):
        return os.path.join(self.data_dir, name)

    def _load_json(self, name):
        path = self._path(name)
        if not os.path.exists(path):
            return None
        try:
            with open(path, encoding='utf-8') as f:
                return json.load(f)
        except (OSError, ValueError) as error:
            stamp = time.strftime('%Y%m%d-%H%M%S')
            backup = f'{path}.rusak-{stamp}'
            try:
                os.replace(path, backup)
            except OSError:
                backup = '(gagal dibuat)'
            self._log('error', f'{name} tidak bisa dibaca ({error}); disalin ke {backup}')
            return None

    def _load_list(self, name, key):
        data = self._load_json(name)
        items = data.get(key, []) if isinstance(data, dict) else []
        clean = []
        for item in items if isinstance(items, list) else []:
            try:
                if key == 'positions':
                    clean.append(self._clean_position(item, keep_meta=True))
                else:
                    clean.append(self._clean_sequence(item, keep_meta=True))
            except StoreError as error:
                self._log('warn', f'{name}: satu data diabaikan ({error})')
        return clean[:MAX_ITEMS]

    def _save(self, name, key, value):
        path = self._path(name)
        tmp = f'{path}.tmp'
        payload = {'version': FORMAT_VERSION, 'satuan': 'derajat, milimeter, detik', key: value}
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(payload, f, indent=2, ensure_ascii=False)
            f.write('\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)

    # ------------------------------------------------------------ validation
    def clean_joints(self, values, what='sudut joint'):
        """5 sudut joint (derajat) dibatasi ke rentang joint URDF."""
        if not isinstance(values, (list, tuple)) or len(values) != len(self.lower):
            raise StoreError(f'{what} harus berisi {len(self.lower)} angka')
        return [round(clean_number(v, what, lo, hi), 3)
                for v, lo, hi in zip(values, self.lower, self.upper)]

    def _clean_position(self, data, keep_meta=False):
        if not isinstance(data, dict):
            raise StoreError('data posisi tidak valid')
        out = {
            'id': str(data.get('id')) if keep_meta and data.get('id') else _new_id('pos'),
            'name': clean_name(data.get('name'), 'Posisi'),
            'joints_deg': self.clean_joints(data.get('joints_deg')),
        }
        out['created'] = str(data.get('created') or _now()) if keep_meta else _now()
        out['updated'] = str(data.get('updated') or out['created']) if keep_meta else _now()
        return out

    def clean_step(self, step):
        if not isinstance(step, dict):
            raise StoreError('langkah sequence tidak valid')
        kind = step.get('type')
        if kind not in STEP_TYPES:
            raise StoreError(f'tipe langkah tidak dikenal: {kind!r}')
        out = {'type': kind, 'label': clean_name(step.get('label'), DEFAULT_LABEL[kind])}
        if kind == 'move':
            out['joints_deg'] = self.clean_joints(step.get('joints_deg'))
            out['duration_s'] = clean_duration(step.get('duration_s'), allow_auto=True)
        elif kind == 'gripper':
            out['value_deg'] = round(clean_number(step.get('value_deg'), 'sudut gripper',
                                                  self.lower[-1], self.upper[-1]), 3)
            out['duration_s'] = clean_duration(step.get('duration_s'), default=1.0)
        else:
            out['duration_s'] = clean_duration(step.get('duration_s'), default=1.0)
        return out

    def _clean_sequence(self, data, keep_meta=False):
        if not isinstance(data, dict):
            raise StoreError('data sequence tidak valid')
        steps = data.get('steps', [])
        if not isinstance(steps, list):
            raise StoreError('steps harus berupa daftar')
        if len(steps) > MAX_STEPS:
            raise StoreError(f'maksimum {MAX_STEPS} langkah per sequence')
        loops = int(clean_number(data.get('loops', 1), 'jumlah ulang', 0, MAX_LOOPS))
        out = {
            'id': str(data.get('id')) if keep_meta and data.get('id') else _new_id('seq'),
            'name': clean_name(data.get('name'), 'Sequence'),
            'loops': loops,
            'steps': [self.clean_step(s) for s in steps],
        }
        out['created'] = str(data.get('created') or _now()) if keep_meta else _now()
        out['updated'] = str(data.get('updated') or out['created']) if keep_meta else _now()
        return out

    def _clean_settings(self, data):
        if not isinstance(data, dict):
            raise StoreError('pengaturan tidak valid')
        out = {}
        for key, (lower, upper) in SETTING_RANGE.items():
            if key in data:
                out[key] = round(clean_number(data[key], key, lower, upper), 3)
        for key in ('gripper_open_deg', 'gripper_close_deg'):
            if key in out:
                out[key] = min(max(out[key], self.lower[-1]), self.upper[-1])
        return out

    # ------------------------------------------------------------- positions
    def positions(self):
        with self._lock:
            return copy.deepcopy(self._positions)

    def add_position(self, data):
        with self._lock:
            if len(self._positions) >= MAX_ITEMS:
                raise StoreError(f'maksimum {MAX_ITEMS} posisi')
            item = self._clean_position(data)
            self._positions.append(item)
            self._save('positions.json', 'positions', self._positions)
            return copy.deepcopy(item)

    def update_position(self, pos_id, data):
        with self._lock:
            index = self._index(self._positions, pos_id, 'posisi')
            item = dict(self._positions[index])
            if 'name' in data:
                item['name'] = clean_name(data['name'], item['name'])
            if 'joints_deg' in data:
                item['joints_deg'] = self.clean_joints(data['joints_deg'])
            item['updated'] = _now()
            self._positions[index] = item
            self._save('positions.json', 'positions', self._positions)
            return copy.deepcopy(item)

    def delete_position(self, pos_id):
        with self._lock:
            del self._positions[self._index(self._positions, pos_id, 'posisi')]
            self._save('positions.json', 'positions', self._positions)

    # ------------------------------------------------------------- sequences
    def sequences(self):
        with self._lock:
            return copy.deepcopy(self._sequences)

    def sequence(self, seq_id):
        with self._lock:
            return copy.deepcopy(self._sequences[self._index(self._sequences, seq_id, 'sequence')])

    def add_sequence(self, data):
        with self._lock:
            if len(self._sequences) >= MAX_ITEMS:
                raise StoreError(f'maksimum {MAX_ITEMS} sequence')
            item = self._clean_sequence(data)
            self._sequences.append(item)
            self._save('sequences.json', 'sequences', self._sequences)
            return copy.deepcopy(item)

    def update_sequence(self, seq_id, data):
        with self._lock:
            index = self._index(self._sequences, seq_id, 'sequence')
            old = self._sequences[index]
            merged = {**old, **{k: v for k, v in data.items() if k in ('name', 'loops', 'steps')}}
            item = self._clean_sequence(merged, keep_meta=True)
            item['updated'] = _now()
            self._sequences[index] = item
            self._save('sequences.json', 'sequences', self._sequences)
            return copy.deepcopy(item)

    def delete_sequence(self, seq_id):
        with self._lock:
            del self._sequences[self._index(self._sequences, seq_id, 'sequence')]
            self._save('sequences.json', 'sequences', self._sequences)

    # -------------------------------------------------------------- settings
    def settings(self):
        with self._lock:
            return dict(self._settings)

    def update_settings(self, data):
        with self._lock:
            self._settings.update(self._clean_settings(data))
            self._save('settings.json', 'settings', self._settings)
            return dict(self._settings)

    # ---------------------------------------------------------------- helper
    @staticmethod
    def _index(items, item_id, what):
        for i, item in enumerate(items):
            if item['id'] == item_id:
                return i
        raise StoreError(f'{what} tidak ditemukan (mungkin sudah dihapus)')
