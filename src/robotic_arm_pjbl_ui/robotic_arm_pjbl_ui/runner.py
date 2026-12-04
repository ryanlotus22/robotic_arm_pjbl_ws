"""
Pelaksana sequence (gerak otomatis) panel operator.

Setiap langkah dikirim sebagai satu goal FollowJointTrajectory, lalu ditunggu sampai
selesai sebelum langkah berikutnya. Dengan cara ini sequence bisa dijeda, dilanjutkan,
dihentikan, atau dijalankan per langkah, dan panel tahu langkah mana yang sedang jalan.

Tipe langkah:
    move     gerak ke 5 sudut joint (derajat); durasi None = otomatis dari batas kecepatan
    gripper  ubah sudut gripper saja; lengan tetap di posisinya
    wait     diam selama durasi (detik)
"""

import math
import threading
import time

import numpy as np

from .robot_link import MotionAborted, MotionError

SPEED_RANGE_PCT = (5.0, 100.0)


class SequenceRunner:
    """Menjalankan satu sequence di thread sendiri."""

    def __init__(self, link, log):
        self._link = link
        self._log = log
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self._pause = threading.Event()
        self._go = threading.Event()
        self._status = {'state': 'idle'}

    # --------------------------------------------------------------- kontrol
    def busy(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self, sequence, loops=None, speed_pct=100.0, step_mode=False, start_step=0):
        if self.busy():
            raise MotionError('Sequence lain sedang berjalan, hentikan dulu')
        steps = sequence.get('steps') or []
        if not steps:
            raise MotionError('Sequence masih kosong, tambahkan langkah dulu')
        self._link.check_ready()
        loops = int(sequence.get('loops', 1) if loops is None else loops)
        speed_pct = min(max(float(speed_pct), SPEED_RANGE_PCT[0]), SPEED_RANGE_PCT[1])
        start_step = min(max(int(start_step), 0), len(steps) - 1)
        self._stop.clear()
        self._pause.clear()
        self._go.clear()
        with self._lock:
            self._status = {
                'state': 'running', 'sequence_id': sequence.get('id'),
                'name': sequence.get('name', 'Sequence'), 'steps': len(steps),
                'step': start_step, 'loop': 0, 'loops': max(loops, 0),
                'speed_pct': speed_pct, 'step_mode': bool(step_mode),
                'step_started': time.monotonic(), 'step_duration': 0.0,
                'started': time.time(), 'message': '',
            }
        self._thread = threading.Thread(
            target=self._run, args=(steps, max(loops, 0), speed_pct / 100.0, bool(step_mode),
                                    start_step),
            name='sequence-runner', daemon=True)
        self._thread.start()
        mode = ', per langkah' if step_mode else ''
        repeat = 'terus-menerus' if loops <= 0 else f'{loops}x'
        name = sequence.get('name', 'Sequence')
        self._log('info', f'Sequence "{name}" dijalankan '
                          f'({repeat}, kecepatan {speed_pct:.0f}%{mode})')

    def pause(self):
        if self.busy() and not self._stop.is_set():
            self._pause.set()
            self._link.cancel()

    def resume(self):
        self._pause.clear()
        self._go.set()

    def next_step(self):
        self._go.set()

    def stop(self, wait=False):
        if not self.busy():
            return False
        self._stop.set()
        self._go.set()
        self._link.cancel()
        if wait and self._thread is not None:
            self._thread.join(timeout=3.0)
        return True

    def snapshot(self):
        with self._lock:
            status = dict(self._status)
        started = status.pop('step_started', None)
        if started is not None:
            status['step_elapsed'] = round(time.monotonic() - started, 3)
        return status

    # ------------------------------------------------------------ pelaksana
    def _update(self, **fields):
        with self._lock:
            self._status.update(fields)

    def _run(self, steps, loops, factor, step_mode, index):
        loop = 0
        outcome, message = 'done', 'Selesai'
        try:
            while True:
                self._update(state='running', step=index, loop=loop,
                             step_started=time.monotonic(), step_duration=0.0)
                result = self._run_step(steps[index], factor)
                if result == 'stopped':
                    outcome, message = 'stopped', 'Dihentikan operator'
                    break
                if result != 'ok':
                    outcome, message = 'error', f'Langkah {index + 1}: {result}'
                    break
                index += 1
                if index >= len(steps):
                    index, loop = 0, loop + 1
                    if loops and loop >= loops:
                        break
                if step_mode:
                    self._update(state='step_wait', step=index, loop=loop)
                    if not self._wait_go():
                        outcome, message = 'stopped', 'Dihentikan operator'
                        break
                if self._stop.is_set():
                    outcome, message = 'stopped', 'Dihentikan operator'
                    break
        except Exception as error:  # jangan sampai thread mati diam-diam
            outcome, message = 'error', f'Kesalahan: {error}'
        self._update(state=outcome, message=message, step_duration=0.0)
        with self._lock:
            name = self._status.get('name', 'Sequence')
        level = {'done': 'success', 'stopped': 'warn'}.get(outcome, 'error')
        self._log(level, f'Sequence "{name}": {message}')

    def _wait_go(self):
        """Tunggu tombol Lanjut / Lanjutkan; False jika dihentikan."""
        while not self._stop.is_set():
            if self._go.wait(0.1):
                self._go.clear()
                if not self._pause.is_set():
                    return not self._stop.is_set()
        return False

    def _hold_paused(self):
        self._update(state='paused')
        ok = self._wait_go()
        if ok:
            self._update(state='running')
        return ok

    def _run_step(self, step, factor):
        kind = step['type']
        if kind == 'wait':
            return self._run_wait(float(step['duration_s']))
        retry = False
        while True:
            if self._stop.is_set():
                return 'stopped'
            pose = self._link.pose_now()
            if pose is None:
                return 'robot tidak mengirim posisi (joint_states)'
            if kind == 'move':
                target = np.radians(step['joints_deg'])
            else:  # gripper: lengan tetap, hanya gripper yang berubah
                target = pose.copy()
                target[-1] = math.radians(step['value_deg'])
            fixed = None if retry else step.get('duration_s')
            duration = self._link.plan_duration(target, fixed, factor, smooth=True)
            record, outcome = None, None
            try:
                record = self._link.move(target, duration, label=step.get('label', kind),
                                         source='sequence', abort=self._interrupted)
            except MotionAborted:
                pass  # STOP / jeda datang tepat sebelum goal dikirim
            except MotionError as error:
                return str(error)
            if record is not None:
                self._update(step_started=time.monotonic(), step_duration=round(duration, 3))
                outcome = self._link.wait(record, self._interrupted)
                if outcome == 'succeeded':
                    return 'ok'
            if self._stop.is_set():
                return 'stopped'
            if self._pause.is_set():
                if not self._hold_paused():
                    return 'stopped'
                retry = True  # lanjutkan langkah yang sama dari posisi sekarang
                continue
            if record is None:
                continue  # jeda sudah dilepas lagi: kirim ulang langkah ini
            return record.message or outcome

    def _interrupted(self):
        return self._stop.is_set() or self._pause.is_set()

    def _run_wait(self, duration):
        remaining = duration
        self._update(step_started=time.monotonic(), step_duration=round(duration, 3))
        while remaining > 0:
            if self._stop.is_set():
                return 'stopped'
            if self._pause.is_set():
                if not self._hold_paused():
                    return 'stopped'
                self._update(step_started=time.monotonic() - (duration - remaining))
                continue
            t0 = time.monotonic()
            time.sleep(min(0.05, remaining))
            remaining -= time.monotonic() - t0
        return 'ok'
