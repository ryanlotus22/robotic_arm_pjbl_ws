"""Uji alat uji_esp32 memakai ESP32 tiruan lewat port serial virtual (pty)."""

import os
import select
import threading
import time

import pytest
from robotic_arm_pjbl_control import uji_esp32
from robotic_arm_pjbl_control.uji_esp32 import parse_raw, parse_state, run_tests


class FakeEsp32(threading.Thread):
    """ESP32 tiruan: kirim 'S,...' 100 Hz, jawab 'R', hitung perintah 'C,...'."""

    def __init__(self, send_state=True, answer_raw=True):
        super().__init__(daemon=True)
        self.master, self.slave = os.openpty()
        os.set_blocking(self.master, False)
        self.port = os.ttyname(self.slave)
        self.send_state = send_state
        self.answer_raw = answer_raw
        self.commands = 0
        self.running = True

    def write(self, data):
        try:
            os.write(self.master, data)
        except BlockingIOError:
            pass  # tidak ada yang membaca: buang

    def run(self):
        buf, last = b'', 0.0
        while self.running:
            ready, _, _ = select.select([self.master], [], [], 0.002)
            if ready:
                try:
                    buf += os.read(self.master, 1024)
                except OSError:
                    buf = b''
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    if line == b'R' and self.answer_raw:
                        self.write(b'R,2000,2001,2002,2003,2004\n')
                    elif line.startswith(b'C,'):
                        self.commands += 1
            if self.send_state and time.monotonic() - last >= 0.01:
                last = time.monotonic()
                self.write(b'S,90.00,45.00,30.00,10.00,5.00\n')

    def close(self):
        self.running = False
        self.join(timeout=1.0)
        os.close(self.master)
        os.close(self.slave)


@pytest.fixture(autouse=True)
def fast(monkeypatch):
    monkeypatch.setattr(uji_esp32, 'FIRST_DATA_TIMEOUT_S', 0.5)
    monkeypatch.setattr(uji_esp32, 'SAMPLE_S', 0.5)


def run_with(fake, kirim=False):
    lines = []
    fake.start()
    try:
        ok = run_tests(fake.port, kirim, out=lines.append)
    finally:
        fake.close()
    return ok, '\n'.join(lines)


def test_parse_state():
    assert parse_state('S,1,2,3,4,5') == [1.0, 2.0, 3.0, 4.0, 5.0]
    assert parse_state('S,1,2,3') is None
    assert parse_state('S,1,2,x,4,5') is None
    assert parse_state('R,1,2,3,4,5') is None


def test_parse_raw():
    assert parse_raw('R,1,2,3,4,5') == [1, 2, 3, 4, 5]
    assert parse_raw('R,1,2') is None
    assert parse_raw('S,1,2,3,4,5') is None


def test_port_not_found():
    lines = []
    assert not run_tests('/dev/tidak_ada_esp32', False, out=lines.append)
    assert 'tidak ditemukan' in '\n'.join(lines)


def test_all_ok():
    ok, text = run_with(FakeEsp32())
    assert ok, text
    assert 'base=90.0' in text and 'ADC mentah' in text and 'LEWAT' in text


def test_kirim_sends_commands():
    fake = FakeEsp32()
    ok, text = run_with(fake, kirim=True)
    assert ok, text
    assert fake.commands > 0
    assert '4. Perintah "C,..." diterima' in text


def test_no_feedback_fails():
    ok, text = run_with(FakeEsp32(send_state=False))
    assert not ok
    assert 'Tidak ada feedback' in text


def test_old_firmware_without_raw_still_ok():
    ok, text = run_with(FakeEsp32(answer_raw=False))
    assert ok, text
    assert 'tidak dijawab' in text
