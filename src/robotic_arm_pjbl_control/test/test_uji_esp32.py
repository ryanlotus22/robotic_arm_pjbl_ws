"""Uji alat uji_esp32 memakai ESP32 tiruan lewat port serial virtual (pty)."""

import os
import select
import threading
import time

import pytest
from robotic_arm_pjbl_control import uji_esp32
from robotic_arm_pjbl_control.uji_esp32 import parse_reply, run_tests


class FakeEsp32(threading.Thread):
    """ESP32 tiruan: kirim 'S,...' 100 Hz dan (opsional) balas pesan uji 'T,...'."""

    def __init__(self, send_state=True, answer_test=True):
        super().__init__(daemon=True)
        self.master, self.slave = os.openpty()
        os.set_blocking(self.master, False)
        self.port = os.ttyname(self.slave)
        self.send_state = send_state
        self.answer_test = answer_test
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
                    if line.startswith(b'T,') and self.answer_test:
                        self.write(b'T,ESP32-S3 menerima pesan: ' + line[2:] + b'\n')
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
    monkeypatch.setattr(uji_esp32, 'REPLY_TIMEOUT_S', 0.5)
    monkeypatch.setattr(uji_esp32, 'RESEND_S', 0.2)


def run_with(fake, port=''):
    lines = []
    fake.start()
    try:
        ok = run_tests(fake.port if port == '' else port, out=lines.append)
    finally:
        fake.close()
    return ok, '\n'.join(lines)


def test_parse_reply():
    assert parse_reply('T,ESP32-S3 menerima pesan') == 'ESP32-S3 menerima pesan'
    assert parse_reply('S,1,2,3,4,5') is None


def test_port_not_found():
    lines = []
    assert run_tests('/dev/tidak_ada_esp32', out=lines.append) is None
    text = '\n'.join(lines)
    assert 'tidak ditemukan' in text and 'TIDAK CONNECT' in text


def test_esp32_replies_connect():
    ok, text = run_with(FakeEsp32())
    assert ok, text
    assert 'Port terbaca' in text
    assert 'ESP32 -> ROS 2 : ESP32-S3 menerima pesan: ' + uji_esp32.PESAN_UJI in text
    assert 'CONNECT: ESP32-S3 terhubung di' in text


def test_auto_find_port(monkeypatch):
    fake = FakeEsp32()
    monkeypatch.setattr(uji_esp32, 'find_ports', lambda: ['/dev/tidak_ada_esp32', fake.port])
    ok, text = run_with(fake, port=None)
    assert ok == fake.port, text
    assert 'CONNECT: ESP32-S3 terhubung di ' + fake.port in text


def test_no_usb_port(monkeypatch):
    monkeypatch.setattr(uji_esp32, 'find_ports', lambda: [])
    lines = []
    assert run_tests(None, out=lines.append) is None
    assert 'Tidak ada port USB ESP' in '\n'.join(lines)


def test_old_firmware_without_reply():
    ok, text = run_with(FakeEsp32(answer_test=False))
    assert not ok
    assert 'tidak membalas pesan uji' in text and 'TIDAK CONNECT' in text


def test_no_data_fails():
    ok, text = run_with(FakeEsp32(send_state=False, answer_test=False))
    assert not ok
    assert 'Tidak ada balasan' in text
