"""
Uji port ESP: cari port USB ESP32-S3 lalu tampilkan CONNECT jika ESP32 membalas.

ROS mengirim pesan "T,<pesan>" lewat USB, ESP32 membalas
"T,ESP32-S3 menerima pesan: <pesan>" (dan buzzer bip singkat). Servo tidak bergerak.

Jalankan saat ROS TIDAK sedang memakai port ESP32:
    ros2 run robotic_arm_pjbl_control uji_esp32                    # cari port otomatis
    ros2 run robotic_arm_pjbl_control uji_esp32 --port /dev/ttyACM1
"""

import argparse
import glob
import os
import select
import sys
import termios
import time
import tty

PESAN_UJI = 'Halo ESP32 dari ROS 2'
REPLY_TIMEOUT_S = 3.0   # board bisa reset saat port dibuka
RESEND_S = 0.5          # kirim ulang pesan jika belum dibalas


def find_ports():
    """Semua port USB serial yang mungkin ESP32 (ttyACM: USB bawaan, ttyUSB: CH340/CP210x)."""
    return sorted(glob.glob('/dev/ttyACM*')) + sorted(glob.glob('/dev/ttyUSB*'))


def parse_reply(line):
    """Isi balasan dari baris 'T,<teks>'; None jika bukan balasan pesan uji."""
    return line[2:] if line.startswith('T,') else None


def is_state(line):
    """Cek apakah baris berupa feedback sudut 'S,...' (tanda firmware hidup)."""
    return line.startswith('S,')


def port_users(port):
    """Daftar (pid, nama program) lain yang sedang membuka port ini."""
    target = os.path.realpath(port)
    users = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            fds = os.listdir(f'/proc/{pid}/fd')
        except OSError:
            continue
        for fd in fds:
            try:
                if os.path.realpath(f'/proc/{pid}/fd/{fd}') == target:
                    with open(f'/proc/{pid}/comm') as f:
                        users.append((int(pid), f.read().strip()))
                    break
            except OSError:
                continue
    return users


class SerialLine:
    """Port serial mode raw (115200), dibaca per baris teks."""

    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[2] &= ~termios.CRTSCTS
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buf = b''

    def readline(self, timeout):
        """Satu baris tanpa karakter akhir baris, atau None jika timeout (detik) habis."""
        end = time.monotonic() + timeout
        while b'\n' not in self.buf:
            left = end - time.monotonic()
            if left <= 0:
                return None
            ready, _, _ = select.select([self.fd], [], [], left)
            if ready:
                self.buf += os.read(self.fd, 1024)  # OSError jika kabel dicabut
        line, self.buf = self.buf.split(b'\n', 1)
        return line.decode(errors='replace').strip()

    def send(self, text):
        os.write(self.fd, text.encode())

    def close(self):
        os.close(self.fd)


def check_port(port, out=print):
    """Kirim pesan uji ke satu port; True jika ESP32 membalas (CONNECT)."""
    out(f'Uji port {port}')
    if not os.path.exists(port):
        out(f'  Port {port} tidak ditemukan.')
        out('  Colokkan ESP32 ke port "USB", lalu cek: ls /dev/ttyACM* /dev/ttyUSB*')
        return False
    if not os.access(port, os.R_OK | os.W_OK):
        out(f'  Tidak punya izin membuka {port}.')
        out('  Jalankan: sudo usermod -aG dialout $USER  lalu logout dan login lagi')
        return False
    users = port_users(port)
    if users:
        names = ', '.join(f'{name} (pid {pid})' for pid, name in users)
        out(f'  Port sedang dipakai program lain: {names}')
        out('  Matikan dulu ROS (Ctrl+C) atau tutup Serial Monitor, lalu ulangi.')
        return False
    try:
        serial = SerialLine(port)
    except OSError as e:
        out(f'  Gagal membuka {port}: {e.strerror}')
        return False
    out('  Port terbaca')

    reply, got_state = None, False
    try:
        out(f'  ROS 2 -> ESP32 : {PESAN_UJI}')
        end = time.monotonic() + REPLY_TIMEOUT_S
        next_send = 0.0
        while reply is None and time.monotonic() < end:
            if time.monotonic() >= next_send:
                serial.send(f'T,{PESAN_UJI}\n')
                next_send = time.monotonic() + RESEND_S
            line = serial.readline(min(next_send, end) - time.monotonic())
            if line is not None:
                got_state = got_state or is_state(line)
                reply = parse_reply(line)
    except OSError as e:
        out(f'  Koneksi terputus: {e.strerror}')
        return False
    finally:
        serial.close()

    if reply is not None:
        out(f'  ESP32 -> ROS 2 : {reply}')
        return True
    if got_state:
        out('  ESP32 mengirim data sudut, tetapi tidak membalas pesan uji.')
        out('  Upload firmware terbaru (yang mengenal pesan "T") ke ESP32.')
    else:
        out(f'  Tidak ada balasan dari ESP32 dalam {REPLY_TIMEOUT_S:.0f} detik.')
        out('  Firmware belum di-upload, salah port (pakai port "USB"), atau '
            'USB CDC On Boot belum aktif.')
    return False


def run_tests(port=None, out=print):
    """Uji port (atau semua port USB jika port None); kembalikan port yang CONNECT atau None."""
    ports = [port] if port else find_ports()
    if not ports:
        out('Tidak ada port USB ESP (/dev/ttyACM* atau /dev/ttyUSB*).')
        out('Colokkan ESP32-S3 ke port berlabel "USB", lalu ulangi.')
    for p in ports:
        if check_port(p, out):
            out('')
            out(f'CONNECT: ESP32-S3 terhubung di {p}')
            return p
        out('')
    out('TIDAK CONNECT: ESP32-S3 belum terhubung, perbaiki sesuai petunjuk di atas.')
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description='Uji port ESP32-S3 Robotic Arm PjBL')
    parser.add_argument('--port', help='port USB ESP32-S3 (default: cari otomatis)')
    args = parser.parse_args(argv)
    port = run_tests(args.port)
    if port is None:
        return 1
    extra = '' if port == '/dev/ttyACM0' else f' slider {port}'
    print(f'Jalankan robot: ./run.sh esp32{extra}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
