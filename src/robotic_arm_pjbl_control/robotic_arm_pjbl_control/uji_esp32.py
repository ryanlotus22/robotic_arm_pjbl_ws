"""
Uji koneksi ESP32-S3 tanpa menjalankan robot (ros2_control).

Jalankan saat ROS TIDAK sedang memakai port ESP32:
    ros2 run robotic_arm_pjbl_control uji_esp32                    # port /dev/ttyACM0
    ros2 run robotic_arm_pjbl_control uji_esp32 --port /dev/ttyACM1
    ros2 run robotic_arm_pjbl_control uji_esp32 --kirim            # + uji perintah servo

Yang diuji:
  1. port USB ada, bisa dibuka (izin grup dialout), dan tidak sedang dipakai program lain
  2. ESP32 mengirim feedback "S,..." (5 sudut per baris, sekitar 100 Hz)
  3. ESP32 menjawab perintah "R" (nilai ADC mentah, untuk kalibrasi)
  4. (--kirim) ESP32 menerima perintah "C,...": servo ditahan di posisi terukur,
     buzzer berbunyi "terhubung", lalu "terputus" setelah perintah berhenti
"""

import argparse
import os
import select
import sys
import termios
import time
import tty

JOINTS = ['base', 'shoulder', 'elbow', 'wrist', 'gripper_servo']
MIN_RATE_HZ = 50.0          # feedback lebih lambat dari ini = peringatan
FIRST_DATA_TIMEOUT_S = 3.0  # board bisa reset saat port dibuka
SAMPLE_S = 2.0              # lama mengukur frekuensi feedback
ANGLE_RANGE = (-10.0, 190.0)  # di luar ini = kalibrasi ADC kemungkinan belum benar


def parse_state(line, n=len(JOINTS)):
    """Ambil n sudut (derajat) dari baris 'S,a,b,...'; None jika formatnya salah."""
    if not line.startswith('S,'):
        return None
    parts = line[2:].split(',')
    if len(parts) != n:
        return None
    try:
        return [float(p) for p in parts]
    except ValueError:
        return None


def parse_raw(line, n=len(JOINTS)):
    """Ambil n nilai ADC mentah dari baris 'R,a,b,...'; None jika formatnya salah."""
    if not line.startswith('R,'):
        return None
    parts = line[2:].split(',')
    if len(parts) != n:
        return None
    try:
        return [int(p) for p in parts]
    except ValueError:
        return None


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


def fmt_angles(values):
    return '  '.join(f'{name}={v:.1f}' for name, v in zip(JOINTS, values))


def run_tests(port, kirim, out=print):
    """Jalankan semua uji; mengembalikan True jika semuanya lulus."""
    ok = True

    def report(status, text, detail=None):
        out(f'{status:<10} {text}')
        if detail:
            out(f'{"":<10} {detail}')

    out(f'Uji koneksi ESP32-S3 di {port}\n')

    # 1. port
    if not os.path.exists(port):
        report('GAGAL', f'1. Port {port} tidak ditemukan',
               'Colokkan ESP32 ke port "USB", lalu cek: ls /dev/ttyACM* /dev/ttyUSB*')
        return False
    if not os.access(port, os.R_OK | os.W_OK):
        report('GAGAL', f'1. Tidak punya izin membuka {port}',
               'Jalankan: sudo usermod -aG dialout $USER  lalu logout dan login lagi')
        return False
    users = port_users(port)
    if users:
        names = ', '.join(f'{name} (pid {pid})' for pid, name in users)
        report('GAGAL', f'1. Port sedang dipakai program lain: {names}',
               'Matikan dulu ROS (Ctrl+C) atau tutup Serial Monitor, lalu ulangi.')
        return False
    try:
        serial = SerialLine(port)
    except OSError as e:
        report('GAGAL', f'1. Gagal membuka {port}: {e.strerror}')
        return False
    report('OK', f'1. Port {port} ada dan bisa dibuka')

    try:
        # 2. feedback S
        first = None
        end = time.monotonic() + FIRST_DATA_TIMEOUT_S
        while first is None and time.monotonic() < end:
            line = serial.readline(end - time.monotonic())
            if line is not None:
                first = parse_state(line)
        if first is None:
            report('GAGAL',
                   f'2. Tidak ada feedback "S,..." dalam {FIRST_DATA_TIMEOUT_S:.0f} detik',
                   'Firmware belum di-upload, salah port (pakai port "USB"), atau '
                   'USB CDC On Boot belum aktif.')
            return False
        count, bad, last = 0, 0, first
        start = time.monotonic()
        while time.monotonic() - start < SAMPLE_S:
            line = serial.readline(start + SAMPLE_S - time.monotonic())
            if line is None:
                break
            angles = parse_state(line)
            if angles is None:
                bad += 1
            else:
                count, last = count + 1, angles
        rate = count / SAMPLE_S
        detail = fmt_angles(last) + ' (derajat)'
        if rate < MIN_RATE_HZ:
            report('PERINGATAN',
                   f'2. Feedback diterima tetapi lambat: {rate:.0f} Hz (normal ~100 Hz)', detail)
        else:
            report('OK', f'2. Feedback diterima: {rate:.0f} Hz, {len(JOINTS)} sudut per baris',
                   detail)
        if bad:
            report('PERINGATAN', f'   {bad} baris rusak/terpotong selama {SAMPLE_S:.0f} detik')
        outside = [n for n, v in zip(JOINTS, last) if not ANGLE_RANGE[0] <= v <= ANGLE_RANGE[1]]
        if outside:
            report('PERINGATAN', f'   Sudut di luar 0..180 derajat: {", ".join(outside)}',
                   'Kalibrasi ADC_AT_0 / ADC_AT_180 di firmware kemungkinan belum benar.')

        # 3. perintah R
        serial.send('R\n')
        raw = None
        end = time.monotonic() + 1.0
        while raw is None and time.monotonic() < end:
            line = serial.readline(end - time.monotonic())
            if line is not None:
                raw = parse_raw(line)
        if raw is None:
            report('PERINGATAN', '3. Perintah "R" tidak dijawab (firmware lama?)')
        else:
            report('OK', '3. Perintah "R" dijawab: ADC mentah ' +
                   '  '.join(f'{n}={v}' for n, v in zip(JOINTS, raw)))

        # 4. perintah C
        if not kirim:
            report('LEWAT', '4. Uji perintah servo (tambahkan --kirim)')
        else:
            hold = 'C,' + ','.join(f'{v:.2f}' for v in last) + '\n'
            out(f'{"":<10} Mengirim posisi terukur selama 1,5 detik: servo menahan posisi, '
                'buzzer bip-BIP ...')
            received = 0
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                serial.send(hold)
                line = serial.readline(0.02)
                if line is not None and parse_state(line) is not None:
                    received += 1
            out(f'{"":<10} Perintah dihentikan: buzzer harus berbunyi biiiip dalam 0,5 detik ...')
            time.sleep(1.0)
            if received == 0:
                ok = False
                report('GAGAL', '4. Feedback berhenti setelah perintah dikirim (ESP32 reset?)')
            else:
                report('OK', '4. Perintah "C,..." diterima, feedback tetap berjalan',
                       'Pastikan buzzer berbunyi bip-BIP lalu biiiip, dan servo tidak melompat.')
    except OSError as e:
        report('GAGAL', f'Koneksi terputus saat diuji: {e.strerror}')
        return False
    finally:
        serial.close()
    return ok


def main(argv=None):
    parser = argparse.ArgumentParser(description='Uji koneksi ESP32-S3 Robotic Arm PjBL')
    parser.add_argument('--port', default='/dev/ttyACM0', help='port USB ESP32-S3')
    parser.add_argument('--kirim', action='store_true',
                        help='uji juga perintah servo (servo ditahan di posisi terukur)')
    args = parser.parse_args(argv)
    if run_tests(args.port, args.kirim):
        port = '' if args.port == '/dev/ttyACM0' else f' slider {args.port}'
        print(f'\nHasil: ESP32 siap dipakai ROS. Jalankan: ./run.sh esp32{port}')
        return 0
    print('\nHasil: ada uji yang GAGAL, perbaiki dulu sesuai petunjuk di atas.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
