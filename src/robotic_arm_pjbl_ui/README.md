# Panel Operator — `robotic_arm_pjbl_ui`

Antarmuka web untuk mengoperasikan Robotic Arm PjBL dari browser:

- **digital twin 3D**: robot di layar bergerak sama dengan robot asli/simulasi, dan target gerak
  bisa dicoba dulu sebagai bayangan sebelum robot bergerak
- **kontrol joint dan gripper** (slider, tombol ±, keyboard)
- **forward kinematics** (posisi TCP, pitch, dan matriks transformasi) dan **inverse kinematics**
  dari X, Y, Z (pitch boleh dikunci atau bebas, titik bisa dipilih dengan klik di 3D)
- **posisi tersimpan** dan **sequence** gerakan yang dijalankan otomatis (ulang N kali atau
  terus, jeda, per langkah, kecepatan)
- **pick and place**: sequence dibuat otomatis dari titik ambil dan titik taruh
- **menyalakan robot**: simulasi (mock), Gazebo, atau ESP32-S3 lewat USB, termasuk uji port

Tidak butuh internet dan tidak ada library tambahan: server memakai Python standar + ROS 2,
tampilan memakai JavaScript biasa + WebGL2 (Chrome/Firefox/Edge versi baru).

## Menjalankan

Dari folder workspace:

| Perintah | Yang terjadi |
|---|---|
| `./run.sh ui` | panel saja; robot dinyalakan dari tab **Sistem** di panel |
| `./run.sh mock ui` | simulasi + panel |
| `./run.sh esp32 ui` | robot asli (`/dev/ttyACM0`) + panel |
| `./run.sh esp32 ui /dev/ttyACM1` | robot asli di port lain + panel |
| `./run.sh ui lan` | panel bisa dibuka dari HP/tablet di jaringan yang sama |

Browser terbuka otomatis di **http://localhost:8080**. Tekan **Ctrl+C** di terminal untuk
berhenti; robot yang dinyalakan dari panel ikut dimatikan.

Variabel lingkungan untuk `run.sh`: `PANEL_PORT` (port web, default `8080`),
`PANEL_HOST=0.0.0.0` (boleh dibuka dari perangkat lain, juga untuk `mock ui`/`esp32 ui`),
`PANEL_BROWSER=false` (browser tidak dibuka otomatis).

Tanpa `run.sh`:
```bash
ros2 run robotic_arm_pjbl_ui panel_operator --ros-args -p port:=8080
```

| Parameter | Default | Arti |
|---|---|---|
| `host` | `127.0.0.1` | alamat server; `0.0.0.0` = bisa dibuka dari jaringan |
| `port` | `8080` | port web |
| `open_browser` | `true` | buka browser otomatis |
| `workspace` | otomatis | folder workspace (untuk menyalakan robot dan menyimpan data) |
| `data_dir` | `<workspace>/data` | folder posisi, sequence, dan pengaturan |

## Tampilan

```
┌──────────── status · Pratinjau/Langsung · kecepatan · STOP ─────────────┐
│ Joint / XYZ·IK  │          digital twin 3D             │ Posisi        │
│ slider J1–J4    │   oranye = robot (aktual)            │ Sequence      │
│ gripper         │   biru   = target                    │ Pick & Place  │
│ jog, pose cepat │   ungu   = simulasi / pratinjau      │ Sistem        │
├─────────────────┴──────────────── log ───────────────────┴───────────────┤
```

- **Kamera 3D**: klik kiri + geser = putar, klik kanan/tengah (atau Shift) + geser = geser,
  scroll = zoom, dua jari di layar sentuh. Tombol Iso/Depan/Samping/Atas untuk sudut cepat.
- **HUD** kiri atas: posisi TCP aktual dan target (mm) serta pitch gripper.

### Pratinjau dan Langsung

| Mode | Perilaku |
|---|---|
| **Pratinjau** *(default, lebih aman)* | slider/jog/IK hanya memindahkan **bayangan biru**. Robot baru bergerak setelah **Jalankan ke target** atau **Enter** |
| **Langsung** | robot langsung mengikuti slider dan jog (dibatasi kecepatan maksimum) |

### Alur kerja

1. **Nyalakan robot** di tab Sistem (atau lewat `run.sh`). Untuk robot asli, coba dulu
   **Uji koneksi** sampai muncul CONNECT.
2. **Atur pose** di tab Joint (sudut) atau XYZ·IK (posisi ujung gripper). Di XYZ·IK, tombol
   **Klik di 3D** memilih titik di lantai/bidang Z.
3. **Simpan posisi** di tab Posisi.
4. **Susun sequence** di tab Sequence: tambah langkah dari posisi robot, target, posisi
   tersimpan, buka/tutup gripper, atau tunggu. Klik langkah untuk mengubah nama, sudut, dan
   durasi (kosong = otomatis dari batas kecepatan).
5. **Simulasikan di digital twin** (robot asli tidak bergerak), lalu **Jalankan**. Atur ulang
   (N kali atau Terus), kecepatan (%), dan Per langkah (berhenti menunggu tombol Lanjut).
6. **Pick & Place**: isi titik ambil dan taruh (ketik, Isi dari TCP target, atau Klik di 3D),
   tinggi pendekatan, pitch, dan sudut gripper, lalu **Buat sequence**. Hasilnya 10 langkah:
   posisi awal → di atas benda → turun → jepit → angkat → di atas tujuan → turun → lepas →
   naik → kembali (8 langkah jika "Mulai dan selesai di pose" dimatikan). Sudut tiap titik
   dihitung dengan IK; titik yang tidak terjangkau ditolak sebelum robot bergerak.

Sequence bisa diganti nama, diduplikat, diekspor ke file JSON, dan diimpor dari menu **⋯**.

### Pintasan keyboard

| Tombol | Fungsi |
|---|---|
| `Spasi` / `Esc` | **STOP** semua gerak dan sequence |
| `q a` `w s` `e d` `r f` | jog J1–J4 (tab Joint) atau X, Y, Z, pitch (tab XYZ·IK) |
| `t` / `g` | gripper + / − |
| `m` | ganti tab Joint ↔ XYZ·IK |
| `+` / `-` | perbesar / perkecil langkah jog (1, 2, 5, 10, 20) |
| `p` | kunci / bebaskan pitch |
| `h` | posisi awal |
| `Enter` | jalankan ke target (mode Pratinjau) |

## Keamanan

- **STOP** selalu ada di kanan atas (dan `Spasi`): robot berhenti di posisi sekarang.
- Semua sudut dibatasi ke batas joint di URDF. Target yang membuat bagian lengan turun di bawah
  **Batas Z minimum** (tab Sistem → Pengaturan) ditolak.
- Menyalakan robot asli dan menjalankan sequence pertama kali di robot asli meminta konfirmasi.
- Saat sequence berjalan, kontrol manual dikunci.
- Panel hanya bisa dibuka dari komputer ini, kecuali dijalankan dengan `lan`/`PANEL_HOST=0.0.0.0`.
  Dalam mode itu **siapa pun di jaringan yang sama bisa menggerakkan robot**: pakai hanya di
  jaringan yang dipercaya.

## Catatan penting

- **Arah gripper.** Menurut model URDF, sudut gripper **0° = jari menutup** dan **32.86° =
  membuka penuh** (celah ±27 mm). `send_trajectory.py` memakai kebalikannya (`GRIP_BUKA = 0`,
  `GRIP_TUTUP = 30°`). Panel memakai buka 32° / tutup 0°, dan bisa ditukar di tab Sistem →
  Pengaturan setelah arah servo asli dicek.
- **ESP32 tanpa feedback.** Selama `use_feedback` = `false`, posisi "robot (aktual)" di panel
  adalah posisi yang terakhir diperintahkan, bukan hasil ukur.
- Robot yang dinyalakan di luar panel (misalnya `./run.sh esp32`) tetap terdeteksi; panel
  bisa menggerakkannya, tetapi mematikannya harus dari terminal itu.

## Data

Disimpan di `data/` dalam workspace sebagai JSON yang mudah dibaca (derajat, milimeter, detik):

| File | Isi |
|---|---|
| `positions.json` | posisi tersimpan |
| `sequences.json` | sequence dan langkah-langkahnya |
| `settings.json` | kecepatan, sudut gripper buka/tutup, batas Z minimum |

File ditulis aman (atomik). File yang rusak disalin ke `*.rusak-<waktu>` lalu diabaikan.
Folder `data/` bisa ikut di-commit agar posisi dan sequence sama di semua laptop tim.

## Struktur kode

| File | Isi |
|---|---|
| `robotic_arm_pjbl_ui/main.py` | node ROS 2 `panel_operator`, daftar rute API, event ke browser |
| `robotic_arm_pjbl_ui/robot_link.py` | hubungan ke `arm_controller`: `joint_states`, gerak, streaming, STOP |
| `robotic_arm_pjbl_ui/runner.py` | menjalankan sequence (ulang, jeda, per langkah, kecepatan) |
| `robotic_arm_pjbl_ui/planner.py` | FK, IK, dan pembuat pick and place (paket `robotic_arm_pjbl_kinematics`) |
| `robotic_arm_pjbl_ui/store.py` | penyimpanan posisi, sequence, pengaturan |
| `robotic_arm_pjbl_ui/launcher.py` | menyalakan/mematikan `bringup.launch.py`, daftar port, uji ESP32 |
| `robotic_arm_pjbl_ui/web.py` | server HTTP + Server-Sent Events |
| `web/index.html`, `web/css/style.css` | tampilan |
| `web/js/app.js` | state panel, koneksi ke server, target, STOP, keyboard |
| `web/js/twin.js`, `web/js/urdf.js` | digital twin WebGL2, pembaca URDF/STL, FK di browser |
| `web/js/controls.js` | tab Joint dan XYZ·IK, jog |
| `web/js/program.js` | tab Posisi, Sequence, Pick & Place, simulasi |
| `web/js/system.js` | tab Sistem |

### API

Semua data JSON dalam derajat dan milimeter. Perintah (POST/PUT/DELETE) wajib JSON dan hanya
diterima dari halaman panel sendiri (cek `Origin`); nama host asing ditolak (cek `Host`), jadi
halaman web lain yang terbuka di browser tidak bisa menggerakkan robot.

| Metode | Rute | Fungsi |
|---|---|---|
| GET | `/api/events` | aliran event (SSE): `hello`, `state` (25 Hz), `log`, `data`, `settings` |
| GET | `/api/robot` | info robot: joint, batas, pose cepat, URDF |
| GET, PUT | `/api/settings` | pengaturan |
| GET, POST | `/api/positions` | daftar / tambah posisi |
| PUT, DELETE | `/api/positions/<id>` | ubah / hapus posisi |
| GET, POST | `/api/sequences` | daftar / tambah sequence |
| PUT, DELETE | `/api/sequences/<id>` | ubah / hapus sequence |
| POST | `/api/fk`, `/api/ik` | forward / inverse kinematics |
| POST | `/api/pickplace` | buat langkah pick and place |
| POST | `/api/command/move` | gerak halus ke sudut tujuan |
| POST | `/api/command/stream` | gerak langsung (slider/jog) |
| POST | `/api/command/stop` | STOP |
| POST | `/api/run/start` | jalankan sequence |
| POST | `/api/run/pause`, `resume`, `next`, `stop` | kendali sequence |
| GET | `/api/system/ports` | daftar port USB |
| POST | `/api/system/test_port` | uji koneksi ESP32 |
| POST | `/api/system/start`, `/api/system/stop` | nyalakan / matikan robot |

## Pengembangan

- Workspace dibuild dengan `--symlink-install`, jadi mengubah file di `web/` atau `.py` cukup
  **reload browser** / jalankan ulang panel. Menambah file baru perlu `./run.sh build`.
- Test (linter, penyimpanan, FK/IK, pick and place):
  ```bash
  colcon test --packages-select robotic_arm_pjbl_ui && colcon test-result --verbose
  ```
