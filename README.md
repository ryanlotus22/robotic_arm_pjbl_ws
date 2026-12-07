# Robotic Arm PjBL — ROS 2 Jazzy
Lengan robot 4 sendi (base, shoulder, elbow, wrist) + gripper. Bisa dicoba di **simulasi**
(tanpa robot) atau dijalankan sebagai **robot asli** lewat ESP32-S3.

Hampir semua dijalankan dengan satu perintah: **`./run.sh`**. Ketik `./run.sh` saja untuk
memunculkan **menu**, lalu pilih nomornya. Tekan **Ctrl+C** untuk berhenti.

| Bagian | Isi |
|---|---|
| [1. Pasang dan build](#1-pasang-dan-build) | instalasi sekali, build, update |
| [2. Pola perintah `run.sh`](#2-pola-perintah-runsh) | menu pilihan, memilih simulasi / robot asli dan cara menggerakkan |
| [3. RViz](#3-rviz) | melihat robot 3D |
| [4. Teleop slider](#4-teleop-slider) | gerakkan robot dengan slider |
| [5. Teleop keyboard](#5-teleop-keyboard) | gerakkan robot dengan keyboard |
| [6. Program perhitungan](#6-program-perhitungan) | robot bergerak otomatis dari perhitunganmu |
| [7. Kinematika (FK dan IK)](#7-kinematika-fk-dan-ik) | hitung posisi ujung gripper ↔ sudut joint |
| [8. Robot asli (ESP32)](#8-robot-asli-esp32) | persiapan dan langkah memakai robot asli |
| [9. Mau mengubah sesuatu?](#9-mau-mengubah-sesuatu) | file mana yang diubah |
| [10. Kalau ada masalah](#10-kalau-ada-masalah) | masalah yang sering muncul |
| [11. Panel operator (UI web)](#11-panel-operator-ui-web) | digital twin, IK, posisi, sequence, pick and place di browser |

Penjelasan yang lebih detail ada di [docs/PANDUAN_LENGKAP.md](docs/PANDUAN_LENGKAP.md).

---

## 1. Pasang dan build

### Pasang (sekali saja)

Butuh **Ubuntu 24.04 + ROS 2 Jazzy**. Belum punya ROS? Ikuti
[cara pasang ROS](docs/PANDUAN_LENGKAP.md#22-belum-punya-ros-2-pasang-ros-2-jazzy), lalu:

```bash
cd ~
git clone https://github.com/ryanlotus22/robotic_arm_pjbl_ws.git
cd robotic_arm_pjbl_ws

source /opt/ros/jazzy/setup.bash
sudo rosdep init                      # kalau error "already initialized", abaikan
rosdep update
rosdep install --from-paths src --ignore-src -y

sudo usermod -aG dialout $USER        # izin USB untuk ESP32, lalu LOGOUT dan login lagi
```

### Build

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh build
```
Berhasil jika di akhir muncul `Summary: 6 packages finished`.

Kapan harus build ulang?

| Yang diubah | Perlu build ulang? |
|---|---|
| File Python (`.py`), URDF/xacro, RViz, `controllers.yaml` | **tidak**, langsung berlaku |
| File C++ (paket `robotic_arm_pjbl_hardware`) | **ya** |
| Menambah file baru, atau mengubah `setup.py` / `CMakeLists.txt` | **ya** |
| Setelah `git pull` | **ya** (supaya aman) |

### Update project dari GitHub

```bash
cd ~/robotic_arm_pjbl_ws
git pull
./run.sh build
```

---

## 2. Pola perintah `run.sh`

Semua perintah dijalankan dari folder project: `cd ~/robotic_arm_pjbl_ws`.

### Cara paling mudah: menu

Ketik `./run.sh` saja. Di terminal muncul menu ini:

```
$ ./run.sh

  Robotic Arm PjBL

  no  perintah                   yang terjadi
  --  --------                   ------------
  1   ./run.sh mock slider       simulasi + slider
  2   ./run.sh mock keyboard     simulasi + keyboard
  3   ./run.sh mock program      simulasi menjalankan program perhitungan
  4   ./run.sh gazebo slider     simulasi Gazebo + slider
  5   ./run.sh esp32 slider      robot asli + slider
  6   ./run.sh esp32 keyboard    robot asli + keyboard
  7   ./run.sh esp32 program     robot asli menjalankan program perhitungan
  8   ./run.sh uji               cek sambungan ke ESP32 (harus muncul CONNECT)
  9   ./run.sh model             lihat model robot saja di RViz
  10  ./run.sh build             build ulang workspace

  Robot asli di port lain : ./run.sh esp32 slider /dev/ttyACM1
  Mematikan robot         : Ctrl+C

  Ketik nomor lalu Enter (Enter saja = 1, q = keluar):
```

Ketik nomornya lalu **Enter**. Kalau langsung Enter, yang jalan nomor 1 (simulasi + slider).
Ketik `q` untuk keluar. Untuk melihat daftarnya saja tanpa memilih: `./run.sh help`.

### Atau ketik perintahnya langsung

```bash
./run.sh  [MODE]  [PROGRAM]  [PORT]
```

**MODE**: robotnya di mana?

| MODE | Arti |
|---|---|
| `mock` *(default)* | simulasi ringan di RViz |
| `gazebo` | simulasi dengan fisika (Gazebo) + RViz |
| `esp32` | **robot asli** lewat ESP32-S3 |
| `model` | lihat model robot saja (lihat [bagian 3](#3-rviz)) |
| `ui` | [panel operator](#11-panel-operator-ui-web) saja; robot dinyalakan dari panel |
| `uji` | cek sambungan ke ESP32 |
| `build` | build workspace |

**PROGRAM**: robotnya digerakkan pakai apa?

| PROGRAM | Arti |
|---|---|
| `slider` *(default)* | [teleop slider](#4-teleop-slider) |
| `keyboard` | [teleop keyboard](#5-teleop-keyboard) |
| `program` | [program perhitungan](#6-program-perhitungan) |
| `ui` | [panel operator](#11-panel-operator-ui-web) di browser (RViz tidak dibuka) |
| `kosong` | hanya robot, program dijalankan sendiri di terminal lain |

**PORT**: port USB ESP32, hanya untuk `esp32`. Default `/dev/ttyACM0`.

Contoh:

| Perintah | Yang terjadi |
|---|---|
| `./run.sh` | tampilkan menu (Enter saja = simulasi + slider) |
| `./run.sh mock` | simulasi + slider |
| `./run.sh mock keyboard` | simulasi + keyboard |
| `./run.sh mock program` | simulasi menjalankan program perhitungan |
| `./run.sh gazebo slider` | simulasi Gazebo + slider |
| `./run.sh esp32` | robot asli + slider |
| `./run.sh esp32 keyboard` | robot asli + keyboard |
| `./run.sh esp32 program` | robot asli menjalankan program perhitungan |
| `./run.sh esp32 slider /dev/ttyACM1` | robot asli di port `/dev/ttyACM1` |
| `./run.sh ui` | panel operator di browser, robot dinyalakan dari panel |
| `./run.sh esp32 ui` | robot asli + panel operator |

Setelah slider ditutup atau program selesai, robot **tetap hidup** sampai kamu menekan
**Ctrl+C** di terminal.

---

## 3. RViz

RViz adalah jendela yang menampilkan robot dalam 3D. Ada dua cara membukanya:

| Perintah | Kegunaan | Slider yang muncul |
|---|---|---|
| `./run.sh model` | **melihat** model saja: cek bentuk, ukuran, arah putar joint | *Joint State Publisher*: hanya mengubah tampilan, tidak menggerakkan robot |
| `./run.sh mock` / `./run.sh esp32` | **menjalankan** robot (RViz ikut terbuka otomatis) | *Teleop slider* ([bagian 4](#4-teleop-slider)): menggerakkan robot simulasi / asli |

Jangan jalankan keduanya bersamaan, nanti robot di RViz berkedip.

Cara menggerakkan kamera di RViz:

| Mouse | Fungsi |
|---|---|
| klik kiri + geser | putar pandangan |
| scroll | zoom |
| klik tengah + geser (atau Shift + klik kiri) | geser pandangan |

Sudut kamera bisa disimpan lewat menu **File → Save Config**, nanti dipakai lagi setiap RViz dibuka.

---

## 4. Teleop slider

```bash
./run.sh mock         # simulasi    (menu nomor 1)
./run.sh esp32        # robot asli  (menu nomor 5)
```

Muncul jendela **"Teleop Robotic Arm PjBL"** (kalau tidak kelihatan, tekan `Alt+Tab`,
biasanya tertutup RViz):

```
 joint           target (deg)                          aktual (deg)
 base           [=====|============================]       0.0
 shoulder       [============|=====================]      76.0
 elbow          [==================|===============]     111.5
 wrist          [|=================================]       0.0
 gripper_servo  [|=================================]       0.0

 TCP target: x=... y=... z=... mm  pitch=... deg
 TCP aktual: x=... y=... z=... mm  pitch=... deg
 [ Home (semua 0) ]  [ Samakan dengan robot ]
 [ Ke posisi awal ]  [ Simpan sebagai posisi awal ]
 terhubung ke arm_controller: geser slider untuk menggerakkan robot
```

| Bagian jendela | Arti |
|---|---|
| slider | sudut target tiap joint (derajat). Geser → robot bergerak ke sana |
| aktual | sudut robot sekarang |
| TCP target / aktual | posisi ujung gripper (mm) dan kemiringannya |
| **Home (semua 0)** | semua joint ke 0° |
| **Samakan dengan robot** | slider diisi posisi robot sekarang |
| **Ke posisi awal** | robot bergerak ke posisi awal yang tersimpan |
| **Simpan sebagai posisi awal** | posisi slider sekarang dijadikan posisi awal robot (lihat di bawah) |
| baris status bawah | abu-abu = siap. Merah = controller belum jalan. Hijau = posisi awal tersimpan |

Untuk robot asli: geser **pelan-pelan, satu slider dulu**, dan pastikan arah gerak servo sama
dengan RViz.

### Mengatur posisi awal robot

Posisi awal adalah posisi robot setiap kali dijalankan. Simulasi mulai dari posisi ini, dan
robot asli langsung bergerak ke posisi ini begitu terhubung.

1. Jalankan slider: `./run.sh mock` (simulasi) atau `./run.sh esp32` (robot asli).
2. Geser slider sampai robot berada di posisi yang kamu mau.
3. Klik **Simpan sebagai posisi awal**. Muncul jendela konfirmasi berisi sudut tiap joint.
   Klik **Yes**.
4. Baris status berubah hijau: `posisi awal disimpan ke ros2_control.xacro`.

Nilai `init` di [ros2_control.xacro](src/robotic_arm_pjbl_description/urdf/ros2_control.xacro)
otomatis berubah (dalam radian). Posisi awal baru **berlaku saat robot dijalankan ulang**:
tekan Ctrl+C, lalu jalankan `./run.sh` lagi. Tidak perlu build.

Supaya posisi awal ini juga terpakai di laptop lain, commit dan push file `ros2_control.xacro`.

---

## 5. Teleop keyboard

```bash
./run.sh mock keyboard     # simulasi    (menu nomor 2)
./run.sh esp32 keyboard    # robot asli  (menu nomor 6)
```

Klik dulu terminalnya (harus aktif), lalu tekan tombol. Tidak perlu Enter.

Ada dua mode, ganti dengan tombol **`m`**:
- **JOINT**: tiap tombol memutar satu joint.
- **XYZ**: tiap tombol menggeser ujung gripper ke arah x, y, atau z. Sudut joint dihitung otomatis dengan IK.

| Tombol | Mode JOINT | Mode XYZ |
|---|---|---|
| `q` / `a` | base + / − | x + / − |
| `w` / `s` | shoulder + / − | y + / − |
| `e` / `d` | elbow + / − | z + / − |
| `r` / `f` | wrist + / − | kemiringan gripper + / − |
| `t` / `g` | gripper buka / tutup | gripper buka / tutup |

| Tombol | Fungsi |
|---|---|
| `m` | ganti mode JOINT ↔ XYZ |
| `p` | (mode XYZ) kunci / bebaskan kemiringan gripper |
| `+` / `-` | perbesar / perkecil langkah (1, 2, 5, 10, 20 derajat atau mm) |
| `h` | home (semua joint 0) |
| `spasi` | berhenti di posisi sekarang |
| `Ctrl+C` | keluar |

---

## 6. Program perhitungan

Robot bergerak **otomatis** mengikuti titik-titik hasil perhitunganmu, tanpa slider.

**Jalankan.** Coba di simulasi dulu, baru di robot asli:
```bash
./run.sh mock program      # simulasi    (menu nomor 3)
./run.sh esp32 program     # robot asli  (menu nomor 7)
```

**Tulis perhitunganmu** di [send_trajectory.py](src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/send_trajectory.py),
di dalam fungsi `hitung_waypoint()`, di antara tanda `PERHITUNGAN ANDA DI SINI`.

Fungsi itu mengembalikan **daftar titik**. Setiap titik berisi 5 sudut dalam **radian**,
urutannya `[base, shoulder, elbow, wrist, gripper]`. Contoh menambah titik dari sudut
derajat:
```python
waypoints.append([math.radians(d) for d in (90, 45, 60, 30, 0)])
#                                 base shoulder elbow wrist gripper
```

Contoh bawaannya adalah **pick and place**: posisi x y z ujung gripper diubah jadi sudut joint
memakai inverse kinematics.

Pengaturan di bagian atas file yang sama:

| Nama | Arti | Default |
|---|---|---|
| `SEGMENT_S` | waktu pindah dari satu titik ke titik berikutnya (detik) | `3.0` |
| `HOME_DEG` | posisi awal dan akhir program (derajat) | `[90, 90, 90, 90]` |
| `GRIP_BUKA` / `GRIP_TUTUP` | sudut gripper buka / tutup | 0° / 30° |

**Yang tampil di terminal.** Pertama, tabel sudut hasil perhitungan dan posisi ujung gripper:
```
Sudut hasil perhitungan (derajat) dan posisi ujung gripper (mm):
  titik      base shoulder    elbow    wrist  gripper |     x mm     y mm     z mm
      1      90.0     90.0     90.0     90.0      0.0 |    -12.0     +5.6   +479.5
      2      44.9     57.0    115.6     62.4      0.0 |   -186.0   +186.0   +267.0
      3      45.0     39.2    120.2     65.4      0.0 |   -209.0   +207.0   +161.0
    ...
```
Lalu, selama robot bergerak, sudut aktual robot dicetak setiap 0,5 detik. Di akhir muncul
`Selesai, error_code = 0`, artinya semua titik berhasil dijalankan.

---

## 7. Kinematika (FK dan IK)

Menghitung dari terminal, **tanpa** menjalankan robot. Buka terminal baru, lalu jalankan
sekali dulu:
```bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
```

**Forward kinematics (FK)**: sudut joint (derajat) → posisi ujung gripper.
```bash
ros2 run robotic_arm_pjbl_kinematics fk 90 45 45 45     # base shoulder elbow wrist
```
```
Sudut joint (deg) : base=90.00  shoulder=45.00  elbow=45.00  wrist=45.00
Posisi TCP (m)    : x=-0.1666  y=+0.0018  z=+0.3883
Pitch gripper     : +44.98 deg
```

**Inverse kinematics (IK)**: posisi ujung gripper (meter) → sudut joint.
```bash
ros2 run robotic_arm_pjbl_kinematics ik -0.1666 0.0018 0.3883 --pitch 45
```
```
Status            : BERHASIL
Sudut joint (deg) : base=90.00  shoulder=44.96  elbow=44.92  wrist=44.99
Error             : posisi 0.037 mm, pitch 0.012 deg
```
`--pitch` adalah kemiringan gripper dalam derajat (0 = mendatar, −90 = menghadap bawah), dan
boleh tidak diisi. Kalau hasilnya `GAGAL`, titiknya di luar jangkauan robot.

### Persamaan FK dan IK

Panjang dalam mm: tinggi J2 dari lantai 66,2; lengan J2→J3 125; lengan J3→J4 124,8;
J4→ujung gripper 116,73; geser mendatar ujung gripper −20.
θ1–θ4 = sudut base, shoulder, elbow, wrist; φ = kemiringan gripper.

**Forward kinematics (FK)**

$$X = \cos\theta_1\,[\,125\cos\theta_2 + 124{,}8\cos(\theta_2+\theta_3) + 116{,}73\cos(\theta_2+\theta_3+\theta_4) - 20\,]$$

$$Y = \sin\theta_1\,[\,125\cos\theta_2 + 124{,}8\cos(\theta_2+\theta_3) + 116{,}73\cos(\theta_2+\theta_3+\theta_4) - 20\,]$$

$$Z = 66{,}2 + 125\sin\theta_2 + 124{,}8\sin(\theta_2+\theta_3) + 116{,}73\sin(\theta_2+\theta_3+\theta_4)$$

**Inverse kinematics (IK)**

| Langkah | Persamaan |
|---|---|
| J1 | $\theta_1 = \mathrm{atan2}(Y, X)$ |
| Jarak mendatar | $r' = \sqrt{X^2 + Y^2} + 20$ |
| Tinggi relatif J2 | $z' = Z - 66{,}2$ |
| Wrist center mendatar | $r_w = r' - 116{,}73\cos\phi$ |
| Wrist center vertikal | $z_w = z' - 116{,}73\sin\phi$ |
| J3 | $\theta_3 = \cos^{-1}\left(\dfrac{r_w^2 + z_w^2 - 125^2 - 124{,}8^2}{2(125)(124{,}8)}\right)$ |
| J2 | $\theta_2 = \mathrm{atan2}(z_w, r_w) - \mathrm{atan2}(124{,}8\sin\theta_3,\ 125 + 124{,}8\cos\theta_3)$ |
| J4 | $\theta_4 = \phi - \theta_2 - \theta_3$, dengan $\phi = 0°$ |

Catatan tulisan tangan aslinya:

![Persamaan FK dan IK](docs/images/FK_IK.jpeg)

---

## 8. Check Connection

**Persiapan:**
- ESP32 sudah di-upload firmware dari proyek PlatformIO `ESP32_PJBL_Robot_ARM`.
- ESP32 dicolok ke laptop lewat port berlabel **USB**.
- Servo diberi **power supply sendiri 5–6 V (minimal ±5 A)**, dan **GND-nya disambung ke GND ESP32**.

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh uji          # 1. cek sambungan → harus muncul CONNECT
```

### Kalibrasi feedback servo (ADC)

Cukup sekali, atau setelah ganti servo. Dilakukan **tanpa ROS**, jadi matikan `./run.sh` dulu.

1. Buka **Serial Monitor** PlatformIO (115200).
2. **Topang lengan robot.** Saat kalibrasi, servo bergerak sendiri ke 45° lalu 135° (gripper 5° lalu 30°),
   kemudian kembali ke posisi semula.
3. Ketik perintah lalu **Enter**:

| Perintah | Fungsi |
|---|---|
| `K` | kalibrasi ADC semua servo, satu per satu |
| `K,2` | kalibrasi satu servo saja (nomor 1–5 = J1 base, J2 shoulder, J3 elbow, J4 wrist, J5 gripper) |
| `Z,2` | posisi servo J2 sekarang (atur dulu dengan tangan) dijadikan **0°** joint, sama seperti 0° di RViz. Servo lalu menahan posisi itu |
| `I` | tampilkan hasil kalibrasi dan pembacaan sekarang |

Hasil tiap servo `OK`, atau `GAGAL` disertai penyebabnya, misalnya `feedback tidak terbaca, cek kabel ADC`.

4. Hasilnya langsung dipakai, tapi **hilang kalau ESP32 mati**. Supaya permanen, salin 3 baris di bawah
   tulisan `SALIN KE main.cpp` ke bagian KONFIGURASI di `src/main.cpp`, lalu upload ulang.
5. Kalau sudut yang terbaca sudah benar, ubah `use_feedback` jadi `true` di
   [ros2_control.xacro](src/robotic_arm_pjbl_description/urdf/ros2_control.xacro).

Setelah perintah `K`, `Z`, atau `I`, data sudut (`S,...`) berhenti dikirim selama 20 detik supaya
hasilnya mudah dibaca di Serial Monitor.

---

## 9. Mau mengubah sesuatu?

| Yang mau diubah | Ubah di file | Catatan |
|---|---|---|
| Program gerak otomatis | [send_trajectory.py](src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/send_trajectory.py), fungsi `hitung_waypoint()` | [bagian 6](#6-program-perhitungan) |
| Posisi awal robot | tombol **Simpan sebagai posisi awal** di slider, atau nilai `init` di [ros2_control.xacro](src/robotic_arm_pjbl_description/urdf/ros2_control.xacro) | `init` dalam **radian** (derajat × 0.01745). Lihat [bagian 4](#mengatur-posisi-awal-robot) |
| Pakai feedback ADC atau tidak | [ros2_control.xacro](src/robotic_arm_pjbl_description/urdf/ros2_control.xacro), `use_feedback` | `true` setelah ADC dikalibrasi |
| Kecepatan maksimum teleop | [arm_interface.py](src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/arm_interface.py), `DEFAULT_MAX_SPEED` | rad/s, default 4.0 |
| Ukuran / batas sudut robot | [robot_body.urdf](src/robotic_arm_pjbl_description/urdf/robot_body.urdf) | FK, IK, dan RViz ikut berubah otomatis |
| Kalibrasi ADC dan posisi 0° servo | perintah `K` / `Z` lewat Serial Monitor, hasilnya disalin ke firmware `src/main.cpp` | [Kalibrasi feedback servo](#kalibrasi-feedback-servo-adc) |
| Pin servo, arah servo | firmware `src/main.cpp` di proyek PlatformIO | upload ulang ke ESP32 |
| Tampilan panel operator | [src/robotic_arm_pjbl_ui/web/](src/robotic_arm_pjbl_ui/web/) | cukup reload browser |

---

## 10. Kalau ada masalah

| Masalah | Solusi |
|---|---|
| `TIDAK CONNECT` / port tidak ditemukan | colok ulang kabel ke port **USB**, cek `ls /dev/ttyACM*` |
| `Permission denied` / tidak punya izin | `sudo usermod -aG dialout $USER`, lalu logout dan login lagi |
| `Port sedang dipakai` | matikan ROS (Ctrl+C) atau tutup Serial Monitor PlatformIO |
| Servo bergetar / ESP32 restart sendiri | power supply servo kurang kuat, atau GND belum disambung ke ESP32 |
| Servo tidak bergerak | cek power servo, lalu cek pin servo di firmware |
| Jendela slider tidak kelihatan | tekan `Alt+Tab`, sering tertutup RViz |
| Keyboard tidak merespons | klik dulu terminalnya supaya aktif |
| `Package ... not found` | jalankan `./run.sh build`, lalu `source ~/robotic_arm_pjbl_ws/install/setup.bash` |
| `No module named 'catkin_pkg'` saat build | pakai `./run.sh build`, jangan `colcon build` langsung |
| RViz / slider langsung mati di terminal VS Code | pakai `./run.sh` (sudah otomatis diperbaiki) atau terminal biasa (`Ctrl+Alt+T`) |

Masalah lain: lihat [Masalah yang Sering Muncul](docs/PANDUAN_LENGKAP.md#8-masalah-yang-sering-muncul).

---

## 11. Panel operator (UI web)

Semua pengoperasian robot dalam satu halaman browser, tanpa RViz dan tanpa slider terpisah:

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh ui           # panel saja, lalu nyalakan robot dari tab Sistem
./run.sh mock ui      # simulasi + panel
./run.sh esp32 ui     # robot asli + panel
```
Browser terbuka otomatis di **http://localhost:8080**. Tekan **Ctrl+C** di terminal untuk berhenti.

| Bagian panel | Fungsi |
|---|---|
| Digital twin 3D (tengah) | oranye = robot sekarang, biru = target, ungu = simulasi sequence |
| Tab **Joint** / **XYZ·IK** (kiri) | gerakkan per joint, atau ketik X Y Z (mm) + pitch dan dihitung dengan IK; ada jog dan klik titik di 3D |
| **Pratinjau** / **Langsung** (atas) | Pratinjau: coba dulu di bayangan, robot bergerak setelah **Enter**. Langsung: robot ikut slider |
| Tab **Posisi** | simpan dan panggil posisi |
| Tab **Sequence** | susun langkah, simulasikan, jalankan otomatis (ulang, jeda, per langkah, kecepatan) |
| Tab **Pick & Place** | sequence dibuat otomatis dari titik ambil dan titik taruh |
| Tab **Sistem** | nyalakan/matikan robot (simulasi, Gazebo, ESP32), uji port, pengaturan gripper dan batas Z |
| **STOP** (kanan atas, `Spasi`) | hentikan semua gerak |

Posisi dan sequence tersimpan di folder `data/`. Panduan lengkap panel:
[src/robotic_arm_pjbl_ui/README.md](src/robotic_arm_pjbl_ui/README.md).
