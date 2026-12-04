# Panduan Lengkap — Robotic Arm PjBL (ROS 2 Jazzy)

Versi singkatnya ada di [README](../README.md). Halaman ini berisi penjelasan lengkap tiap bagian.

Paket ROS 2 untuk lengan robot 4 DOF (base, shoulder, elbow, wrist) dengan gripper paralel.
Robot bisa ditampilkan di RViz, disimulasikan dengan *mock hardware* atau Gazebo Harmonic,
dijalankan sebagai robot asli lewat ESP32-S3, digerakkan lewat slider, keyboard, atau
program perhitungan sendiri, serta dihitung forward/inverse kinematics-nya.

## Daftar Isi

0. [Cara Cepat: `run.sh`](#0-cara-cepat-runsh)
1. [Struktur Paket](#1-struktur-paket)
2. [Instalasi dan Build](#2-instalasi-dan-build) — termasuk versi ROS yang didukung
3. [Uji Port ESP (Robot Asli)](#3-uji-port-esp-robot-asli) — cek ESP32-S3 sampai muncul CONNECT
4. [Membuka RViz Saja (Lihat Model)](#4-membuka-rviz-saja-lihat-model) — beda dengan bagian 5: [lihat tabel](#bagian-4-atau-bagian-5)
5. [Menjalankan Simulasi + Teleop](#5-menjalankan-simulasi--teleop)
6. [Kinematika (FK dan IK) dari Terminal](#6-kinematika-fk-dan-ik-dari-terminal)
7. [Mengubah Program Kinematika](#7-mengubah-program-kinematika)
8. [Masalah yang Sering Muncul](#8-masalah-yang-sering-muncul)

---

## 0. Cara Cepat: `run.sh`

Satu perintah, satu terminal. Script ini otomatis melakukan `source`, build pertama kali,
membereskan masalah GUI dari terminal VS Code, menjalankan robot, lalu menjalankan program.

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh [MODE] [PROGRAM] [PORT]
```

Ketik `./run.sh` tanpa argumen untuk menampilkan **menu bernomor** di terminal, lalu ketik
nomornya (Enter saja = simulasi + slider, `q` = keluar). `./run.sh help` menampilkan
penjelasan MODE/PROGRAM beserta daftar menunya.

| MODE | Arti |
|------|------|
| `mock` (default) | simulasi di RViz |
| `gazebo` | simulasi Gazebo Harmonic + RViz |
| `esp32` | robot asli lewat ESP32-S3 (`PORT` default `/dev/ttyACM0`) |
| `model` | lihat model saja di RViz + slider joint (tanpa controller, tanpa PROGRAM) |
| `build` | `colcon build` lalu selesai (perlu setelah menambah file baru) |
| `uji` | uji port ESP: muncul `CONNECT` jika ESP32-S3 terbaca dan membalas pesan; tanpa PORT dicari otomatis: `./run.sh uji [PORT]` (lihat bagian 3) |

| PROGRAM | Arti |
|---------|------|
| `slider` (default) | teleop slider |
| `keyboard` | teleop keyboard |
| `program` | perhitungan Anda di [send_trajectory.py](../src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/send_trajectory.py), tanpa slider (lihat 5.2 C) |
| `kosong` | hanya robot; program dijalankan sendiri di terminal lain |

Contoh:
```bash
./run.sh                           # tampilkan menu pilihan, lalu ketik nomornya
./run.sh mock                      # simulasi + slider
./run.sh gazebo keyboard           # Gazebo + teleop keyboard
./run.sh mock program              # uji perhitungan Anda di simulasi
./run.sh esp32 program             # robot asli menjalankan perhitungan Anda
./run.sh esp32 slider /dev/ttyACM1
./run.sh uji                       # uji port ESP (CONNECT) sebelum menjalankan esp32
```

Tekan **Ctrl+C** untuk mematikan semuanya. Setelah program selesai, robot tetap hidup
sampai Ctrl+C. Log robot (launch) disimpan di `log/run_launch.log`.

Bagian 2–5 di bawah menjelaskan perintah manual yang dijalankan script ini.

---

## 1. Struktur Paket

```
robotic_arm_pjbl_ws/
├── run.sh                              # perintah cepat (bagian 0)
└── src/
    ├── robotic_arm_pjbl_description/   # model robot: URDF/xacro, mesh STL, konfigurasi RViz
    ├── robotic_arm_pjbl_bringup/       # launch file, controllers.yaml, world Gazebo
    ├── robotic_arm_pjbl_control/       # teleop slider, teleop keyboard, program perhitungan, uji ESP32
    ├── robotic_arm_pjbl_kinematics/    # forward & inverse kinematics (Python)
    └── robotic_arm_pjbl_hardware/      # plugin ros2_control: komunikasi USB dengan ESP32-S3
```

Joint yang digerakkan servo:

| Joint           | Fungsi                                | Batas sudut            |
|-----------------|---------------------------------------|------------------------|
| `base`          | putar seluruh lengan (sumbu vertikal) | 0° .. 180°             |
| `shoulder`      | bahu                                  | 0° .. 180°             |
| `elbow`         | siku                                  | 0° .. 180°             |
| `wrist`         | pergelangan                           | 0° .. 180°             |
| `gripper_servo` | buka/tutup gripper                    | 0° .. 33° (0.5735 rad) |

Joint jari gripper lainnya mengikuti `gripper_servo` (mimic).

---

## 2. Instalasi dan Build

```
Belum punya ROS 2 ──► 2.2 Pasang Ubuntu 24.04 + ROS 2 Jazzy ──┐
                                                             ├──► 2.4 Ambil project ──► 2.5 Build ──► 2.7 Uji
Sudah punya ROS 2 ──► 2.3 Cek versinya harus Jazzy ───────────┘
```

### 2.1 Versi ROS yang didukung

| ROS 2 | Ubuntu | Status | Keterangan |
|-------|--------|--------|------------|
| **Jazzy Jalisco** | **24.04 Noble** | **Didukung, sudah diuji** | versi yang dipakai project ini (Gazebo Harmonic) |
| Kilted Kaiju | 24.04 Noble | kemungkinan perlu penyesuaian | memakai Gazebo Ionic dan `ros2_control` lebih baru; kemungkinan perlu penyesuaian |
| Rolling | 24.04 Noble | perlu menyesuaikan | API berubah terus; sebagian fungsi plugin ESP32 sudah ditandai *deprecated* |
| Humble Hawksbill | 22.04 Jammy | **Tidak didukung** | memakai Gazebo Fortress (bukan Harmonic) dan `ros2_control` versi lama; launch file dan plugin ESP32 project ini ditulis untuk Jazzy dan belum diuji di Humble |
| Iron, Galactic, Foxy | 22.04 / 20.04 | Tidak didukung | sudah tidak dirawat (*end of life*) |

Ringkasnya: **pakai Ubuntu 24.04 + ROS 2 Jazzy.** Laptop dengan Ubuntu 22.04 + Humble perlu
dipasang ulang ke Ubuntu 24.04.

Pengguna **Windows** bisa memakai **WSL2 dengan Ubuntu 24.04**: simulasi dan RViz berjalan,
tetapi untuk robot asli ESP32 perlu alat tambahan `usbipd-win` agar port USB terlihat di
WSL. Lebih mudah memakai Ubuntu langsung.

### 2.2 Belum punya ROS 2: pasang ROS 2 Jazzy

Pastikan Ubuntu-nya **24.04** (cek dengan `lsb_release -a`), lalu:

```bash
# 1. Aktifkan repositori universe
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe

# 2. Tambahkan sumber paket ROS 2
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# 3. Pasang ROS 2 Jazzy (desktop: termasuk RViz) + alat build
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools git

# 4. Aktifkan ROS otomatis di setiap terminal
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Unduhannya sekitar 2–3 GB. Langkah ini mengikuti
[panduan resmi ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html);
jika ada langkah yang gagal, cek panduan itu karena caranya kadang diperbarui.
Lanjut ke **2.4**.

### 2.3 Sudah punya ROS 2: cek versinya

```bash
ls /opt/ros
```

| Hasil | Tindakan |
|-------|----------|
| `jazzy` | lanjut ke **2.4** |
| `humble` atau lainnya | tidak cocok (lihat 2.1); perlu Ubuntu 24.04 + Jazzy (2.2) |
| beberapa versi sekaligus | pastikan `~/.bashrc` berisi `source /opt/ros/jazzy/setup.bash`, bukan versi lain |

Pastikan juga alat build sudah terpasang:
```bash
sudo apt install -y ros-dev-tools git
```

### 2.4 Ambil project dan pasang dependensinya



```bash
# 1. Login GitHub
sudo apt install -y gh
gh auth login            # GitHub.com → HTTPS → Yes → Login with a web browser

# 2. Ambil project
cd ~
git clone https://github.com/ryanlotus22/robotic_arm_pjbl_ws.git
cd robotic_arm_pjbl_ws

# 3. Pasang semua dependensi project (Gazebo, ros2_control, dll.)
source /opt/ros/jazzy/setup.bash
sudo rosdep init         # cukup sekali seumur instalasi, abaikan jika sudah pernah
rosdep update
rosdep install --from-paths src --ignore-src -y

# 4. Izin akses USB untuk ESP32 (cukup sekali, lalu LOGOUT dan login lagi)
sudo usermod -aG dialout $USER
```

Jika `rosdep` bermasalah, pasang manual:

```bash
sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control ros-jazzy-ros-gz python3-numpy python3-tk
```

### 2.5 Build workspace

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh build
```
atau manual:
```bash
cd ~/robotic_arm_pjbl_ws
colcon build --symlink-install
```

`--symlink-install` membuat perubahan pada file Python, URDF, dan RViz langsung berlaku
tanpa build ulang. Build ulang hanya perlu jika menambah **file baru** atau mengubah
`setup.py` / `CMakeLists.txt` / file C++ (paket `robotic_arm_pjbl_hardware`). Setelah
`git pull` yang membawa paket atau file baru, build ulang juga.

### 2.6 Source workspace (WAJIB di setiap terminal baru)

Tidak perlu jika memakai `./run.sh`, karena script itu sudah melakukannya.

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
```

Baris kedua (`install/setup.bash`) **wajib**. Tanpa itu, semua perintah paket ini
(`teleop_slider`, `teleop_keyboard`, `fk`, `ik`, launch file) gagal dengan pesan:
```
Package 'robotic_arm_pjbl_control' not found
```

Agar tidak perlu mengetik ulang di setiap terminal, tambahkan ke `~/.bashrc`
(cukup sekali), lalu tutup dan buka lagi terminalnya:
```bash
echo 'source ~/robotic_arm_pjbl_ws/install/setup.bash' >> ~/.bashrc
```

### 2.7 Uji instalasi (tanpa ESP32)

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh model                # RViz + model robot muncul
./run.sh mock                 # simulasi + jendela teleop slider; geser → robot bergerak
./run.sh mock program         # robot bergerak sendiri (contoh pick and place)
```

Jika ketiganya berjalan, instalasi berhasil. Untuk robot asli, colokkan ESP32 yang sudah
diisi firmware, lalu uji portnya dulu sampai muncul CONNECT (bagian 3) sebelum `./run.sh esp32`.

| Masalah saat instalasi | Solusi |
|------------------------|--------|
| `Unable to locate package ros-jazzy-...` | Ubuntu bukan 24.04, atau langkah 2.2 nomor 2 terlewat |
| `git clone` meminta password / *Repository not found* | belum `gh auth login`, atau undangan kolaborator belum diterima |
| `No module named 'catkin_pkg'` saat build | pakai `./run.sh build` (lihat bagian 8) |
| `Permission denied: /dev/ttyACM0` | langkah 2.4 nomor 4 belum dilakukan, atau belum logout-login |

---

## 3. Uji Port ESP (Robot Asli)

Bagian ini **bukan** bagian instalasi. Uji instalasi (2.7) memeriksa ROS dan simulasi di
laptop dan cukup dilakukan sekali. Uji port ESP memeriksa sambungan laptop ke ESP32-S3 dan
dilakukan **setiap kali memakai robot asli**.

|                 | Uji instalasi (2.7)                              | Uji port ESP (bagian ini)                    |
|-----------------|--------------------------------------------------|----------------------------------------------|
| Yang diuji      | ROS 2, build workspace, RViz, simulasi           | kabel USB, port, firmware ESP32-S3           |
| Butuh ESP32?    | tidak                                            | ya, tercolok ke port berlabel **USB**        |
| Perintah        | `./run.sh model`, `./run.sh mock`, `./run.sh mock program` | `./run.sh uji`                          |
| Berhasil jika   | RViz terbuka dan robot simulasi bergerak         | muncul pesan **CONNECT**                     |
| Kapan           | sekali, setelah instalasi atau `git pull`        | setiap memakai robot asli, setelah upload firmware, ganti kabel, atau pindah laptop |
| Servo bergerak? | tidak ada servo                                  | tidak                                        |

Urutan memakai robot asli:
```
3.1  ./run.sh uji            → muncul CONNECT                 (servo tidak bergerak)
3.4  ./run.sh esp32 kosong   → plugin ROS + controller        (servo ke posisi awal)
3.5  ./run.sh esp32          → gerakkan pelan dengan slider   (servo bergerak)
```

### 3.1 Menjalankan uji port

**Matikan ROS dan tutup Serial Monitor dulu**: port ESP32 hanya bisa dipakai satu program.

```bash
./run.sh uji                    # cari port ESP otomatis (/dev/ttyACM* dan /dev/ttyUSB*)
./run.sh uji /dev/ttyACM1       # uji satu port tertentu
```
atau tanpa script: `ros2 run robotic_arm_pjbl_control uji_esp32 [--port /dev/ttyACM1]`.

ROS mengirim pesan `T,Halo ESP32 dari ROS 2` ke port tersebut. ESP32 membalas bahwa pesannya
diterima dan buzzer berbunyi bip singkat. Servo tidak bergerak.

Contoh hasil **berhasil**:
```
Uji port /dev/ttyACM1
  Port terbaca
  ROS 2 -> ESP32 : Halo ESP32 dari ROS 2
  ESP32 -> ROS 2 : ESP32-S3 menerima pesan: Halo ESP32 dari ROS 2

CONNECT: ESP32-S3 terhubung di /dev/ttyACM1
Jalankan robot: ./run.sh esp32 slider /dev/ttyACM1
```

Contoh hasil **gagal** (port salah / ESP32 belum dicolok):
```
Uji port /dev/ttyACM0
  Port /dev/ttyACM0 tidak ditemukan.
  Colokkan ESP32 ke port "USB", lalu cek: ls /dev/ttyACM* /dev/ttyUSB*

TIDAK CONNECT: ESP32-S3 belum terhubung, perbaiki sesuai petunjuk di atas.
```

### 3.2 Jika TIDAK CONNECT

| Pesan jika gagal | Penyebab dan solusi |
|------------------|---------------------|
| `Tidak ada port USB ESP` / `Port ... tidak ditemukan` | kabel belum dicolok / salah port: cek `ls /dev/ttyACM*`, colokkan ke port berlabel **USB** |
| `Tidak punya izin membuka ...` | tambahkan grup `dialout` (bagian 2.4 nomor 4) |
| `Port sedang dipakai program lain` | matikan ROS (Ctrl+C) atau tutup Serial Monitor |
| `ESP32 mengirim data sudut, tetapi tidak membalas pesan uji` | firmware versi lama: upload firmware terbaru |
| `Tidak ada balasan dari ESP32` | firmware belum di-upload, salah port, atau *USB CDC On Boot* belum aktif |

### 3.3 Firmware dan pesan USB

**Firmware harus versi terbaru.** Balasan pesan uji baru ada di firmware yang mengenal
pesan `T`. Jika ESP32 diprogram ulang (dari Linux maupun Windows) dengan firmware lama, ROS
tetap bisa menggerakkan robot, tetapi `./run.sh uji` akan menampilkan
`ESP32 mengirim data sudut, tetapi tidak membalas pesan uji`.

Pesan yang lewat USB (115200 baud, satu pesan per baris):

| Arah | Pesan | Arti |
|------|-------|------|
| ROS → ESP32 | `T,<pesan>` | pesan uji port (`./run.sh uji`); servo tidak bergerak |
| ESP32 → ROS | `T,ESP32-S3 menerima pesan: <pesan>` | balasan pesan uji, buzzer bip singkat |
| ROS → ESP32 | `C,<base>,<shoulder>,<elbow>,<wrist>,<gripper>` | sudut target joint (derajat), 100 Hz saat robot berjalan |
| ESP32 → ROS | `S,<base>,<shoulder>,<elbow>,<wrist>,<gripper>` | sudut terukur dari ADC (derajat), 100 Hz |
| ROS → ESP32 | `R` | minta nilai ADC mentah (kalibrasi) |
| ESP32 → ROS | `R,<adc0>,<adc1>,<adc2>,<adc3>,<adc4>` | jawaban `R` |
| Serial Monitor → ESP32 | `K` / `K,<n>` | kalibrasi ADC semua servo / servo n (1–5); servo bergerak ke 45° dan 135° |
| Serial Monitor → ESP32 | `Z` / `Z,<n>` | posisi servo sekarang dijadikan 0° joint (`OFFSET`) |
| Serial Monitor → ESP32 | `I` | tampilkan kalibrasi dan pembacaan ADC sekarang |

Pesan `T` juga bisa dicoba manual: buka Serial Monitor (115200, akhir baris *Newline*), kirim
`T,halo`, dan ESP32 membalas `T,ESP32-S3 menerima pesan: halo`.

**Kalibrasi ADC** (tanpa ROS): buka Serial Monitor (115200), topang lengan robot, lalu kirim `K`.
Setiap servo digerakkan ke dua sudut (45° = 1000 µs dan 135° = 2000 µs; gripper 5° dan 30°),
ADC dibaca rata-rata 32 sampel di tiap sudut, lalu `ADC_AT_0` dan `ADC_AT_180` dihitung dari
garis lurus lewat kedua titik itu. Servo kembali ke posisi semula lalu dilepas (PWM mati).
Selisih ADC di bawah 20 atau ADC mentok 0/4095 dilaporkan `GAGAL` (cek kabel / tegangan
feedback maksimal 3,3 V). `Z,<n>` menjadikan posisi servo sekarang sebagai 0° joint (`OFFSET`).
Hasilnya langsung dipakai (RAM); agar permanen, salin baris `SALIN KE main.cpp` ke firmware
lalu upload ulang. Langkah lengkapnya ada di README bagian *Kalibrasi feedback servo (ADC)*.

### 3.4 Setelah CONNECT: uji lewat ROS (servo ke posisi awal)

```bash
./run.sh esp32 kosong                 # atau: ./run.sh esp32 kosong /dev/ttyACM1
```
Robot dijalankan tanpa teleop. Harus muncul `>> Menunggu arm_controller siap ... siap`, dan
di `log/run_launch.log` ada baris `ESP32 terhubung di /dev/ttyACM...`. Di terminal lain:
```bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
ros2 topic hz /joint_states                                  # sekitar 100 Hz
ros2 topic echo --once /joint_states --field position        # sudut (radian) dari ADC
```
Saat terhubung, servo langsung bergerak ke **posisi awal** (`init` di
[ros2_control.xacro](../src/robotic_arm_pjbl_description/urdf/ros2_control.xacro), dalam radian).

Selama `use_feedback` di file yang sama bernilai `false`, RViz menampilkan posisi **perintah**,
bukan hasil ADC. Setelah kabel feedback ADC benar dan sudah dikalibrasi, ubah ke `true`, lalu
bandingkan pose robot di RViz dengan posisi lengan yang sebenarnya: keduanya harus sama. Jika
berbeda, kalibrasi ADC atau `DIR` / `OFFSET` di firmware belum benar.

### 3.5 Setelah itu: gerakkan pelan

```bash
./run.sh esp32 slider                 # atau: ./run.sh esp32 slider /dev/ttyACM1
```
Geser satu slider sedikit demi sedikit dan pastikan arah gerak servo sama dengan RViz. Untuk
gerak lebih pelan, jalankan teleop manual dengan `--ros-args -p max_speed:=0.5` (lihat 5.2).
Setelah semua arah benar, baru jalankan program perhitungan (`./run.sh esp32 program`).

---

## Bagian 4 atau Bagian 5?

Keduanya sama-sama membuka RViz, tetapi tujuannya berbeda. **Pilih salah satu, jangan
dijalankan bersamaan**: keduanya mengirim posisi joint, sehingga robot di RViz akan
berkedip/melompat.

| | **3. Membuka RViz saja** | **4. Simulasi + teleop** |
|---|---|---|
| Tujuan | **melihat** model robot | **menjalankan** robot (simulasi atau asli) |
| Perintah | `display.launch.py` | `bringup.launch.py` |
| Cara cepat | `./run.sh model` | `./run.sh mock` / `gazebo` / `esp32` |
| Yang berjalan | RViz + jendela **slider joint bawaan** | RViz + controller `arm_controller` (+ Gazebo / ESP32) |
| Penggerak robot | slider joint bawaan, langsung mengubah tampilan | `teleop_slider`, `teleop_keyboard`, atau program perhitungan |
| Batas kecepatan & gerakan halus | tidak ada (robot langsung melompat) | ada (diatur controller) |
| Robot asli (ESP32) | tidak bisa | bisa (`use_hardware:=true`) |
| Dipakai untuk | cek URDF, ukuran link, arah sumbu joint | uji teleop, perhitungan, robot asli |

Ada dua slider yang berbeda:
- **Slider joint bawaan** (*Joint State Publisher GUI*, bagian 4): hanya mengubah tampilan RViz.
- **Teleop slider** (`teleop_slider`, bagian 5.2): mengirim perintah ke controller, jadi
  bisa menggerakkan robot simulasi maupun robot asli.

---

## 4. Membuka RViz Saja (Lihat Model)

Untuk **melihat** model robot dan memutar joint-nya dengan slider joint bawaan. Tidak perlu
menjalankan simulasi lebih dulu, dan tidak ada controller, sehingga teleop, program
perhitungan, dan ESP32 **tidak bisa** dipakai di sini (pakai bagian 5).

```bash
./run.sh model
```
atau manual:
```bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
ros2 launch robotic_arm_pjbl_description display.launch.py
```

Akan terbuka:
- **RViz**: tampilan 3D robot.
- **Joint State Publisher GUI**: jendela slider untuk setiap joint. Geser slider →
  robot di RViz langsung bergerak.

Perintah ini sudah menjalankan semua yang dibutuhkan RViz (`robot_state_publisher` +
slider), karena itu robot langsung tampil tanpa pesan *No transform*.

---

## 5. Menjalankan Simulasi + Teleop

Untuk **menjalankan** robot: simulasi (mock atau Gazebo) atau robot asli (ESP32-S3), lalu
menggerakkannya dengan teleop atau program perhitungan. Semuanya membutuhkan
`arm_controller` (ros2_control), jadi jalankan robotnya lebih dulu (5.1), lalu teleop di
terminal lain (5.2). Dengan `./run.sh`, keduanya cukup satu perintah (bagian 0).

### 5.1 Terminal 1 — jalankan robot (RViz ikut terbuka)

Pilih salah satu:

**A. Simulasi mock** (tanpa fisika, paling ringan)
```bash
ros2 launch robotic_arm_pjbl_bringup bringup.launch.py
```

**B. Gazebo Harmonic (dengan fisika) — Gazebo dan RViz ikut terbuka**
```bash
ros2 launch robotic_arm_pjbl_bringup bringup.launch.py use_sim:=true
```
(Jika hanya ingin Gazebo tanpa RViz, tambahkan `rviz:=false`.)

**C. Robot asli lewat ESP32-S3** (ESP32 sudah diisi firmware dari proyek PlatformIO
`~/Documents/PlatformIO/Projects/ESP32_PJBL_Robot_ARM`, di luar repo ini, dan tercolok USB)
```bash
ros2 launch robotic_arm_pjbl_bringup bringup.launch.py use_hardware:=true serial_port:=/dev/ttyACM0
```
Log `ESP32 terhubung di /dev/ttyACM0` menandakan koneksi berhasil. Cek nama port dengan
`ls /dev/ttyACM* /dev/ttyUSB*`. Sebelum menjalankan robot asli, **uji portnya dulu**
dengan `./run.sh uji` sampai muncul CONNECT (lihat bagian 3).

Argumen `bringup.launch.py`:

| Argumen        | Default         | Arti                                          |
|----------------|-----------------|-----------------------------------------------|
| `use_sim`      | `false`         | `true` = Gazebo, `false` = mock / ESP32       |
| `use_hardware` | `false`         | `true` = robot asli lewat ESP32-S3            |
| `serial_port`  | `/dev/ttyACM0`  | port USB ESP32-S3                             |
| `rviz`         | `true`          | buka RViz atau tidak                          |
| `world`        | `arm_world.sdf` | file world Gazebo                             |

Contoh mock tanpa RViz: `ros2 launch robotic_arm_pjbl_bringup bringup.launch.py rviz:=false`

### 5.2 Terminal 2 — teleop

Buka **terminal baru** (robot di terminal 1 tetap dibiarkan berjalan), lalu
**source dulu** workspace di terminal ini (lihat 2.6):

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
```

Pakai **salah satu** teleop saja. Jangan jalankan slider dan keyboard bersamaan, karena
targetnya akan saling bertabrakan.

**A. Teleop slider** (jendela berisi slider per joint)
```bash
ros2 run robotic_arm_pjbl_control teleop_slider
```
Jika muncul `Package 'robotic_arm_pjbl_control' not found`, berarti baris `source`
di atas belum dijalankan di terminal tersebut.

Akan muncul jendela terpisah berjudul **"Teleop Robotic Arm PjBL"**. Terminalnya sendiri
tidak menampilkan tulisan apa-apa, itu normal. Jika jendelanya tidak terlihat, kemungkinan
tertutup jendela RViz: tekan `Alt+Tab` atau klik ikonnya di dock.

Perhatikan **baris status** di bagian bawah jendela:

| Status | Arti |
|--------|------|
| `terhubung ke arm_controller: geser slider ...` (abu-abu) | siap, geser slider → lengan di RViz bergerak |
| `menunggu /joint_states dari controller ...` | simulasi belum berjalan / belum siap |
| `arm_controller belum aktif, ...` (merah) | simulasi belum berjalan, atau yang berjalan `display.launch.py` |

Jendela juga menampilkan sudut aktual dan posisi TCP (ujung gripper). Tombol
**Home** mengembalikan semua joint ke 0, tombol **Samakan dengan robot** mengisi slider
dengan posisi robot sekarang.

Tombol **Simpan sebagai posisi awal** menulis posisi slider sekarang ke nilai `init` di
[ros2_control.xacro](../src/robotic_arm_pjbl_description/urdf/ros2_control.xacro) (radian),
setelah konfirmasi. Posisi awal baru berlaku saat robot dijalankan ulang: simulasi mulai
dari posisi itu, dan robot asli bergerak ke posisi itu begitu terhubung. Tombol
**Ke posisi awal** menggerakkan robot ke posisi awal yang tersimpan. Penyimpanan dan
pembacaan ada di
[posisi_awal.py](../src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/posisi_awal.py).

**B. Teleop keyboard** (langsung dari terminal)
```bash
ros2 run robotic_arm_pjbl_control teleop_keyboard
```

| Tombol    | Mode JOINT            | Mode XYZ (IK, frame `base_link`) |
|-----------|-----------------------|----------------------------------|
| `q` / `a` | base + / −            | x + / −                          |
| `w` / `s` | shoulder + / −        | y + / −                          |
| `e` / `d` | elbow + / −           | z + / −                          |
| `r` / `f` | wrist + / −           | pitch gripper + / −              |
| `t` / `g` | gripper buka / tutup  | gripper buka / tutup             |

| Tombol   | Fungsi                                       |
|----------|----------------------------------------------|
| `m`      | ganti mode JOINT ↔ XYZ                       |
| `p`      | mode XYZ: kunci / bebaskan pitch gripper     |
| `+` / `-`| perbesar / perkecil langkah (1–20° atau 1–20 mm) |
| `h`      | home (semua joint 0)                         |
| `spasi`  | berhenti di posisi sekarang                  |
| `Ctrl-C` | keluar                                       |

Terminal teleop keyboard harus **aktif/terfokus** saat menekan tombol.

**Mengatur kecepatan** (berlaku untuk slider dan keyboard), dalam rad/s, default 4.0:
```bash
ros2 run robotic_arm_pjbl_control teleop_slider --ros-args -p max_speed:=0.5
```

**C. Program perhitungan sendiri** (robot bergerak otomatis, tanpa slider)
```bash
ros2 run robotic_arm_pjbl_control send_trajectory
```
Atau sekaligus dengan robotnya: `./run.sh mock program` (simulasi) /
`./run.sh esp32 program` (robot asli).

Isi perhitungan Anda di fungsi `hitung_waypoint()` pada
[send_trajectory.py](../src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/send_trajectory.py),
di antara tanda `PERHITUNGAN ANDA DI SINI`. Fungsi itu mengembalikan daftar titik; setiap
titik = 5 sudut joint dalam **radian** dengan urutan `[base, shoulder, elbow, wrist, gripper]`.
Contoh bawaannya *pick and place*: posisi XYZ ujung gripper diubah menjadi sudut lewat
`inverse_kinematics()`. Untuk rumus sendiri (misalnya DH), hitung sudutnya lalu tambahkan
langsung ke daftar. Waktu per titik diatur lewat `SEGMENT_S` (default 3 detik).

Uji dulu di simulasi (`mock`), baru di robot asli (`esp32`): perhitungannya tidak perlu diubah.

---

## 6. Kinematika (FK dan IK) dari Terminal

Perintah ini **tidak** membutuhkan simulasi berjalan, cukup workspace sudah di-source.
Satuan input: sudut dalam **derajat**, posisi dalam **meter** (frame `base_link`).

### 6.1 Forward kinematics (sudut → posisi TCP)

```bash
ros2 run robotic_arm_pjbl_kinematics fk 90 45 45 45
```
Urutan sudut: `base shoulder elbow wrist`. Contoh hasil:
```
Sudut joint (deg) : base=90.00  shoulder=45.00  elbow=45.00  wrist=45.00
Posisi TCP (m)    : x=-0.1666  y=+0.0018  z=+0.3883
Pitch gripper     : +44.98 deg
```

Tambahkan `--chain` untuk menampilkan posisi dan sumbu setiap joint yang dibaca dari URDF:
```bash
ros2 run robotic_arm_pjbl_kinematics fk --chain
```

### 6.2 Inverse kinematics (posisi TCP → sudut)

```bash
ros2 run robotic_arm_pjbl_kinematics ik -0.1666 0.0018 0.3883
```

Dengan sudut gripper tertentu (`--pitch`, derajat: 0 = mendatar, −90 = menghadap bawah):
```bash
ros2 run robotic_arm_pjbl_kinematics ik -0.1666 0.0018 0.3883 --pitch 45
```
Contoh hasil:
```
Status            : BERHASIL
Sudut joint (deg) : base=90.00  shoulder=44.96  elbow=44.92  wrist=44.99
Error             : posisi 0.037 mm, pitch 0.012 deg
```

Opsi `--seed` memberi tebakan awal sudut (derajat), misalnya posisi robot sekarang:
```bash
ros2 run robotic_arm_pjbl_kinematics ik -0.1666 0.0018 0.3883 --seed 90 40 40 40
```

Jika hasilnya `GAGAL`, target berada di luar jangkauan atau butuh sudut di luar batas
0°–180°. Program tetap menampilkan solusi terdekat.

### 6.3 Memakai dari Python

```python
import numpy as np
from robotic_arm_pjbl_kinematics import (forward_kinematics, inverse_kinematics,
                                         load_robot_chain, tcp_pitch)

chain = load_robot_chain()                       # baca ukuran robot dari URDF
T = forward_kinematics(chain, np.radians([90, 45, 45, 45]))
print('posisi TCP:', T[:3, 3])

hasil = inverse_kinematics(chain, [-0.1666, 0.0018, 0.3883], pitch=np.radians(45))
if hasil.success:
    print('sudut (deg):', np.degrees(hasil.q))
```

---

## 7. Mengubah Program Kinematika

Semua file ada di
[src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/](../src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/).
Setiap file sudah diberi komentar `#`. Bagian yang aman diubah ditandai
**`BISA DIUBAH`** atau **`KONSTANTA YANG BISA DIUBAH`**.

| File | Isi |
|------|-----|
| [robot_model.py](../src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/robot_model.py) | membaca URDF dan menyusun rantai joint |
| [forward_kinematics.py](../src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/forward_kinematics.py) | sudut → posisi TCP, dan sudut pitch gripper |
| [inverse_kinematics.py](../src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/inverse_kinematics.py) | posisi TCP → sudut (metode numerik) |
| [cli.py](../src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/cli.py) | perintah terminal `fk` dan `ik` |

### Ingin mengubah apa? Ubah di mana?

| Yang ingin diubah | Tempat mengubah |
|---|---|
| Panjang link / posisi joint | `<origin xyz="...">` joint di [robot_body.urdf](../src/robotic_arm_pjbl_description/urdf/robot_body.urdf) |
| Arah sumbu putar joint | `<axis xyz="...">` di `robot_body.urdf` |
| Batas sudut joint | `<limit lower=".." upper="..">` di `robot_body.urdf` (radian) |
| Posisi titik ujung gripper (TCP) | joint `gripper_tcp_joint` di [robotic_arm_pjbl.urdf.xacro](../src/robotic_arm_pjbl_description/urdf/robotic_arm_pjbl.urdf.xacro) |
| Ketelitian IK | `tol_position`, `tol_pitch` di `inverse_kinematics.py` |
| IK sering gagal | naikkan `attempts` atau `max_iterations` di `inverse_kinematics.py` |
| IK lebih mementingkan posisi / sudut gripper | `PITCH_WEIGHT` di `inverse_kinematics.py` |
| IK tidak stabil / melompat | turunkan `MAX_STEP`, atau naikkan `damping` |

**Penting:** ukuran robot **tidak** ditulis di program Python, tetapi dibaca dari URDF.
Jadi jika URDF diubah, kinematika, RViz, Gazebo, dan teleop otomatis memakai ukuran baru.

### Cek setelah mengubah

```bash
# 1. FK lalu IK harus kembali ke sudut yang sama
ros2 run robotic_arm_pjbl_kinematics fk 90 45 45 45
ros2 run robotic_arm_pjbl_kinematics ik <x> <y> <z> --pitch <pitch dari fk>

# 2. Uji gaya penulisan dan unit test
cd ~/robotic_arm_pjbl_ws
colcon test --packages-select robotic_arm_pjbl_kinematics robotic_arm_pjbl_control
colcon test-result --verbose
```

---

## 8. Masalah yang Sering Muncul

### RViz / slider langsung mati saat dijalankan dari terminal VS Code

Muncul error seperti
`symbol lookup error: /snap/core20/.../libpthread.so.0` atau
`GLib-GIO-ERROR ... Settings schema`. Penyebabnya VS Code versi **snap** membawa
variabel lingkungan snap ke terminal. Solusi:

- Pakai `./run.sh` (bagian 0), yang sudah membereskan ini otomatis, **atau**
- Jalankan dari terminal biasa (GNOME Terminal, `Ctrl+Alt+T`), **atau**
- Di terminal VS Code, jalankan dulu:
  ```bash
  unset GTK_PATH GTK_EXE_PREFIX GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR \
        GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR GTK_IM_MODULE_FILE LOCPATH
  export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
  export XDG_CONFIG_DIRS="$XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG"
  ```

### Jendela teleop slider tidak muncul

- Tekan `Alt+Tab`: jendela **"Teleop Robotic Arm PjBL"** sering tertutup jendela RViz.
- Lihat terminal tempat menjalankan slider:
  - `Package 'robotic_arm_pjbl_control' not found` → terminal belum di-source (langkah 2.6).
  - error `symbol lookup` / `GLib` / `display` → lihat masalah VS Code snap di atas,
    atau jalankan dari terminal biasa (`Ctrl+Alt+T`).
- Cek apakah prosesnya berjalan: `pgrep -af teleop_slider`

### Teleop berjalan tetapi robot tidak bergerak

- Pastikan simulasi (bagian 5.1) berjalan, bukan `display.launch.py`.
- Cek controller aktif: `ros2 topic list | grep arm_controller`
- Pastikan hanya satu teleop yang berjalan.

### `Package 'robotic_arm_pjbl_...' not found`

Workspace belum di-source di terminal itu. `~/.bashrc` biasanya hanya berisi
`source /opt/ros/jazzy/setup.bash` (ROS saja), **bukan** workspace ini. Jalankan:
```bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
```
Agar permanen, tambahkan baris itu ke `~/.bashrc` (lihat langkah 2.6).

Jika masih muncul setelah di-source, build ulang workspace: `./run.sh build`
di folder `~/robotic_arm_pjbl_ws`.

### `colcon build` gagal: `No module named 'catkin_pkg'`

`python3` di terminal mengarah ke Python lain (misalnya di `~/.local/bin`) yang tidak punya
modul ROS. Pakai `./run.sh build`, atau build manual dengan Python sistem:
```bash
export PATH=/usr/bin:$PATH
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### Robot asli: `Tidak ada data dari ESP32` / `Gagal membuka /dev/ttyACM0`

- Jalankan `./run.sh uji` (bagian 3): harus muncul `CONNECT: ESP32-S3 terhubung di ...`.
  Jika `TIDAK CONNECT`, pesan di atasnya menunjukkan masalahnya.
- `tidak membalas pesan uji` → firmware di ESP32 versi lama: upload firmware terbaru.
- Cek port: `ls /dev/ttyACM* /dev/ttyUSB*`, lalu pakai nama yang muncul
  (`./run.sh esp32 slider /dev/ttyACM1`).
- `Permission denied` → user belum masuk grup `dialout`:
  `sudo usermod -aG dialout $USER`, lalu logout dan login lagi.
- Port ada tetapi tidak ada data → firmware ESP32 belum di-upload, atau
  *USB CDC On Boot* belum aktif (di PlatformIO sudah diatur lewat `build_flags` di `platformio.ini`).
- Tutup Serial Monitor PlatformIO: port hanya bisa dibuka satu program.

### File `.xacro` / `.urdf` tidak berwarna di VS Code

Klik **Plain Text** di pojok kanan bawah, pilih **XML**. Agar permanen, tambahkan ke
settings VS Code (`Ctrl+Shift+P` → *Preferences: Open User Settings (JSON)*):
```json
"files.associations": { "*.xacro": "xml", "*.urdf": "xml", "*.sdf": "xml" }
```

### TF di RViz terlihat berantakan

URDF hasil ekspor CAD memiliki frame untuk setiap part. Konfigurasi RViz bawaan
([display.rviz](../src/robotic_arm_pjbl_description/rviz/display.rviz)) hanya menampilkan
frame penting: `world`, `base_link`, sumbu keempat joint, dan `gripper_tcp`.
Untuk melihat semua frame, kosongkan **TF → Filter (whitelist)** di panel kiri RViz.
