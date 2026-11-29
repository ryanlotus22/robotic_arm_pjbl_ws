# Robotic Arm PjBL — ROS 2 Jazzy

Paket ROS 2 untuk lengan robot 4 DOF (base, shoulder, elbow, wrist) dengan gripper paralel.
Robot bisa ditampilkan di RViz, disimulasikan dengan *mock hardware* atau Gazebo Harmonic,
digerakkan lewat slider atau keyboard, serta dihitung forward/inverse kinematics-nya.

## Daftar Isi

1. [Struktur Paket](#1-struktur-paket)
2. [Persiapan dan Build](#2-persiapan-dan-build)
3. [Menampilkan Model di RViz (slider sederhana)](#3-menampilkan-model-di-rviz-slider-sederhana)
4. [Menjalankan Simulasi + Teleop](#4-menjalankan-simulasi--teleop)
5. [Kinematika (FK dan IK) dari Terminal](#5-kinematika-fk-dan-ik-dari-terminal)
6. [Mengubah Program Kinematika](#6-mengubah-program-kinematika)
7. [Masalah yang Sering Muncul](#7-masalah-yang-sering-muncul)

---

## 1. Struktur Paket

```
robotic_arm_pjbl_ws/
└── src/
    ├── robotic_arm_pjbl_description/   # model robot: URDF/xacro, mesh STL, konfigurasi RViz
    ├── robotic_arm_pjbl_bringup/       # launch file, controllers.yaml, world Gazebo
    ├── robotic_arm_pjbl_control/       # teleop slider, teleop keyboard, kirim trajectory
    └── robotic_arm_pjbl_kinematics/    # forward & inverse kinematics (Python)
```

Joint yang digerakkan servo:

| Joint           | Fungsi                | Batas sudut          |
|-----------------|-----------------------|----------------------|
| `base`          | putar lengan (vertikal) | 0° .. 180°         |
| `shoulder`      | bahu                  | 0° .. 180°           |
| `elbow`         | siku                  | 0° .. 180°           |
| `wrist`         | pergelangan           | 0° .. 180°           |
| `gripper_servo` | buka/tutup gripper    | 0° .. 33° (0.5735 rad) |

Joint jari gripper lainnya mengikuti `gripper_servo` (mimic).

---

## 2. Persiapan dan Build

Dibutuhkan **Ubuntu 24.04** dan **ROS 2 Jazzy** yang sudah terpasang.

### 2.1 Pasang dependensi

```bash
cd ~/robotic_arm_pjbl_ws
source /opt/ros/jazzy/setup.bash
sudo rosdep init        # cukup sekali seumur instalasi, abaikan jika sudah pernah
rosdep update
rosdep install --from-paths src --ignore-src -y
```

Jika `rosdep` bermasalah, pasang manual:

```bash
sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control ros-jazzy-ros-gz python3-numpy python3-tk
```

### 2.2 Build workspace

```bash
cd ~/robotic_arm_pjbl_ws
colcon build --symlink-install
```

`--symlink-install` membuat perubahan pada file Python, URDF, dan RViz langsung berlaku
tanpa build ulang. Build ulang hanya perlu jika menambah **file baru** atau mengubah
`setup.py` / `CMakeLists.txt`.

### 2.3 Source workspace (WAJIB di setiap terminal baru)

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


---

## 3. Menampilkan Model di RViz (slider sederhana)

**Cara termudah memunculkan robot di RViz tanpa error.** Cukup satu perintah, tanpa
perlu menjalankan simulasi lebih dulu:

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

> **Jangan** jalankan `display.launch.py` bersamaan dengan `bringup.launch.py` (bagian 4).
> Keduanya sama-sama mengirim posisi joint, sehingga robot di RViz akan berkedip/melompat
> antara posisi slider dan posisi controller. Pilih salah satu:
> - hanya ingin **melihat dan menggerakkan model** → `display.launch.py` (bagian ini)
> - ingin memakai **teleop_slider / teleop_keyboard / controller** → `bringup.launch.py`
>   (bagian 4), yang juga sudah membuka RViz sendiri.

---

## 4. Menjalankan Simulasi + Teleop

Teleop membutuhkan `arm_controller` (ros2_control). Jadi jalankan simulasi lebih dulu,
lalu teleop di terminal lain.

### 4.1 Terminal 1 — jalankan simulasi

Pilih salah satu:

** Buka RViz **
```bash
ros2 launch robotic_arm_pjbl_bringup bringup.launch.py
```

**B. Gazebo Harmonic (dengan fisika) — Gazebo dan RViz ikut terbuka**
```bash
ros2 launch robotic_arm_pjbl_bringup bringup.launch.py use_sim:=true
```
(Jika hanya ingin Gazebo tanpa RViz: `ros2 launch robotic_arm_pjbl_bringup gazebo.launch.py`)

Argumen `bringup.launch.py`:

| Argumen   | Default | Arti                                   |
|-----------|---------|----------------------------------------|
| `use_sim` | `false` | `true` = Gazebo, `false` = mock        |
| `rviz`    | `true`  | buka RViz atau tidak                   |
| `world`   | `arm_world.sdf` | file world Gazebo              |

Contoh mock tanpa RViz: `ros2 launch robotic_arm_pjbl_bringup bringup.launch.py rviz:=false`

#### Membuka ulang RViz saja (`rviz.launch.py`)

> **Perhatian:** `rviz.launch.py` **hanya membuka jendela RViz**, tidak menjalankan robot.
> Jika dijalankan sendirian, RViz terbuka tetapi **kosong** (tidak ada robot,
> muncul pesan *No transform* / *RobotModel error*). Perintah ini hanya untuk membuka
> RViz lagi **ketika simulasi di 4.1 masih berjalan** di terminal lain.

Simulasi mock (A) masih berjalan:
```bash
ros2 launch robotic_arm_pjbl_bringup rviz.launch.py use_sim_time:=false
```

Simulasi Gazebo (B) masih berjalan:
```bash
ros2 launch robotic_arm_pjbl_bringup rviz.launch.py use_sim_time:=true
```

`use_sim_time` harus sesuai jenis simulasinya. Jika salah (misalnya `true` saat mock),
robot tidak tampil karena RViz menunggu waktu simulasi (`/clock`) yang tidak pernah datang.

#### Ringkasan: perintah membuka RViz

| Tujuan | Perintah |
|--------|----------|
| **Munculkan robot di RViz + slider (paling mudah, tanpa teleop)** | `ros2 launch robotic_arm_pjbl_description display.launch.py` |
| Simulasi mock + RViz (bisa teleop) | `ros2 launch robotic_arm_pjbl_bringup bringup.launch.py` |
| Simulasi Gazebo + RViz (bisa teleop) | `ros2 launch robotic_arm_pjbl_bringup bringup.launch.py use_sim:=true` |
| Buka ulang RViz, simulasi mock **sudah jalan** | `ros2 launch robotic_arm_pjbl_bringup rviz.launch.py use_sim_time:=false` |
| Buka ulang RViz, Gazebo **sudah jalan** | `ros2 launch robotic_arm_pjbl_bringup rviz.launch.py use_sim_time:=true` |

### 4.2 Terminal 2 — teleop

Buka **terminal baru** (simulasi di terminal 1 tetap dibiarkan berjalan), lalu
**source dulu** workspace di terminal ini (lihat 2.3):

```bash
source /opt/ros/jazzy/setup.bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
```

Pakai **salah satu** teleop saja. Jangan jalankan slider dan keyboard bersamaan, karena
targetnya akan saling bertabrakan.

**A. Teleop slider** (jendela berisi slider per joint)
```bash
source ~/robotic_arm_pjbl_ws/install/setup.bash   # wajib, kecuali sudah ada di ~/.bashrc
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

**C. Trajectory contoh** (robot bergerak otomatis melewati beberapa waypoint lalu kembali)
```bash
ros2 run robotic_arm_pjbl_control send_trajectory
```
Waypoint bisa diubah di `WAYPOINTS_DEG` pada
[send_trajectory.py](src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/send_trajectory.py).

---

## 5. Kinematika (FK dan IK) dari Terminal

Perintah ini **tidak** membutuhkan simulasi berjalan, cukup workspace sudah di-source.
Satuan input: sudut dalam **derajat**, posisi dalam **meter** (frame `base_link`).

### 5.1 Forward kinematics (sudut → posisi TCP)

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

### 5.2 Inverse kinematics (posisi TCP → sudut)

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

### 5.3 Memakai dari Python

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

## 6. Mengubah Program Kinematika

Semua file ada di
[src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/](src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/).
Setiap file sudah diberi komentar `#`. Bagian yang aman diubah ditandai
**`BISA DIUBAH`** atau **`KONSTANTA YANG BISA DIUBAH`**.

| File | Isi |
|------|-----|
| [robot_model.py](src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/robot_model.py) | membaca URDF dan menyusun rantai joint |
| [forward_kinematics.py](src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/forward_kinematics.py) | sudut → posisi TCP, dan sudut pitch gripper |
| [inverse_kinematics.py](src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/inverse_kinematics.py) | posisi TCP → sudut (metode numerik) |
| [cli.py](src/robotic_arm_pjbl_kinematics/robotic_arm_pjbl_kinematics/cli.py) | perintah terminal `fk` dan `ik` |

### Ingin mengubah apa? Ubah di mana?

| Yang ingin diubah | Tempat mengubah |
|---|---|
| Panjang link / posisi joint | `<origin xyz="...">` joint di [robot_body.urdf](src/robotic_arm_pjbl_description/urdf/robot_body.urdf) |
| Arah sumbu putar joint | `<axis xyz="...">` di `robot_body.urdf` |
| Batas sudut joint | `<limit lower=".." upper="..">` di `robot_body.urdf` (radian) |
| Posisi titik ujung gripper (TCP) | joint `gripper_tcp_joint` di [robotic_arm_pjbl.urdf.xacro](src/robotic_arm_pjbl_description/urdf/robotic_arm_pjbl.urdf.xacro) |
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

## 7. Masalah yang Sering Muncul

### RViz / slider langsung mati saat dijalankan dari terminal VS Code

Muncul error seperti
`symbol lookup error: /snap/core20/.../libpthread.so.0` atau
`GLib-GIO-ERROR ... Settings schema`. Penyebabnya VS Code versi **snap** membawa
variabel lingkungan snap ke terminal. Solusi:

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
  - `Package 'robotic_arm_pjbl_control' not found` → terminal belum di-source (langkah 2.3).
  - error `symbol lookup` / `GLib` / `display` → lihat masalah VS Code snap di atas,
    atau jalankan dari terminal biasa (`Ctrl+Alt+T`).
- Cek apakah prosesnya berjalan: `pgrep -af teleop_slider`

### Teleop berjalan tetapi robot tidak bergerak

- Pastikan simulasi (bagian 4.1) berjalan, bukan `display.launch.py`.
- Cek controller aktif: `ros2 topic list | grep arm_controller`
- Pastikan hanya satu teleop yang berjalan.

### `Package 'robotic_arm_pjbl_...' not found`

Workspace belum di-source di terminal itu. `~/.bashrc` biasanya hanya berisi
`source /opt/ros/jazzy/setup.bash` (ROS saja), **bukan** workspace ini. Jalankan:
```bash
source ~/robotic_arm_pjbl_ws/install/setup.bash
```
Agar permanen, tambahkan baris itu ke `~/.bashrc` (lihat langkah 2.3).

Jika masih muncul setelah di-source, build ulang workspace: `colcon build --symlink-install`
di folder `~/robotic_arm_pjbl_ws`.

### File `.xacro` / `.urdf` tidak berwarna di VS Code

Klik **Plain Text** di pojok kanan bawah, pilih **XML**. Agar permanen, tambahkan ke
settings VS Code (`Ctrl+Shift+P` → *Preferences: Open User Settings (JSON)*):
```json
"files.associations": { "*.xacro": "xml", "*.urdf": "xml", "*.sdf": "xml" }
```

### TF di RViz terlihat berantakan

URDF hasil ekspor CAD memiliki frame untuk setiap part. Konfigurasi RViz bawaan
([display.rviz](src/robotic_arm_pjbl_description/rviz/display.rviz)) hanya menampilkan
frame penting: `world`, `base_link`, sumbu keempat joint, dan `gripper_tcp`.
Untuk melihat semua frame, kosongkan **TF → Filter (whitelist)** di panel kiri RViz.
