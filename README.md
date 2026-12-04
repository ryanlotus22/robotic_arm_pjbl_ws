# Robotic Arm PjBL — ROS 2 Jazzy
## MUMET??? EMPETEN!!!

Lengan robot 4 sendi + gripper. Bisa dicoba di **simulasi** (tanpa robot) atau dijalankan
sebagai **robot asli** lewat ESP32-S3.

Semua dijalankan dengan satu perintah: **`./run.sh`**. Tekan **Ctrl+C** untuk berhenti.

> Penjelasan lengkap ada di [docs/PANDUAN_LENGKAP.md](docs/PANDUAN_LENGKAP.md).
> Tidak perlu dibaca kalau langkah di bawah sudah jalan.

---

## 1. Pasang (sekali saja)

Butuh **Ubuntu 24.04 + ROS 2 Jazzy**. Belum punya ROS?
Ikuti [cara pasang ROS](docs/PANDUAN_LENGKAP.md#22-belum-punya-ros-2-pasang-ros-2-jazzy), lalu:

```bash
cd ~
git clone https://github.com/ryanlotus22/robotic_arm_pjbl_ws.git
cd robotic_arm_pjbl_ws

source /opt/ros/jazzy/setup.bash
sudo rosdep init                      # kalau error "already initialized", abaikan
rosdep update
rosdep install --from-paths src --ignore-src -y

sudo usermod -aG dialout $USER        # izin USB, lalu LOGOUT dan login lagi
./run.sh build
```

**Update project** (kalau ada perubahan baru di GitHub):
```bash
cd ~/robotic_arm_pjbl_ws
git pull
./run.sh build
```

---

## 2. Coba di simulasi (tanpa robot)

```bash
cd ~/robotic_arm_pjbl_ws
./run.sh
```
Akan muncul **RViz** (gambar robot) dan jendela **slider**. Geser slider → robot di RViz bergerak.

---

## 3. Pakai robot asli

**Sebelum mulai:**
- ESP32 sudah di-upload firmware (proyek PlatformIO `ESP32_PJBL_Robot_ARM`).
- ESP32 dicolok ke laptop lewat port berlabel **USB**.
- Servo diberi **power supply sendiri 5–6 V (minimal ±5 A)**, dan **GND-nya disambung ke GND ESP32**.

**Langkah:**
```bash
cd ~/robotic_arm_pjbl_ws
./run.sh uji          # 1. cek sambungan → harus muncul CONNECT
./run.sh esp32        # 2. jalankan robot + slider
```

⚠️ Begitu terhubung, robot **langsung bergerak ke posisi awal**. Jauhkan tangan dari lengan robot.

Tidak muncul CONNECT? Lihat [bagian 6](#6-kalau-ada-masalah).

---

## 4. Daftar perintah

| Perintah | Fungsinya |
|---|---|
| `./run.sh` | simulasi + slider |
| `./run.sh model` | lihat model robot saja di RViz |
| `./run.sh mock program` | simulasi menjalankan program gerak sendiri |
| `./run.sh uji` | cek sambungan ke ESP32 |
| `./run.sh esp32` | robot asli + slider |
| `./run.sh esp32 keyboard` | robot asli + kontrol keyboard |
| `./run.sh esp32 program` | robot asli menjalankan program gerak sendiri |
| `./run.sh build` | build ulang (setelah `git pull` atau mengubah file C++) |

Port ESP32 bukan `/dev/ttyACM0`? Tambahkan di belakang: `./run.sh esp32 slider /dev/ttyACM1`.

---

## 5. Mau mengubah sesuatu?

| Yang mau diubah | Ubah di file | Catatan |
|---|---|---|
| Program gerak otomatis | [send_trajectory.py](src/robotic_arm_pjbl_control/robotic_arm_pjbl_control/send_trajectory.py), fungsi `hitung_waypoint()` | sudut dalam **radian**, coba dulu di simulasi |
| Posisi awal robot | [ros2_control.xacro](src/robotic_arm_pjbl_description/urdf/ros2_control.xacro), nilai `init` | dalam **radian** (derajat × 0.01745) |
| Ukuran / batas sudut robot | [robot_body.urdf](src/robotic_arm_pjbl_description/urdf/robot_body.urdf) | |
| Pin servo, kalibrasi ADC, arah servo | firmware `src/main.cpp` di proyek PlatformIO | upload ulang ke ESP32 |

Setelah mengubah file C++ atau menambah file baru, jalankan `./run.sh build`.

---

## 6. Kalau ada masalah

| Masalah | Solusi |
|---|---|
| `TIDAK CONNECT` / port tidak ditemukan | colok ulang kabel ke port **USB**, cek `ls /dev/ttyACM*` |
| `Permission denied` / tidak punya izin | jalankan `sudo usermod -aG dialout $USER`, lalu logout dan login lagi |
| `Port sedang dipakai` | matikan ROS (Ctrl+C) atau tutup Serial Monitor PlatformIO |
| Servo bergetar / ESP32 restart sendiri | power supply servo kurang kuat, atau GND belum disambung ke ESP32 |
| Servo tidak bergerak | cek power servo, lalu cek pin servo di firmware |
| Jendela slider tidak kelihatan | tekan `Alt+Tab`, sering tertutup RViz |
| `Package ... not found` | jalankan `./run.sh build` |

Masalah lain: lihat [Masalah yang Sering Muncul](docs/PANDUAN_LENGKAP.md#8-masalah-yang-sering-muncul).
