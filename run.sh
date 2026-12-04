#!/usr/bin/env bash
# Jalankan Robotic Arm PjBL dengan satu perintah (cukup satu terminal).
#
#   ./run.sh [MODE] [PROGRAM] [PORT]
#
#   MODE     mock    simulasi di RViz (default)
#            gazebo  simulasi Gazebo + RViz
#            esp32   robot asli lewat ESP32-S3
#            model   lihat model saja di RViz + slider joint (tanpa controller)
#            ui      panel operator web saja (digital twin di browser); robot dinyalakan
#                    dari tab Sistem di panel. ./run.sh ui lan = bisa dibuka dari HP/tablet
#            build   colcon build workspace lalu selesai
#            uji     uji port ESP: kirim pesan ke ESP32-S3, muncul CONNECT jika dibalas
#                    ./run.sh uji [PORT]   (tanpa PORT: cari otomatis; servo tidak bergerak)
#   PROGRAM  slider    teleop slider (default)
#            keyboard  teleop keyboard
#            program   perhitungan Anda di send_trajectory.py (tanpa slider)
#            ui        panel operator web (digital twin, IK, posisi, sequence, pick and place)
#            kosong    hanya robot, program dijalankan sendiri di terminal lain
#   PORT     port USB ESP32 untuk mode esp32 (default /dev/ttyACM0)
#
# Contoh:
#   ./run.sh                          tampilkan menu pilihan (Enter saja = simulasi + slider)
#   ./run.sh mock                     simulasi + slider
#   ./run.sh ui                       panel operator di http://localhost:8080
#   ./run.sh mock ui                  simulasi + panel operator
#   ./run.sh esp32 ui /dev/ttyACM0    robot asli + panel operator
#   ./run.sh esp32 program            robot asli menjalankan perhitungan Anda
#   ./run.sh esp32 slider /dev/ttyACM1
#   ./run.sh uji                      uji port ESP (CONNECT) sebelum menjalankan esp32
#
# Panel operator: PANEL_HOST=0.0.0.0 agar bisa dibuka dari perangkat lain di jaringan yang
# sama (default hanya komputer ini), PANEL_PORT untuk port web (default 8080),
# PANEL_BROWSER=false agar browser tidak dibuka otomatis.
#
# Tekan Ctrl+C untuk mematikan semuanya.

# --- 0. Menu: tampil saat ./run.sh dijalankan tanpa argumen, ./run.sh menu, atau ./run.sh help
#        Format tiap baris: "argumen|yang terjadi". Tambah/ubah baris di sini untuk mengubah menu.
MENU=(
  "mock slider|simulasi + slider"
  "mock keyboard|simulasi + keyboard"
  "mock program|simulasi menjalankan program perhitungan"
  "gazebo slider|simulasi Gazebo + slider"
  "esp32 slider|robot asli + slider"
  "esp32 keyboard|robot asli + keyboard"
  "esp32 program|robot asli menjalankan program perhitungan"
  "ui|panel operator web (robot dinyalakan dari panel)"
  "mock ui|simulasi + panel operator web"
  "esp32 ui|robot asli + panel operator web"
  "uji|cek sambungan ke ESP32 (harus muncul CONNECT)"
  "model|lihat model robot saja di RViz"
  "build|build ulang workspace"
)

tampilkan_menu() {
  local i item
  echo
  echo "  Robotic Arm PjBL"
  echo
  printf '  %-3s %-26s %s\n' "no" "perintah" "yang terjadi"
  printf '  %-3s %-26s %s\n' "--" "--------" "------------"
  for i in "${!MENU[@]}"; do
    item=${MENU[$i]}
    printf '  %-3s %-26s %s\n' "$((i + 1))" "./run.sh ${item%%|*}" "${item#*|}"
  done
  echo
  echo "  Robot asli di port lain : ./run.sh esp32 slider /dev/ttyACM1"
  echo "  Mematikan robot         : Ctrl+C"
  echo
}

pakai() {
  awk 'NR == 1 { next } /^#/ { sub(/^# ?/, ""); print; next } { exit }' "${BASH_SOURCE[0]}"
  tampilkan_menu
  exit "${1:-1}"
}

case "${1:-}" in -h|--help|help) pakai 0 ;; esac

# ./run.sh tanpa argumen (di terminal) atau ./run.sh menu: tampilkan menu, lalu pilih nomor
if [ "${1:-}" = "menu" ] || { [ $# -eq 0 ] && [ -t 0 ]; }; then
  tampilkan_menu
  read -r -p "  Ketik nomor lalu Enter (Enter saja = 1, q = keluar): " PILIH || PILIH=""
  PILIH=${PILIH:-1}
  case "$PILIH" in q|Q) exit 0 ;; esac
  if ! [[ "$PILIH" =~ ^[0-9]+$ ]] || (( 10#$PILIH < 1 || 10#$PILIH > ${#MENU[@]} )); then
    echo "!! Nomor $PILIH tidak ada di menu"; exit 1
  fi
  PILIHAN=${MENU[$((10#$PILIH - 1))]%%|*}
  echo ">> ./run.sh $PILIHAN"
  set -- $PILIHAN
fi

MODE=${1:-mock}
PROGRAM=${2:-slider}
PORT=${3:-/dev/ttyACM0}
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$WS/log/run_launch.log"

# --- 1. Bereskan variabel dari terminal VS Code (snap) yang membuat RViz/slider crash
if [ -n "${XDG_DATA_DIRS_VSCODE_SNAP_ORIG+x}" ]; then
  unset GTK_PATH GTK_EXE_PREFIX GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR GDK_PIXBUF_MODULE_FILE \
        GDK_PIXBUF_MODULEDIR GTK_IM_MODULE_FILE LOCPATH
  if [ -n "$XDG_DATA_DIRS_VSCODE_SNAP_ORIG" ]; then
    export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
  else
    unset XDG_DATA_DIRS
  fi
  if [ -n "${XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG:-}" ]; then
    export XDG_CONFIG_DIRS="$XDG_CONFIG_DIRS_VSCODE_SNAP_ORIG"
  else
    unset XDG_CONFIG_DIRS
  fi
fi

# --- 2. Source ROS 2 (Python sistem didahulukan: Python lain di ~/.local tidak punya modul ROS)
export PATH="/usr/bin:$PATH"
source /opt/ros/jazzy/setup.bash

build() {
  echo ">> colcon build ..."
  (cd "$WS" && colcon build --symlink-install \
     --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3) || { echo "!! build gagal"; exit 1; }
}

if [ "$MODE" = "build" ]; then build; exit 0; fi
[ -f "$WS/install/setup.bash" ] || build
source "$WS/install/setup.bash"

# --- Panel operator web (paket robotic_arm_pjbl_ui)
[ "$MODE" = "ui" ] && [ "$2" = "lan" ] && PANEL_HOST=${PANEL_HOST:-0.0.0.0}
PANEL=(robotic_arm_pjbl_ui panel_operator --ros-args -p workspace:="$WS"
       -p host:="${PANEL_HOST:-127.0.0.1}" -p port:="${PANEL_PORT:-8080}"
       -p open_browser:="${PANEL_BROWSER:-true}")
siapkan_panel() {
  # build dulu jika panel belum terpasang (misalnya setelah git pull)
  if ! ros2 pkg executables robotic_arm_pjbl_ui 2>/dev/null | grep -q panel_operator; then
    build; source "$WS/install/setup.bash"
  fi
}
if [ "$MODE" = "ui" ]; then
  siapkan_panel
  exec ros2 run "${PANEL[@]}"
fi

# --- Uji koneksi ESP32-S3 saja (tanpa menjalankan robot)
if [ "$MODE" = "uji" ]; then
  UJI_ARGS=()
  [ -n "$2" ] && UJI_ARGS=(--port "$2")   # tanpa PORT: semua /dev/ttyACM* dan /dev/ttyUSB* dicoba
  # build dulu jika alat uji belum terpasang (misalnya setelah git pull)
  if ! ros2 pkg executables robotic_arm_pjbl_control | grep -q uji_esp32; then
    build; source "$WS/install/setup.bash"
  fi
  exec ros2 run robotic_arm_pjbl_control uji_esp32 "${UJI_ARGS[@]}"
fi

# --- 3. Pilih launch sesuai MODE
case "$MODE" in
  mock)   LAUNCH=(robotic_arm_pjbl_bringup bringup.launch.py) ;;
  gazebo) LAUNCH=(robotic_arm_pjbl_bringup bringup.launch.py use_sim:=true) ;;
  esp32)
    if [ ! -e "$PORT" ]; then
      echo "!! $PORT tidak ditemukan. Colokkan ESP32-S3, lalu cek: ls /dev/ttyACM* /dev/ttyUSB*"
      exit 1
    fi
    LAUNCH=(robotic_arm_pjbl_bringup bringup.launch.py use_hardware:=true serial_port:="$PORT") ;;
  model)  exec ros2 launch robotic_arm_pjbl_description display.launch.py ;;
  *) echo "!! MODE tidak dikenal: $MODE"; echo; pakai ;;
esac

case "$PROGRAM" in
  slider)   RUN=(robotic_arm_pjbl_control teleop_slider) ;;
  keyboard) RUN=(robotic_arm_pjbl_control teleop_keyboard) ;;
  program)  RUN=(robotic_arm_pjbl_control send_trajectory) ;;
  ui)       siapkan_panel; RUN=("${PANEL[@]}")
            LAUNCH+=(rviz:=false) ;;   # digital twin sudah ada di panel
  kosong)   RUN=() ;;
  *) echo "!! PROGRAM tidak dikenal: $PROGRAM"; echo; pakai ;;
esac

# --- 4. Jalankan robot di latar belakang; log-nya ke file agar layar program tetap rapi
mkdir -p "$WS/log"
echo ">> Menjalankan robot: ros2 launch ${LAUNCH[*]}"
echo "   (log: $LOG)"
ros2 launch "${LAUNCH[@]}" > "$LOG" 2>&1 &
LAUNCH_PID=$!

matikan() {
  trap - INT TERM EXIT
  if kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo; echo ">> Mematikan robot ..."
    kill -INT "$LAUNCH_PID" 2>/dev/null
    wait "$LAUNCH_PID" 2>/dev/null
  fi
}
trap matikan INT TERM EXIT

# --- 5. Tunggu arm_controller siap (Gazebo bisa sampai ~1 menit)
echo -n ">> Menunggu arm_controller siap "
for _ in $(seq 90); do
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo; echo "!! Robot berhenti sebelum siap. Akhir log:"; tail -n 20 "$LOG"; exit 1
  fi
  if grep -q "Configured and activated.*arm_controller" "$LOG"; then echo " siap"; break; fi
  echo -n "."; sleep 1
done
if ! grep -q "Configured and activated.*arm_controller" "$LOG"; then
  echo; echo "!! arm_controller belum aktif setelah 90 detik. Akhir log:"; tail -n 20 "$LOG"; exit 1
fi

# --- 6. Jalankan program; setelah selesai robot tetap hidup sampai Ctrl+C
if [ ${#RUN[@]} -gt 0 ]; then
  echo ">> Menjalankan: ros2 run ${RUN[*]}"
  ros2 run "${RUN[@]}"
fi
echo ">> Robot masih berjalan. Tekan Ctrl+C untuk mematikan."
wait "$LAUNCH_PID"
