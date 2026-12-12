// Robotic Arm PjBL - ESP32-S3 sebagai aktuator untuk ROS 2
// Pasangan dari plugin ros2_control robotic_arm_pjbl_hardware/Esp32System.
//
// Protokol USB serial 115200, satu pesan per baris ('\n'):
//   PC -> ESP32 : C,<base>,<shoulder>,<elbow>,<wrist>,<gripper>  sudut target joint (derajat)
//   PC -> ESP32 : R                                              minta tegangan ADC (mV) untuk kalibrasi
//   PC -> ESP32 : T,<pesan>                                      pesan uji koneksi
//   ESP32 -> PC : S,<base>,...,<gripper>                         sudut terukur ADC (derajat), 100 Hz
//   ESP32 -> PC : R,<mV0>,...,<mV4>                              jawaban perintah R
//   ESP32 -> PC : T,ESP32-S3 menerima pesan: <pesan>             jawaban pesan uji (+ bip singkat)
//
// Buzzer: 2 bip saat terhubung ke ROS 2, bip berulang saat robot bergerak,
//         1 bip panjang saat koneksi ROS 2 terputus.
//
// Menjalankan dari ROS (setelah upload):
//   ./run.sh uji      uji koneksi: ESP32 membalas bahwa pesan diterima
//   ./run.sh esp32    menjalankan robot      (di ~/robotic_arm_pjbl_ws)
//
// Servo dan buzzer memakai PWM bawaan ESP32 (LEDC), tanpa library tambahan,
// sehingga cocok dengan Arduino-ESP32 versi 3.x dan 4.x.
#include <Arduino.h>

// ==================== KONFIGURASI (BISA DIUBAH) ====================

// ---------- SERVO & ADC ----------
const int N = 5;  // urutan: base, shoulder, elbow, wrist, gripper_servo
const int SERVO_PIN[N] = {15, 21, 16, 47, 14};   // J2 shoulder di pin 21, J3 elbow di pin 16 (sesuai kabel)
const int ADC_PIN[N]   = {4, 6, 5, 7, 8};          // ADC1, J2 di pin 6 dan J3 di pin 5 (sesuai kabel)
const float JOINT_MAX[N] = {180, 180, 180, 180, 33};
 
// Kalibrasi feedback: tegangan ADC (mV) saat servo di 0 derajat dan 180 derajat.
// Diisi dari data pengujian servo (regresi linear tegangan vs sudut perintah 0-180).
// Cek ulang: buka Serial Monitor, kirim "R" saat servo di sudut yang diketahui.
int ADC_AT_0[N]   = {186, 2763, 237, 165, 166};   // J2 terbalik: tegangan turun saat sudut naik
int ADC_AT_180[N] = {3072, 385, 3065, 3015, 3018};

// Pemetaan joint ROS -> sudut servo: servo = OFFSET + DIR * joint  (DIR = 1 atau -1)
const float DIR[N]    = {1, 1, 1, -1, 1};   // J4 wrist arah servo terbalik (J3 dibalik di URDF)
const float OFFSET[N] = {0, 0, 0, 180, 0};  // J4: servo = 180 - joint

const int PULSE_MIN = 500, PULSE_MAX = 2500;   // us untuk 0..180 derajat
const uint32_t SERVO_FREQ = 50;                // Hz, periode 20 ms
const uint8_t SERVO_RES = 14;                  // bit resolusi PWM (maksimum ESP32-S3)
const uint32_t STATE_PERIOD_US = 10000;        // kirim feedback 100 Hz
const float ADC_FILTER = 0.3f;                 // 0..1, makin kecil makin halus

// ---------- BUZZER ----------
const int BUZZER_PIN = 17;
const bool BUZZER_ACTIVE = true;        // true = buzzer aktif (cukup HIGH/LOW), false = pasif (perlu frekuensi)
const uint32_t LINK_TIMEOUT_MS = 500;   // tanpa perintah C selama ini = ROS 2 terputus
const uint32_t MOVE_HOLD_MS = 300;      // target berubah dalam 300 ms terakhir = robot bergerak
const float MOVE_EPS_DEG = 0.2f;        // perubahan target minimal yang dianggap gerak
const uint16_t MOVE_FREQ = 2500;        // Hz, nada bip saat bergerak (buzzer pasif)
const uint32_t MOVE_PERIOD_MS = 400, MOVE_ON_MS = 60;

// ===================================================================

struct Note { uint16_t freq; uint16_t ms; };            // freq 0 = diam, ms 0 = akhir pola
const Note SND_CONNECT[]    = {{1000, 80}, {0, 80}, {2000, 120}, {0, 0}};
const Note SND_DISCONNECT[] = {{500, 400}, {0, 0}};
const Note SND_TEST[]       = {{1500, 60}, {0, 0}};

// ---------- STATE ----------
bool attached = false;
float measured[N];
char line[96];
size_t len = 0;

const Note *playing = nullptr;
int noteIdx = 0;
uint32_t noteStart = 0;
bool buzzing = false;

bool linked = false;                    // status koneksi ROS 2
uint32_t lastCmdMs = 0, lastMoveMs = 0;
float refTarget[N];

// ---------- BUZZER ----------
void buzzerOn(uint16_t freq) {
  if (BUZZER_ACTIVE) digitalWrite(BUZZER_PIN, HIGH);
  else ledcWriteTone(BUZZER_PIN, freq);
}

void buzzerOff() {
  if (BUZZER_ACTIVE) digitalWrite(BUZZER_PIN, LOW);
  else ledcWriteTone(BUZZER_PIN, 0);
}

void startNote() {
  const Note &n = playing[noteIdx];
  if (n.freq) buzzerOn(n.freq); else buzzerOff();
}

void play(const Note *sound) {
  playing = sound;
  noteIdx = 0;
  noteStart = millis();
  buzzing = false;
  startNote();
}

void updateBuzzer(bool moving) {
  uint32_t now = millis();
  if (playing) {                        // pola terhubung/terputus didahulukan
    if (now - noteStart >= playing[noteIdx].ms) {
      ++noteIdx;
      noteStart = now;
      if (playing[noteIdx].ms == 0) { playing = nullptr; buzzerOff(); }
      else startNote();
    }
    return;
  }
  bool on = moving && (now % MOVE_PERIOD_MS) < MOVE_ON_MS;
  if (on != buzzing) {
    if (on) buzzerOn(MOVE_FREQ); else buzzerOff();
    buzzing = on;
  }
}

// ---------- SERVO & ADC ----------
int readRaw(int i) {
  int sum = 0;
  for (int k = 0; k < 4; ++k) sum += analogReadMilliVolts(ADC_PIN[i]);   // mV, sesuai ADC_AT_0/180
  return sum / 4;
}

float measureJoint(int i) {
  float servoDeg = (readRaw(i) - ADC_AT_0[i]) * 180.0f / (ADC_AT_180[i] - ADC_AT_0[i]);
  return (servoDeg - OFFSET[i]) / DIR[i];
}

void writeServo(int i, float joint) {
  joint = constrain(joint, 0.0f, JOINT_MAX[i]);
  float s = constrain(OFFSET[i] + DIR[i] * joint, 0.0f, 180.0f);
  float us = PULSE_MIN + s * (PULSE_MAX - PULSE_MIN) / 180.0f;
  uint32_t duty = (uint32_t)(us * (1UL << SERVO_RES) * SERVO_FREQ / 1e6f + 0.5f);
  ledcWrite(SERVO_PIN[i], duty);
}

void handleLine(char *s) {
  if (s[0] == 'T') {                    // pesan uji dari ROS: balas bahwa pesan diterima
    Serial.print("T,ESP32-S3 menerima pesan");
    if (s[1] == ',' && s[2]) { Serial.print(": "); Serial.print(s + 2); }
    Serial.print('\n');
    if (!linked) play(SND_TEST);
    return;
  }
  if (s[0] == 'R') {
    Serial.print('R');
    for (int i = 0; i < N; ++i) { Serial.print(','); Serial.print(readRaw(i)); }
    Serial.print('\n');
    return;
  }
  if (s[0] != 'C' || s[1] != ',') return;
  float target[N];
  char *p = s + 2;
  for (int i = 0; i < N; ++i) {
    char *end;
    target[i] = strtof(p, &end);
    if (end == p) return;               // baris rusak: abaikan
    p = (*end == ',') ? end + 1 : end;
  }
  for (int i = 0; i < N; ++i) {
    if (!attached) ledcAttach(SERVO_PIN[i], SERVO_FREQ, SERVO_RES);
    writeServo(i, target[i]);
  }
  attached = true;

  // deteksi terhubung dan gerak untuk buzzer
  uint32_t now = millis();
  if (!linked) {
    linked = true;
    play(SND_CONNECT);
    for (int i = 0; i < N; ++i) refTarget[i] = target[i];
  }
  for (int i = 0; i < N; ++i) {
    if (fabsf(target[i] - refTarget[i]) > MOVE_EPS_DEG) {
      lastMoveMs = now;
      for (int j = 0; j < N; ++j) refTarget[j] = target[j];
      break;
    }
  }
  lastCmdMs = now;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  for (int i = 0; i < N; ++i) measured[i] = measureJoint(i);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  if (!BUZZER_ACTIVE) {
    ledcAttach(BUZZER_PIN, MOVE_FREQ, 10);
    ledcWriteTone(BUZZER_PIN, 0);
  }
  // servo belum di-attach (tanpa torsi) sampai perintah pertama dari ROS datang;
  // ROS mengirim posisi terukur sebagai perintah pertama, jadi servo tidak melompat
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { line[len] = 0; handleLine(line); len = 0; }
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
    } else {
      len = 0;                          // baris terlalu panjang: buang
    }
  }

  static uint32_t last = 0;
  uint32_t now = micros();
  if (now - last >= STATE_PERIOD_US) {
    last = now;
    char out[80];
    int n = snprintf(out, sizeof(out), "S");
    for (int i = 0; i < N; ++i) {
      measured[i] += ADC_FILTER * (measureJoint(i) - measured[i]);
      n += snprintf(out + n, sizeof(out) - n, ",%.2f", measured[i]);
    }
    out[n++] = '\n';
    if (Serial.availableForWrite() >= n) Serial.write((const uint8_t *)out, n);
  }

  // deteksi terputus, lalu perbarui bunyi buzzer
  uint32_t ms = millis();
  if (linked && ms - lastCmdMs > LINK_TIMEOUT_MS) {
    linked = false;
    play(SND_DISCONNECT);
  }
  updateBuzzer(linked && ms - lastMoveMs < MOVE_HOLD_MS);
}