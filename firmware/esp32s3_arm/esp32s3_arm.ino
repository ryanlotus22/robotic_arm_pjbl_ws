// Robotic Arm PjBL - ESP32-S3 sebagai aktuator untuk ROS 2
//
// Arduino IDE: board "ESP32S3 Dev Module", "USB CDC On Boot: Enabled",
//              library "ESP32Servo" (Kevin Harrington / madhephaestus).
//
// Protokol USB serial 115200, satu pesan per baris ('\n'):
//   PC -> ESP32 : C,<base>,<shoulder>,<elbow>,<wrist>,<gripper>  sudut target joint (derajat)
//   PC -> ESP32 : R                                              minta nilai ADC mentah (kalibrasi)
//   ESP32 -> PC : S,<base>,...,<gripper>                         sudut terukur ADC (derajat), 100 Hz
//   ESP32 -> PC : R,<raw0>,...,<raw4>                            jawaban perintah R
//
// Buzzer: 2 bip saat terhubung ke ROS 2, bip berulang saat robot bergerak,
//         1 bip panjang saat koneksi ROS 2 terputus.
#include <ESP32Servo.h>

// ---------- SERVO & ADC ----------
const int N = 5;  // urutan: base, shoulder, elbow, wrist, gripper_servo
const int SERVO_PIN[N] = {11, 12, 13, 14, 21};
const int ADC_PIN[N]   = {1, 2, 4, 5, 6};          // ADC1
const float JOINT_MAX[N] = {180, 180, 180, 180, 33};

// Kalibrasi feedback: nilai ADC mentah saat servo di 0 derajat dan 180 derajat (isi dari perintah R)
int ADC_AT_0[N]   = {300, 300, 300, 300, 300};
int ADC_AT_180[N] = {3700, 3700, 3700, 3700, 3700};

// Pemetaan joint ROS -> sudut servo: servo = OFFSET + DIR * joint  (DIR = 1 atau -1)
const float DIR[N]    = {1, 1, 1, 1, 1};
const float OFFSET[N] = {0, 0, 0, 0, 0};

const int PULSE_MIN = 500, PULSE_MAX = 2500;   // us untuk 0..180 derajat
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

struct Note { uint16_t freq; uint16_t ms; };            // freq 0 = diam, ms 0 = akhir pola
const Note SND_CONNECT[]    = {{1000, 80}, {0, 80}, {2000, 120}, {0, 0}};
const Note SND_DISCONNECT[] = {{500, 400}, {0, 0}};

// ---------- STATE ----------
Servo servo[N];
bool attached = false;
float measured[N];
char line[96];
size_t len = 0;

ESP32PWM buzzerPwm;                     // hanya dipakai jika buzzer pasif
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
  else buzzerPwm.adjustFrequency(freq, 0.5);
}

void buzzerOff() {
  if (BUZZER_ACTIVE) digitalWrite(BUZZER_PIN, LOW);
  else buzzerPwm.writeScaled(0.0);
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
  for (int k = 0; k < 4; ++k) sum += analogRead(ADC_PIN[i]);
  return sum / 4;
}

float measureJoint(int i) {
  float servoDeg = (readRaw(i) - ADC_AT_0[i]) * 180.0f / (ADC_AT_180[i] - ADC_AT_0[i]);
  return (servoDeg - OFFSET[i]) / DIR[i];
}

void writeServo(int i, float joint) {
  joint = constrain(joint, 0.0f, JOINT_MAX[i]);
  float s = constrain(OFFSET[i] + DIR[i] * joint, 0.0f, 180.0f);
  servo[i].writeMicroseconds(PULSE_MIN + (int)(s * (PULSE_MAX - PULSE_MIN) / 180.0f + 0.5f));
}

void handleLine(char *s) {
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
    if (!attached) servo[i].attach(SERVO_PIN[i], PULSE_MIN, PULSE_MAX);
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
  for (int t = 0; t < 4; ++t) ESP32PWM::allocateTimer(t);
  for (int i = 0; i < N; ++i) measured[i] = measureJoint(i);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  if (!BUZZER_ACTIVE) {
    buzzerPwm.attachPin(BUZZER_PIN, MOVE_FREQ, 10);
    buzzerPwm.writeScaled(0.0);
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
