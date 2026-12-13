// 6-servo arm (5 DOF + gripper) driver: Arduino Mega + PCA9685 16-ch PWM board.
// Wiring: PCA9685 SDA -> Mega pin 20, SCL -> pin 21, VCC -> Mega 5V, GND -> Mega GND.
//         Servo power goes into the PCA9685 V+ screw terminal from a separate 5-6 V supply
//         (3x MG995 can pull ~2.5 A each when stalled). Never power servos from the Mega 5V pin.
// Library: "Adafruit PWM Servo Driver Library".
//
// Serial 115200 baud, one command per line. Every command answers exactly one line: "OK ..." or "ERR ...".
//   E                   enable: each joint jumps to HOME, one at a time (do this first; place the arm
//                       near HOME by hand beforehand so the jumps are small)
//   A b s e wr wp g     move all 6 joints (degrees); all joints start and finish together
//   E i [deg]           enable only joint i (0..5) at HOME, or at deg; the others stay as they are.
//                       Use this instead of E once the pen is glued: the gripper (5) must stay off.
//   D                   report individual joint-release support
//   D i                 release only joint i, keeping its last commanded angle for P and A
//   A ...               a joint that is off must be given its current angle (see P)
//   J i deg             move one joint, i = 0..5 (same order as A); that joint must be enabled
//   V degPerSec         peak speed of the fastest-moving joint (1..120); moves ease in and out
//   M 0|1               easing off/on. M 0 = constant speed with no slow-down, so many small A moves
//                       in a row (a streamed path) run smoothly. Default M 1.
//   P                   report position:  POS b s e wr wp g EN <6 digits, 1 = holding> GUARD 0|1
//   T [b s e wr wp g]   estimated gravity load on shoulder/elbow/wrist_pitch for the current (or given)
//                       pose:  LOAD shoulder <% of limit> <g*cm> elbow ... wrist_pitch ...
//   B                   Mega 5 V supply in mV now, and the lowest since the last B:  VCC <mV> MIN <mV>
//   R ch us             raw pulse (500..2500 us, 0 = off) on any PCA9685 channel 0..15, for wiring checks.
//                       Bypasses limits and the gravity guard; X / ! also turn these off.
//   G 0|1               gravity guard off/on. A, J and E refuse any pose or path over the limit
//                       ("ERR load <joint> <%>"). Off is for calibration only, with the arm supported.
//   X                   release all servos (they go limp)
//   !                   emergency stop: works even in the middle of a move, releases all servos.
//                       Mid-move the command answers "ERR stopped"; when idle the board prints "STOPPED".
// Servos start released (limp) on power-up and reset. Nothing moves until E.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

Adafruit_PWMServoDriver pwm(0x40);

const uint8_t N = 6;
const char *const NAME[N] = {"base", "shoulder", "elbow", "wrist_roll", "wrist_pitch", "gripper"};

// ---- Per-joint configuration: EDIT to match your wiring and calibration ----
const uint8_t CH[N]        = {1, 4, 6, 8, 10, 12};           // PCA9685 channel of each joint (verified by test)
const int     PULSE_MIN[N] = {500, 500, 500, 500, 500, 500};  // us at 0 deg   (MG995 x3, MG90S x3)
const int     PULSE_MAX[N] = {2500, 2500, 2500, 2400, 2400, 2400}; // us at 180 deg
// Start pose used by E: lower segment ~15 deg forward of vertical, forearm horizontal, gripper
// in line (checked on a photo). The arm holds this pose by itself. Place it near here by hand
// before E so the switch-on jumps are small.
const float   HOME[N]      = {90, 135, 90, 90, 90, 90};
// Command endpoints match the 0–180 degree pulse calibration.
const float   MIN_A = 0;
const float   MAX_A = 180;
// Keep interpolation and the gravity model in the original calibrated coordinates.
float commandScale = 1;

// ---- Gravity model: the servos are too weak to hold the arm once it leans too far ----
// Shoulder, elbow and wrist_pitch tilt in one vertical plane. Every pose, and every point along
// a move, is checked so the gravity torque on each of them stays under TAU_MAX.
// UP_*: servo angle at which that link points straight up (shoulder) or continues straight on
//       from the link below it (elbow, wrist_pitch).  DIR_*: +1 if a larger angle tilts it forward.
// Measured from a side photo at shoulder 135 / elbow 90 / wrist_pitch 90 (about +-5 deg).
const float  UP_SHOULDER = 150, UP_ELBOW = 15, UP_WRIST = 90;
const int8_t DIR_SHOULDER = -1, DIR_ELBOW = 1, DIR_WRIST = -1;    // larger: shoulder tilts back, elbow lowers forearm, tilt lifts pen tip (tested with pen)
// Lengths in cm, masses in grams (estimates; only their ratios matter once TAU_MAX is calibrated).
const float L1 = 13, L2 = 12.5; // shoulder axis -> elbow axis, elbow axis -> wrist_pitch axis (measured)
const float M1 = 100, C1 = 6;   // upper arm + elbow servo: mass, centre of mass distance from shoulder axis
const float M2 = 60,  C2 = 6;   // forearm + wrist_roll servo: mass, distance from elbow axis
const float M3 = 60,  C3 = 5;   // wrist_pitch servo + gripper (+ pen): mass, distance from wrist_pitch axis
// Torque each servo may hold, in gram-force*cm, same units as the model. Tested 2026-12-02: held
// with no strain: shoulder 110/elbow 90 and the start pose; with the measured lengths these compute as
// shoulder 2666, elbow 1410, wrist_pitch 300 (supply stayed ~4.85 V). Breaking point not found yet.
const float TAU_MAX[3] = {2800, 1500, 320};    // shoulder, elbow, wrist_pitch
// ---------------------------------------------------------------------------

const float    OSC_HZ = 27000000;   // PCA9685 oscillator; real chips are ~25-27 MHz (calibration absorbs the error)
const uint16_t TICK_MS = 20;        // one servo frame at 50 Hz
const uint16_t ENABLE_GAP_MS = 700;  // pause between joints during E, limits the current spike

const char *const LOAD_NAME[3] = {"shoulder", "elbow", "wrist_pitch"};

float cur[N];
bool en[N];                         // which joints are receiving pulses (holding)

bool allEnabled() {
  for (uint8_t i = 0; i < N; i++) if (!en[i]) return false;
  return true;
}
bool guard = true;                  // gravity check on; G 0 turns it off for calibration only
bool easing = true;                 // M 0: constant speed, no slow-down at the ends (for streamed paths)
float speedDps = 30;                // start slow
float usPerTick;

uint16_t vccMinMv = 65535;
unsigned long lastVcc = 0;

// The Mega's own 5 V, measured against its internal 1.1 V reference: no wiring needed. Absolute
// accuracy is about +-10%, but drops show reliably. If the servos are fed from this 5 V (USB or the
// Mega 5V pin), it sags when they strain.
uint16_t readVccMv() {
  ADMUX = _BV(REFS0) | 0x1E;          // reference AVcc, input = 1.1 V bandgap (MUX4:1 set, MUX5 clear)
  ADCSRB &= ~_BV(MUX5);
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  uint16_t adc = ADC;
  return adc ? (uint16_t)(1100UL * 1023 / adc) : 0;
}

void sampleVcc() {                     // keeps the lowest reading since the last B command
  if (millis() - lastVcc < 5) return;
  lastVcc = millis();
  uint16_t v = readVccMv();
  if (v < vccMinMv) vccMinMv = v;
}

char buf[64];
uint8_t len = 0;
bool tooLong = false, lineReady = false, estop = false;

void writeServo(uint8_t i, float deg) {
  float us = PULSE_MIN[i] + (PULSE_MAX[i] - PULSE_MIN[i]) * deg / 180.0;
  pwm.setPWM(CH[i], 0, (uint16_t)(us / usPerTick + 0.5));
}

void releaseAll() {
  for (uint8_t c = 0; c < 16; c++) pwm.setPWM(c, 0, 4096);    // 4096 = full off (all 16, incl. R pulses)
  memset(en, 0, sizeof(en));
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '!') { estop = true; continue; }
    if (lineReady) continue;          // host must wait for the reply before sending the next command
    if (c == '\r') continue;
    if (c == '\n') { buf[len] = 0; lineReady = true; continue; }
    if (len < sizeof(buf) - 1) buf[len++] = c; else tooLong = true;
  }
}

// Wait, servicing serial. Returns false (and releases everything) on emergency stop.
bool waitUntil(unsigned long t) {
  while ((long)(millis() - t) < 0) {
    readSerial();
    sampleVcc();
    if (estop) { releaseAll(); estop = false; return false; }
  }
  return true;
}

// Gravity torque on shoulder, elbow, wrist_pitch for pose q, as a fraction of TAU_MAX.
void gravityLoad(const float *q, float *load) {
  const float D2R = PI / 180;
  float a1 = DIR_SHOULDER * (q[1] - UP_SHOULDER) * D2R;   // absolute tilt of each link from vertical
  float a2 = a1 + DIR_ELBOW * (q[2] - UP_ELBOW) * D2R;
  float a3 = a2 + DIR_WRIST * (q[4] - UP_WRIST) * D2R;
  float s1 = sin(a1), s2 = sin(a2), s3 = sin(a3);
  float tw = M3 * C3 * s3;
  float te = (M2 * C2 + M3 * L2) * s2 + tw;
  float ts = (M1 * C1 + (M2 + M3) * L1) * s1 + te;
  load[0] = fabs(ts) / TAU_MAX[0];
  load[1] = fabs(te) / TAU_MAX[1];
  load[2] = fabs(tw) / TAU_MAX[2];
}

// Index (0..2) of the most overloaded servo for pose q, or -1 if all are under their limit.
int8_t overloaded(const float *q, float *worst) {
  float load[3];
  gravityLoad(q, load);
  int8_t bad = -1;
  *worst = 0;
  for (uint8_t j = 0; j < 3; j++)
    if (load[j] > 1.0 && load[j] > *worst) { *worst = load[j]; bad = j; }
  return bad;
}

// Moves follow an eased (cosine) speed profile: they start and stop gently instead of jolting.
// Its peak speed is PI/2 times the average, so the move is stretched by PI/2 to keep the peak
// at speedDps. The path is the same straight line in joint space, only the timing changes.
uint16_t stepsTo(const float *t) {
  float maxd = 0;
  for (uint8_t i = 0; i < N; i++) maxd = max(maxd, (float)fabs(t[i] - cur[i]));
  return max(1, (int)ceil(maxd * (easing ? PI / 2 : 1.0) / (speedDps * TICK_MS / 1000.0)));
}

void poseAt(const float *t, uint16_t k, uint16_t steps, const float *start, float *out) {
  float x = (float)k / steps;
  float f = easing ? 0.5 - 0.5 * cos(PI * x) : x;  // eased: 0 -> 1, slow at both ends
  for (uint8_t i = 0; i < N; i++) out[i] = start[i] + (t[i] - start[i]) * f;
}

// Checks every point the move would pass through. Prints the error and returns false if any is too heavy.
bool checkLoad(const float *t) {
  if (!guard) return true;
  uint16_t steps = stepsTo(t);
  float q[N], worst;
  for (uint16_t k = 1; k <= steps; k++) {
    poseAt(t, k, steps, cur, q);
    int8_t bad = overloaded(q, &worst);
    if (bad >= 0) {
      Serial.print("ERR load "); Serial.print(LOAD_NAME[bad]); Serial.print(' ');
      Serial.print(worst * 100, 0); Serial.println('%');
      return false;
    }
  }
  return true;
}

// Linear interpolation of all joints, so they arrive together. Returns false if stopped.
bool moveTo(const float *t) {
  float start[N], q[N];
  memcpy(start, cur, sizeof(start));
  uint16_t steps = stepsTo(t);
  unsigned long next = millis();
  for (uint16_t k = 1; k <= steps; k++) {
    poseAt(t, k, steps, start, q);
    for (uint8_t i = 0; i < N; i++) {
      if (en[i] && (q[i] != cur[i] || k == 1)) { cur[i] = q[i]; writeServo(i, q[i]); }
    }
    next += TICK_MS;
    if (!waitUntil(next)) return false;
  }
  for (uint8_t i = 0; i < N; i++) cur[i] = t[i];
  return true;
}

// Parses the remaining tokens as numbers. Returns count, or -1 on a bad token / too many.
int parseNumbers(float *out, int maxCount) {
  int n = 0;
  char *tok;
  while ((tok = strtok(NULL, " \t")) != NULL) {
    if (n >= maxCount) return -1;
    char *end;
    double v = strtod(tok, &end);
    if (end == tok || *end != 0 || isnan(v) || isinf(v)) return -1;
    out[n++] = v;
  }
  return n;
}

bool checkRange(const float *t) {
  for (uint8_t i = 0; i < N; i++) {
    if (t[i] < MIN_A || t[i] > MAX_A) {
      Serial.print("ERR range "); Serial.print(NAME[i]);
      Serial.print(' '); Serial.print(MIN_A, 0); Serial.print(".."); Serial.println(MAX_A * commandScale, 0);
      return false;
    }
  }
  return true;
}

void reportMove(bool ok) { Serial.println(ok ? "OK" : "ERR stopped"); }

void handle(char *s) {
  char *tok = strtok(s, " \t");
  if (!tok) return;                           // blank line: no reply
  if (tok[1] != 0) { Serial.println("ERR unknown"); return; }
  char cmd = toupper(tok[0]);
  float v[N + 1];
  int n = parseNumbers(v, N + 1);
  if (n < 0) { Serial.println("ERR number"); return; }

  switch (cmd) {
    case 'E': {
      if (n == 1 || n == 2) {                 // E i [deg]: enable one joint at HOME (or deg); others unchanged
        if (v[0] != (int)v[0] || v[0] < 0 || v[0] >= N) { Serial.println("ERR args"); return; }
        uint8_t i = v[0];
        if (en[i]) { Serial.println("OK"); return; }   // already holding: use J to move it
        float deg = n == 2 ? v[1] / commandScale : HOME[i];
        if (deg < MIN_A || deg > MAX_A) {
          Serial.print("ERR range "); Serial.print(NAME[i]); Serial.print(' ');
          Serial.print(MIN_A, 0); Serial.print(".."); Serial.println(MAX_A * commandScale, 0);
          return;
        }
        cur[i] = deg; en[i] = true; writeServo(i, deg);
        Serial.println("OK");
        return;
      }
      if (n != 0) { Serial.println("ERR args"); return; }
      if (!checkRange(HOME)) return;
      if (allEnabled()) { Serial.println("OK"); return; }
      float worst;
      int8_t bad = guard ? overloaded(HOME, &worst) : -1;
      if (bad >= 0) { Serial.print("ERR load home "); Serial.println(LOAD_NAME[bad]); return; }
      for (uint8_t i = 0; i < N; i++) {
        if (en[i]) continue;
        cur[i] = HOME[i];
        en[i] = true;                         // so a stop mid-enable releases what is already on
        writeServo(i, HOME[i]);
        if (!waitUntil(millis() + ENABLE_GAP_MS)) { reportMove(false); return; }
      }
      Serial.println("OK");
      return;
    }
    case 'D': {
      if (n == 0) { Serial.println("OK release-joint"); return; }
      if (n != 1 || v[0] != (int)v[0] || v[0] < 0 || v[0] >= N) {
        Serial.println("ERR args");
        return;
      }
      uint8_t i = (uint8_t)v[0];
      pwm.setPWM(CH[i], 0, 4096);
      en[i] = false;
      Serial.println("OK");
      return;
    }

    case 'A': {
      if (n != N) { Serial.println("ERR args"); return; }
      if (commandScale != 1) {
        for (uint8_t i = 0; i < N; i++) v[i] /= commandScale;
      }
      // A joint that is off (e.g. the gripper once a pen is glued to it) must keep its current angle.
      for (uint8_t i = 0; i < N; i++) {
        if (!en[i]) {
          if (fabs(v[i] - cur[i]) > 0.01f) { Serial.print("ERR not_enabled "); Serial.println(NAME[i]); return; }
          v[i] = cur[i];
        }
      }
      if (!checkRange(v) || !checkLoad(v)) return;
      reportMove(moveTo(v));
      return;
    }
    case 'J': {
      if (n != 2 || v[0] != (int)v[0] || v[0] < 0 || v[0] >= N) { Serial.println("ERR args"); return; }
      if (!en[(int)v[0]]) { Serial.println("ERR not_enabled"); return; }
      float t[N];
      memcpy(t, cur, sizeof(t));
      t[(int)v[0]] = v[1] / commandScale;
      if (!checkRange(t) || !checkLoad(t)) return;
      reportMove(moveTo(t));
      return;
    }
    case 'T': {                               // estimated gravity load, for the current or a given pose
      if (n != 0 && n != N) { Serial.println("ERR args"); return; }
      if (n == N && commandScale != 1) {
        for (uint8_t i = 0; i < N; i++) v[i] /= commandScale;
      }
      float load[3];
      gravityLoad(n == N ? v : cur, load);
      Serial.print("LOAD");
      for (uint8_t j = 0; j < 3; j++) {
        Serial.print(' '); Serial.print(LOAD_NAME[j]); Serial.print(' ');
        Serial.print(load[j] * 100, 0); Serial.print("% "); Serial.print(load[j] * TAU_MAX[j], 0);
      }
      Serial.println();
      return;
    }
    case 'M': {                               // M 1: eased moves (default); M 0: constant speed, for streamed paths
      if (n != 1 || (v[0] != 0 && v[0] != 1)) { Serial.println("ERR args 0|1"); return; }
      easing = v[0] == 1;
      Serial.println(easing ? "OK ease 1" : "OK ease 0");
      return;
    }
    case 'B': {                               // supply voltage now, and lowest since the last B
      if (n != 0) { Serial.println("ERR args"); return; }
      uint16_t now = readVccMv();
      Serial.print("VCC "); Serial.print(now);
      Serial.print(" MIN "); Serial.println(min(now, vccMinMv));
      vccMinMv = 65535;
      return;
    }
    case 'R': {                               // R ch us: raw pulse on any PCA9685 channel (wiring checks); us 0 = off
      if (n != 2 || v[0] != (int)v[0] || v[0] < 0 || v[0] > 15 || (v[1] != 0 && (v[1] < 500 || v[1] > 2500))) {
        Serial.println("ERR args ch 0..15, us 0 or 500..2500"); return;
      }
      pwm.setPWM((uint8_t)v[0], 0, v[1] == 0 ? 4096 : (uint16_t)(v[1] / usPerTick + 0.5));
      Serial.println("OK");
      return;
    }
    case 'G': {
      if (n != 1 || (v[0] != 0 && v[0] != 1)) { Serial.println("ERR args 0|1"); return; }
      guard = v[0] == 1;
      Serial.println(guard ? "OK guard 1" : "OK guard 0 (calibration only: support the arm by hand)");
      return;
    }
    case 'V': {
      if (n != 1 || v[0] < 1 || v[0] > 120) { Serial.println("ERR args 1..120"); return; }
      speedDps = v[0];
      Serial.println("OK");
      return;
    }
    case 'Q': {
      if (n != 1 || (v[0] != 180 && v[0] != 270)) { Serial.println("ERR args 180|270"); return; }
      for (uint8_t i = 0; i < N; i++) {
        if (en[i]) { Serial.println("ERR release first"); return; }
      }
      commandScale = v[0] / MAX_A;
      Serial.println(commandScale == 1 ? "OK scale 180" : "OK scale 270");
      return;
    }
    case 'P': {
      Serial.print("POS");
      for (uint8_t i = 0; i < N; i++) {
        Serial.print(' '); Serial.print(cur[i] * commandScale, commandScale == 1 ? 1 : 2);
      }
      Serial.print(" EN ");
      for (uint8_t i = 0; i < N; i++) Serial.print(en[i] ? '1' : '0');
      Serial.print(" GUARD "); Serial.println(guard ? 1 : 0);
      return;
    }
    case 'X': {
      releaseAll();
      Serial.println("OK");
      return;
    }
  }
  Serial.println("ERR unknown");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  // The PCA9685 keeps its outputs across an Arduino reset. Turn every channel off before
  // pwm.begin(), which briefly runs the chip at 1 kHz and would otherwise twitch any servo still driven.
  Wire.beginTransmission(0x40);
  Wire.write((uint8_t)0xFD);                  // ALL_LED_OFF_H
  Wire.write((uint8_t)0x10);                  // full off
  Wire.endTransmission();

  pwm.begin();
  pwm.setOscillatorFrequency(OSC_HZ);
  pwm.setPWMFreq(50);
  delay(10);
  usPerTick = 1e6 * (pwm.readPrescale() + 1) / OSC_HZ;
  releaseAll();
  for (uint8_t i = 0; i < N; i++) cur[i] = HOME[i];
  for (uint8_t k = 0; k < 10; k++) { readVccMv(); delay(2); }   // let the 1.1 V reference settle
  vccMinMv = 65535;
  Serial.println("READY");
}

void loop() {
  readSerial();
  sampleVcc();
  if (estop) { releaseAll(); estop = false; Serial.println("STOPPED"); }
  if (lineReady) {
    if (tooLong) Serial.println("ERR too_long");
    else handle(buf);
    len = 0;
    tooLong = false;
    lineReady = false;
  }
}
