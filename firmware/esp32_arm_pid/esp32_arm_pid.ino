// Position control for J1..J3 (PID + friction FF + gravity FF) with sensor protection. 25 Nov 2026.
// v5, 14 Dec 2026: wrist and gripper servos (W, G, Y, L commands). The motor and PID code is unchanged.
// ESP32 Dev Module, 115200 baud. Same pins, same flash namespace "arm" as esp32_arm_terminal,
// so the zero, limits and signs set with ARM GUI carry over. The old jog/zero/limit commands still work.
//
// Joint angle convention: rel = angle after zero and sign (deg), continuous inside the travel.
// u = command in % duty, + means "rel increases". Driver direction = sign(u) * M2A * ssign.
//
// Single-char commands (jog mode only for motion/config): 1 2 3 + - 0 space u d z [ ] c i n p (as before)
// Line commands (first char uppercase, end with \n):
//   M P / M J        position mode (hold all 3 joints) / jog mode (all off)
//   T a b c          targets in deg, '*' = keep (clamped to the soft limits)
//   V v              setpoint speed limit deg/s (0 = raw steps)
//   K j kp ki kd     gains of joint j (1..3): % per deg, % per deg*s, % per deg/s
//   U j us umax db   friction FF %, max duty %, error deadband deg
//   A ga gb          gravity FF: u2 += ga*cos(q2) + gb*cos(q2+q3), u3 += gb*cos(q2+q3)
//   O j duty ms max  open-loop burst on joint j (duty % signed, stops after ms, after max deg or near a limit)
//   E                save gains to flash      P   print gains
//   Q 1 / Q 0        100 Hz telemetry on/off (replaces the 20 Hz S line while on)
//   H                heartbeat (needed every <500 ms in position / open-loop mode)
//   R                reset sensor faults      X   stop everything (jog mode)
//   Z j angle        zero joint j so that the current pose reads `angle` deg; limits keep their place
//                    (jog mode only). 'z' = Z sel 0. Limits are no longer cleared by a new zero (v4).
// Output: S line 20 Hz (same as esp32_arm_terminal) or Q line 100 Hz:
//   Q,ms,q1,q2,q3,r1,r2,r3,u1,u2,u3,flags   flags: bit0-2 sample rejected J1-3, bit3-5 fault J1-3,
//                                           bit6 position mode, bit7 open-loop burst running
// Sensor protection: (1) median of 8 ADC reads, (2) reject out-of-range voltage or impossible jumps
// (keep last good value), (3) 30 rejected samples in a row (150 ms) = fault: motors off until R.
// Anti-vibration: controller uses the angle low-passed at ~14 Hz; inside the deadband the joint is
// 'settled' (no P/D/friction, gravity FF + frozen I only, motor short-braked when that is < 3 %)
// until |e| > deadband + 1.5 deg for 80 ms.
// Extra: a joint that keeps moving against its command for 200 ms = fault (wrong sign / runaway).
//
// Servos (v5): SG90 wrist on GPIO 17, SG90 gripper on GPIO 16, 50 Hz on LEDC channels 8 and 9
// (group 1, so they never share the 20 kHz motor timer on channels 0 to 2).
//   W q4             wrist angle in deg (0 = gripper in line with the forearm), clamped to [wlo, whi]
//   G pct            gripper opening 0..100 % (0 = closed, 100 = open)
//   Y s deg          calibration: raw servo angle (s = 1 wrist, 2 gripper), 5..175 deg; deg < 0 = signal off
//   L                print the servo calibration
//   L key value      set one value: wc (wrist servo deg at q4 = 0), wd (+1 or -1), wlo, whi (q4 limits),
//                    gc (gripper servo deg when closed), go (gripper servo deg when open),
//                    rate (max servo speed deg/s, default 30)
//   L save           save the servo calibration to flash
// The servos get no signal after boot until the first W, G or Y, so they do not jump at power-up.
// The servo has no feedback, so that FIRST command moves it at full speed from wherever it is:
// so the first command after boot (or after Y s -1) gets a 6 s soft start: one pulse every 200 ms
// instead of every 20 ms, so the servo creeps there weakly. Later moves are slowed to `rate`.
// X, faults and the watchdog do not touch the servos: the gripper keeps holding what it holds.

#include <Preferences.h>

struct Joint { uint8_t pwm, in1, in2, sense; };
const Joint J[3] = {
  {25, 26, 27, 36},   // J1 base
  {33, 32, 13, 39},   // J2 shoulder
  {18, 19, 23, 34},   // J3 elbow
};
const int8_t M2A[3] = {+1, -1, +1};   // raw sensor change sign when IN1 is HIGH (measured 23 Nov)
int8_t msign[3] = {1, 1, 1}, ssign[3] = {1, 1, 1};

const uint8_t STBY = 4;
const float VDD_MV = 3300.0f, DEG2RAD = 0.01745329f;
const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 8, PWM_MIN = 30, PWM_MAX = 200;
const unsigned long PULSE_MS = 250, S_MS = 50, Q_MS = 10, WD_MS = 1500;   // 14 Dec: 1.5 s (was 0.5 s, tripped when the laptop paused)
const uint32_t CTRL_US = 5000;                         // 200 Hz control loop
const float DALPHA = 0.32f;                            // speed low-pass, about 15 Hz at 200 Hz
const float QALPHA = 0.35f;                            // angle low-pass for the controller, about 14 Hz
const float DB_EXIT_ADD = 1.5f;                        // settled: leave when |e| > deadband + 1.5 deg ...
const int EXIT_N = 16;                                 // ... for 16 samples (80 ms) in a row (ignores jolts)
const float BRAKE_U = 3.0f;                            // settled and |hold command| < 3 %: short brake
const float MV_LO = 200.0f, MV_HI = 3100.0f;           // valid sensor window (all travels are inside it)
const float JUMP_DEG = 5.0f, PLAUS_DPS = 300.0f;       // max plausible change: 5 deg + 300 deg/s * time
const int FAULT_N = 30;                                // 30 rejected samples (150 ms) = fault
const float MAX_TRAVEL = 340.0f, I_MAX = 25.0f;

Preferences prefs;
float zero_[3], mn[3], mx[3];
float mv[3], deg[3], rel[3], lastDeg[3];
bool contOk[3];
float goodDeg[3]; bool goodOk[3]; uint32_t goodUs[3]; int rejN[3]; bool rejNow[3], fault[3];

float kp[3] = {2.0f, 2.0f, 2.0f}, ki[3] = {1.0f, 1.0f, 1.0f}, kd[3] = {0.05f, 0.05f, 0.05f};
float us_[3] = {8, 8, 8}, umax[3] = {50, 50, 50}, db[3] = {0.8f, 0.8f, 0.8f};
float ga = 0, gb = 0, vmax = 0;
float tgt[3], ref[3], integ[3], dqf[3], qPrev[3], u[3], qf[3];
bool settled[3];
int exitN[3];
int wrongN[3];
bool posMode = false, qStream = false;
int8_t olJ = -1; float olDuty = 0, olStart = 0, olMax = 0; unsigned long olEnd = 0;

uint8_t pwmLevel = 70, sel = 0;
int8_t dir = 0;
unsigned long offAt = 0, lastS = 0, lastQ = 0, lastCmd = 0;
uint32_t lastCtrl = 0;
char line[96]; int lineLen = -1;

float wrap180(float a) { a = fmodf(a + 180.0f, 360.0f); if (a < 0) a += 360.0f; return a - 180.0f; }
bool configured(int i) { return !isnan(zero_[i]) && !isnan(mn[i]) && !isnan(mx[i]); }

float readMv(uint8_t pin) {                            // layer 1: median of 8
  float v[8];
  for (int k = 0; k < 8; k++) {
    float x = analogReadMilliVolts(pin); int m = k;
    while (m > 0 && v[m - 1] > x) { v[m] = v[m - 1]; m--; }
    v[m] = x;
  }
  return 0.5f * (v[3] + v[4]);
}

void stopAll();

// ---------- servos (v5) ----------
const uint8_t SV_PIN[2] = {17, 16};                    // 0 = wrist, 1 = gripper
const uint8_t SV_CH[2]  = {8, 9};                      // LEDC group 1, away from the motor timer
const uint32_t SV_FREQ = 50;                           // 50 Hz = 20 ms period
const uint8_t SV_BITS = 14;
const float SV_US0 = 500.0f, SV_US180 = 2500.0f;       // pulse width at 0 and 180 deg
const float SV_LO = 5.0f, SV_HI = 175.0f;              // never drive the servo into its internal stops
float svRate = 30.0f;                                  // max servo speed, deg/s (L rate to change; saved with L save)
const unsigned long SV_MS = 20;                        // servo update period
float wc = 90, wd = 1, wlo = -90, whi = 90;            // wrist calibration
float gc = 90, go = 90;                                // gripper calibration (90/90 = no motion until calibrated)
float svTgt[2] = {90, 90}, svNow[2] = {90, 90};
int svSoft[2] = {0, 0};                                // soft start: periods left with sparse pulses
const int SV_SOFT_N = 300;                             // 300 x 20 ms = 6 s of soft start after the first command
const int SV_SOFT_EVERY = 10;                          // ... with one pulse every 10 periods (every 200 ms)
bool svOn[2] = {false, false};
unsigned long lastSv = 0;

uint32_t dutyOf(float d) {                             // servo angle (deg) -> LEDC duty
  float us = SV_US0 + (SV_US180 - SV_US0) * d / 180.0f;
  return (uint32_t)(us * ((1UL << SV_BITS) - 1) / 20000.0f);
}

void svWrite(int i, float d) { ledcWrite(SV_PIN[i], dutyOf(d)); }

void svSet(int i, float d) {                           // d = servo angle in deg
  d = constrain(d, SV_LO, SV_HI);
  svTgt[i] = d;
  if (!svOn[i]) { svOn[i] = true; svNow[i] = d; svSoft[i] = SV_SOFT_N; ledcWrite(SV_PIN[i], 0); }   // first command: soft start
}

void svOff(int i) { svOn[i] = false; svSoft[i] = 0; ledcWrite(SV_PIN[i], 0); }

void svUpdate() {                                      // move each servo toward its target at SV_RATE
  float st = svRate * SV_MS / 1000.0f;
  for (int i = 0; i < 2; i++) {
    if (!svOn[i]) continue;
    if (svSoft[i] > 0) {                               // soft start: the position is unknown, so creep there
      svNow[i] = svTgt[i];                             // with one weak pulse every 200 ms instead of every 20 ms
      svSoft[i]--;
      if (svSoft[i] == 0) svWrite(i, svNow[i]);        // then normal continuous pulses
      else ledcWrite(SV_PIN[i], (svSoft[i] % SV_SOFT_EVERY == 0) ? dutyOf(svNow[i]) : 0);
      continue;
    }
    if (svNow[i] == svTgt[i]) continue;
    svNow[i] += constrain(svTgt[i] - svNow[i], -st, st);
    svWrite(i, svNow[i]);
  }
}

void svLoad(Preferences &p) {
  wc = p.getFloat("swc", wc); wd = p.getFloat("swd", wd) < 0 ? -1 : 1;
  wlo = p.getFloat("swl", wlo); whi = p.getFloat("swh", whi);
  gc = p.getFloat("sgc", gc); go = p.getFloat("sgo", go);
  svRate = p.getFloat("srt", svRate);
}

void svSave(Preferences &p) {
  p.putFloat("swc", wc); p.putFloat("swd", wd); p.putFloat("swl", wlo); p.putFloat("swh", whi);
  p.putFloat("sgc", gc); p.putFloat("sgo", go); p.putFloat("srt", svRate);
}

void svPrint() {
  Serial.printf("# servo wc=%.1f wd=%+.0f wlo=%.1f whi=%.1f gc=%.1f go=%.1f rate=%.0f\n", wc, wd, wlo, whi, gc, go, svRate);
}

void readAll() {
  uint32_t now = micros();
  for (int i = 0; i < 3; i++) {
    mv[i] = readMv(J[i].sense);
    float d = 360.0f * mv[i] / VDD_MV;
    bool ok = mv[i] > MV_LO && mv[i] < MV_HI;          // layer 2: range + plausibility
    if (ok && goodOk[i]) {
      float allow = JUMP_DEG + PLAUS_DPS * (now - goodUs[i]) * 1e-6f;
      if (fabsf(wrap180(d - goodDeg[i])) > allow) ok = false;
    }
    rejNow[i] = !ok;
    if (ok) { goodDeg[i] = d; goodOk[i] = true; goodUs[i] = now; rejN[i] = 0; }
    else {
      if (!goodOk[i]) goodDeg[i] = d;                   // nothing better yet (boot / after R)
      if (++rejN[i] >= FAULT_N && !fault[i]) {          // layer 3: fault
        fault[i] = true;
        stopAll(); posMode = false;
        Serial.printf("# J%d sensor fault (%.0f mV), motors off. R to reset\n", i + 1, mv[i]);
      }
    }
    deg[i] = goodDeg[i];
    if (isnan(zero_[i])) { rel[i] = deg[i]; contOk[i] = false; continue; }
    float r = ssign[i] * wrap180(deg[i] - zero_[i]);
    if (!isnan(mn[i]) && !isnan(mx[i])) {
      float lo = 0.5f * (mn[i] + mx[i]) - 180.0f;
      rel[i] = lo + fmodf(fmodf(r - lo, 360.0f) + 360.0f, 360.0f);
    } else if (contOk[i]) rel[i] += ssign[i] * wrap180(deg[i] - lastDeg[i]);
    else rel[i] = r;
    contOk[i] = true;
    lastDeg[i] = deg[i];
  }
}

void motorOff(int i) { ledcWrite(J[i].pwm, 0); digitalWrite(J[i].in1, LOW); digitalWrite(J[i].in2, LOW); u[i] = 0; }

void stopAll() {
  for (int i = 0; i < 3; i++) { motorOff(i); integ[i] = 0; wrongN[i] = 0; }
  digitalWrite(STBY, LOW);
  dir = 0; olJ = -1;
}

void applyU(int i, float uu) {                         // uu in %, + = rel increases
  u[i] = uu;
  if (fabsf(uu) < 0.5f) { ledcWrite(J[i].pwm, 0); digitalWrite(J[i].in1, LOW); digitalWrite(J[i].in2, LOW); return; }
  int8_t dm = (uu > 0 ? 1 : -1) * M2A[i] * ssign[i];
  digitalWrite(J[i].in1, dm > 0 ? HIGH : LOW);
  digitalWrite(J[i].in2, dm > 0 ? LOW : HIGH);
  ledcWrite(J[i].pwm, (uint32_t)(fminf(fabsf(uu), 100.0f) * 2.55f));
}

void loadParams() {
  char k[4];
  for (int i = 0; i < 3; i++) {
    snprintf(k, 4, "kp%d", i + 1); kp[i] = prefs.getFloat(k, kp[i]);
    snprintf(k, 4, "ki%d", i + 1); ki[i] = prefs.getFloat(k, ki[i]);
    snprintf(k, 4, "kd%d", i + 1); kd[i] = prefs.getFloat(k, kd[i]);
    snprintf(k, 4, "us%d", i + 1); us_[i] = prefs.getFloat(k, us_[i]);
    snprintf(k, 4, "um%d", i + 1); umax[i] = prefs.getFloat(k, umax[i]);
    snprintf(k, 4, "db%d", i + 1); db[i] = prefs.getFloat(k, db[i]);
  }
  ga = prefs.getFloat("ga", 0); gb = prefs.getFloat("gb", 0); vmax = prefs.getFloat("vm", 0);
}

void saveParams() {
  char k[4];
  for (int i = 0; i < 3; i++) {
    snprintf(k, 4, "kp%d", i + 1); prefs.putFloat(k, kp[i]);
    snprintf(k, 4, "ki%d", i + 1); prefs.putFloat(k, ki[i]);
    snprintf(k, 4, "kd%d", i + 1); prefs.putFloat(k, kd[i]);
    snprintf(k, 4, "us%d", i + 1); prefs.putFloat(k, us_[i]);
    snprintf(k, 4, "um%d", i + 1); prefs.putFloat(k, umax[i]);
    snprintf(k, 4, "db%d", i + 1); prefs.putFloat(k, db[i]);
  }
  prefs.putFloat("ga", ga); prefs.putFloat("gb", gb); prefs.putFloat("vm", vmax);
}

void printParams() {
  for (int i = 0; i < 3; i++)
    Serial.printf("# par J%d kp=%.3f ki=%.3f kd=%.4f us=%.1f umax=%.1f db=%.2f\n", i + 1, kp[i], ki[i], kd[i], us_[i], umax[i], db[i]);
  Serial.printf("# grav ga=%.2f gb=%.2f vmax=%.1f\n", ga, gb, vmax);
}

void saveJoint(int i) {
  char k[3] = {0, (char)('1' + i), 0};
  k[0] = 'z'; prefs.putFloat(k, zero_[i]);
  k[0] = 'n'; prefs.putFloat(k, mn[i]);
  k[0] = 'x'; prefs.putFloat(k, mx[i]);
  k[0] = 'm'; prefs.putChar(k, msign[i]);
  k[0] = 's'; prefs.putChar(k, ssign[i]);
}

void printCfg() {
  for (int i = 0; i < 3; i++) {
    Serial.printf("# cfg J%d zero_raw=%s min=%s max=%s motor=%+d angle=%+d\n", i + 1,
      isnan(zero_[i]) ? "unset" : String(zero_[i], 1).c_str(),
      isnan(mn[i]) ? "unset" : String(mn[i], 1).c_str(),
      isnan(mx[i]) ? "unset" : String(mx[i], 1).c_str(), msign[i], ssign[i]);
  }
}

// ---------- jog (unchanged behaviour) ----------
bool blocked(int8_t d) {
  float change = d * M2A[sel] * msign[sel] * ssign[sel];
  if (change < 0 && !isnan(mn[sel]) && rel[sel] <= mn[sel]) return true;
  if (change > 0 && !isnan(mx[sel]) && rel[sel] >= mx[sel]) return true;
  return false;
}

void run(int8_t d) {
  if (posMode || olJ >= 0) { Serial.println("# jog ignored: position mode (X or M J first)"); return; }
  if (fault[sel]) { Serial.printf("# J%d has a sensor fault, R to reset\n", sel + 1); return; }
  if (blocked(d)) {
    if (dir != 0) stopAll();
    Serial.printf("# J%d at %s limit, only the other direction is allowed\n", sel + 1,
                  d * M2A[sel] * msign[sel] * ssign[sel] < 0 ? "min" : "max");
    return;
  }
  if (dir != 0 && d != dir) { stopAll(); delay(30); }
  for (int i = 0; i < 3; i++) if (i != sel) motorOff(i);
  digitalWrite(STBY, HIGH);
  int8_t dm = d * msign[sel];
  digitalWrite(J[sel].in1, dm > 0 ? HIGH : LOW);
  digitalWrite(J[sel].in2, dm > 0 ? LOW : HIGH);
  ledcWrite(J[sel].pwm, pwmLevel);
  dir = d;
  offAt = millis() + PULSE_MS;
}

// ---------- control ----------
float gravFF(int i) {
  float q23 = (rel[1] + rel[2]) * DEG2RAD;
  if (i == 1) return ga * cosf(rel[1] * DEG2RAD) + gb * cosf(q23);
  if (i == 2) return gb * cosf(q23);
  return 0;
}

void holdHere(int i) { tgt[i] = ref[i] = qf[i] = qPrev[i] = rel[i]; integ[i] = 0; settled[i] = false; exitN[i] = 0; }

void control(float dt) {
  for (int i = 0; i < 3; i++) {
    qf[i] += QALPHA * (rel[i] - qf[i]);                 // smoothed angle used by the controller
    float dq = (qf[i] - qPrev[i]) / dt;
    qPrev[i] = qf[i];
    dqf[i] += DALPHA * (dq - dqf[i]);
  }
  for (int i = 0; i < 3; i++) {
    if (fault[i]) { motorOff(i); continue; }
    if (i == olJ) {                                      // open-loop burst
      bool push = olDuty > 0;
      bool atLim = (push && rel[i] >= mx[i] - 2.0f) || (!push && rel[i] <= mn[i] + 2.0f);
      if (atLim || fabsf(rel[i] - olStart) >= olMax || (long)(millis() - olEnd) >= 0) {
        motorOff(i); olJ = -1;
        Serial.printf("# O done J%d moved %+.1f deg%s\n", i + 1, rel[i] - olStart, atLim ? " (limit)" : "");
        if (posMode) holdHere(i); else digitalWrite(STBY, LOW);
      } else applyU(i, olDuty);
      continue;
    }
    if (!posMode) continue;
    if (vmax > 0) { float st = vmax * dt; ref[i] += constrain(tgt[i] - ref[i], -st, st); }
    else ref[i] = tgt[i];
    float e = ref[i] - qf[i];
    if (settled[i]) {
      if (ref[i] != tgt[i]) { settled[i] = false; exitN[i] = 0; }
      else if (fabsf(e) > db[i] + DB_EXIT_ADD) { if (++exitN[i] >= EXIT_N) { settled[i] = false; exitN[i] = 0; } }
      else exitN[i] = 0;
    }
    else if (!settled[i] && fabsf(e) < db[i] && ref[i] == tgt[i] && fabsf(dqf[i]) < 10.0f) settled[i] = true;
    float uu = gravFF(i);
    if (!settled[i]) {                                   // correcting: P + D + friction kick + integrate
      uu += kp[i] * e - kd[i] * dqf[i] + us_[i] * constrain(e / 2.0f, -1.0f, 1.0f);
      bool sat = fabsf(uu + integ[i]) >= umax[i];
      if (!(sat && integ[i] * e > 0)) integ[i] = constrain(integ[i] + ki[i] * e * dt, -I_MAX, I_MAX);
    }                                                    // settled: only gravity FF + frozen integral hold it
    uu = constrain(uu + integ[i], -umax[i], umax[i]);
    if ((rel[i] > mx[i] + 2.0f && uu > 0) || (rel[i] < mn[i] - 2.0f && uu < 0)) uu = 0;   // never push past a limit
    if (fabsf(uu) > us_[i] + 15.0f && dqf[i] * uu < 0 && fabsf(dqf[i]) > 15.0f) wrongN[i]++; else wrongN[i] = 0;
    if (wrongN[i] > 40) {
      fault[i] = true; stopAll(); posMode = false;
      Serial.printf("# J%d moves against its command (sign or runaway): fault, motors off\n", i + 1);
      return;
    }
    if (settled[i] && fabsf(uu) < BRAKE_U) {             // hold with the motor shorted: resists slipping in the play
      u[i] = 0; ledcWrite(J[i].pwm, 0); digitalWrite(J[i].in1, HIGH); digitalWrite(J[i].in2, HIGH);
    } else applyU(i, uu);
  }
}

bool enterPos() {
  for (int i = 0; i < 3; i++) {
    if (!configured(i)) { Serial.printf("# J%d needs zero + min + max first\n", i + 1); return false; }
    if (fault[i]) { Serial.printf("# J%d has a sensor fault, R to reset\n", i + 1); return false; }
  }
  stopAll();
  for (int i = 0; i < 3; i++) { holdHere(i); dqf[i] = 0; }
  posMode = true; lastCmd = millis();
  digitalWrite(STBY, HIGH);
  Serial.println("# mode P (holding)");
  return true;
}

void toJog(const char *why) { stopAll(); posMode = false; Serial.printf("# mode J%s\n", why); }

// Move the zero so the current pose reads `angle` deg. The soft limits stay at the same
// physical positions (they are shifted by the same amount), so they are not lost. 25 Nov v4.
void setZeroAt(int j, float angle) {
  readAll();
  if (isnan(zero_[j])) zero_[j] = deg[j] - ssign[j] * angle;
  else {
    float delta = angle - rel[j];
    zero_[j] -= ssign[j] * delta;
    if (!isnan(mn[j])) mn[j] += delta;
    if (!isnan(mx[j])) mx[j] += delta;
  }
  zero_[j] = fmodf(fmodf(zero_[j], 360.0f) + 360.0f, 360.0f);
  contOk[j] = false; saveJoint(j); readAll();
  Serial.printf("# J%d zero moved: now %+.1f deg here (raw zero %.1f), limits %s..%s kept\n", j + 1, rel[j], zero_[j],
    isnan(mn[j]) ? "unset" : String(mn[j], 1).c_str(), isnan(mx[j]) ? "unset" : String(mx[j], 1).c_str());
  printCfg();
}

void handleLine(char *s) {
  char c = s[0];
  char *a[6]; int n = 0;
  for (char *t = strtok(s + 1, " ,\t"); t && n < 6; t = strtok(NULL, " ,\t")) a[n++] = t;
  int j = n > 0 ? atoi(a[0]) - 1 : -1;
  bool jok = j >= 0 && j < 3;
  if (c == 'H') return;
  if (c == 'X') { toJog(" (stop)"); return; }
  if (c == 'M' && n >= 1) { if (a[0][0] == 'P') enterPos(); else toJog(""); return; }
  if (c == 'T') {
    if (!posMode) { Serial.println("# T ignored: not in position mode"); return; }
    for (int i = 0; i < 3 && i < n; i++) {
      if (a[i][0] == '*') continue;
      float v = atof(a[i]);
      float cl = constrain(v, mn[i], mx[i]);
      if (cl != v) Serial.printf("# J%d target clamped %.1f -> %.1f\n", i + 1, v, cl);
      tgt[i] = cl; settled[i] = false;
    }
    return;
  }
  if (c == 'Z' && n >= 2 && jok) {          // Z j angle: the current pose of joint j reads `angle` deg
    if (posMode || olJ >= 0) { Serial.println("# Z ignored in position mode (X first)"); return; }
    stopAll(); setZeroAt(j, atof(a[1])); return;
  }
  if (c == 'V' && n >= 1) { vmax = fmaxf(0, atof(a[0])); Serial.printf("# vmax %.1f\n", vmax); return; }
  if (c == 'K' && n >= 4 && jok) { kp[j] = atof(a[1]); ki[j] = atof(a[2]); kd[j] = atof(a[3]); integ[j] = 0;
    Serial.printf("# J%d gains kp=%.3f ki=%.3f kd=%.4f\n", j + 1, kp[j], ki[j], kd[j]); return; }
  if (c == 'U' && n >= 4 && jok) { us_[j] = constrain(atof(a[1]), 0, 60); umax[j] = constrain(atof(a[2]), 5, 100); db[j] = fmaxf(0, atof(a[3]));
    Serial.printf("# J%d us=%.1f umax=%.1f db=%.2f\n", j + 1, us_[j], umax[j], db[j]); return; }
  if (c == 'A' && n >= 2) { ga = atof(a[0]); gb = atof(a[1]); Serial.printf("# grav ga=%.2f gb=%.2f\n", ga, gb); return; }
  if (c == 'E') { saveParams(); Serial.println("# gains saved to flash"); return; }
  if (c == 'P') { printParams(); return; }
  if (c == 'Q' && n >= 1) { qStream = atoi(a[0]) != 0; return; }
  if (c == 'R') { for (int i = 0; i < 3; i++) { fault[i] = false; rejN[i] = 0; goodOk[i] = false; } Serial.println("# faults reset"); return; }
  if (c == 'O' && n >= 4 && jok) {
    if (!configured(j)) { Serial.printf("# J%d needs zero + limits first\n", j + 1); return; }
    if (fault[j]) { Serial.printf("# J%d has a sensor fault\n", j + 1); return; }
    if (dir != 0) { stopAll(); }
    olDuty = constrain(atof(a[1]), -90, 90); olEnd = millis() + constrain(atol(a[2]), 10, 3000);
    olMax = fmaxf(1, atof(a[3])); olStart = rel[j]; olJ = j; integ[j] = 0; lastCmd = millis();
    digitalWrite(STBY, HIGH);
    return;
  }
  if (c == 'W' && n >= 1) {                 // wrist: q4 in deg, 0 = in line with the forearm
    float q4 = constrain(atof(a[0]), wlo, whi);
    svSet(0, wc + wd * q4); return;
  }
  if (c == 'G' && n >= 1) {                 // gripper: 0 % closed .. 100 % open
    float g = constrain(atof(a[0]), 0.0f, 100.0f);
    svSet(1, gc + (go - gc) * g / 100.0f); return;
  }
  if (c == 'Y' && n >= 2 && (j == 0 || j == 1)) {   // calibration: raw servo angle
    float d = atof(a[1]);
    if (d < 0) { svOff(j); Serial.printf("# servo %d signal off\n", j + 1); return; }
    svSet(j, d); Serial.printf("# servo %d raw %.0f deg\n", j + 1, constrain(d, SV_LO, SV_HI)); return;
  }
  if (c == 'L') {
    if (n == 0) { svPrint(); return; }
    if (strcmp(a[0], "save") == 0) { svSave(prefs); Serial.println("# servo calibration saved to flash"); svPrint(); return; }
    if (n >= 2) {
      float v = atof(a[1]);
      if      (strcmp(a[0], "wc") == 0)  wc = constrain(v, SV_LO, SV_HI);
      else if (strcmp(a[0], "wd") == 0)  wd = v < 0 ? -1 : 1;
      else if (strcmp(a[0], "wlo") == 0) wlo = constrain(v, -90.0f, 0.0f);
      else if (strcmp(a[0], "whi") == 0) whi = constrain(v, 0.0f, 90.0f);
      else if (strcmp(a[0], "gc") == 0)  gc = constrain(v, SV_LO, SV_HI);
      else if (strcmp(a[0], "go") == 0)  go = constrain(v, SV_LO, SV_HI);
      else if (strcmp(a[0], "rate") == 0) svRate = constrain(v, 5.0f, 300.0f);
      else { Serial.printf("# servo: unknown key %s (wc wd wlo whi gc go rate)\n", a[0]); return; }
      svPrint(); return;
    }
  }
  Serial.printf("# unknown command: %c\n", c);
}

void handleChar(char c) {
  lastCmd = millis();
  if (lineLen >= 0) {
    if (c == '\n' || c == '\r') { line[lineLen] = 0; lineLen = -1; handleLine(line); }
    else if (lineLen < 95) line[lineLen++] = c;
    return;
  }
  if (c >= 'A' && c <= 'Z') { lineLen = 0; line[lineLen++] = c; return; }
  bool cfgCmd = (c == 'z' || c == '[' || c == ']' || c == 'c' || c == 'i' || c == 'n');
  if (cfgCmd && (posMode || olJ >= 0)) { Serial.println("# config ignored in position mode"); return; }
  if (c >= '1' && c <= '3') { uint8_t s = c - '1'; if (s != sel) { if (!posMode) stopAll(); sel = s; } }
  else if (c == '+') run(+1);
  else if (c == '-') run(-1);
  else if (c == '0' || c == ' ') { if (posMode || olJ >= 0) toJog(" (stop)"); else stopAll(); }
  else if (c == 'u') { pwmLevel = min<int>(PWM_MAX, pwmLevel + 10); if (dir) ledcWrite(J[sel].pwm, pwmLevel); }
  else if (c == 'd') { pwmLevel = max<int>(PWM_MIN, pwmLevel - 10); if (dir) ledcWrite(J[sel].pwm, pwmLevel); }
  else if (c == 'z') { stopAll(); setZeroAt(sel, 0.0f); }
  else if (c == '[' || c == ']') {
    stopAll(); readAll();
    if (isnan(zero_[sel])) Serial.printf("# J%d: set the zero (z) first\n", sel + 1);
    else {
      float oMn = mn[sel], oMx = mx[sel];
      if (c == '[') mn[sel] = rel[sel]; else mx[sel] = rel[sel];
      if (!isnan(mn[sel]) && !isnan(mx[sel]) && mn[sel] > mx[sel]) { float t = mn[sel]; mn[sel] = mx[sel]; mx[sel] = t; }
      if (!isnan(mn[sel]) && !isnan(mx[sel]) && mx[sel] - mn[sel] > MAX_TRAVEL) {
        mn[sel] = oMn; mx[sel] = oMx; Serial.printf("# J%d limit refused: travel over %.0f deg\n", sel + 1, MAX_TRAVEL);
      } else { saveJoint(sel); Serial.printf("# J%d %s limit saved at %+.1f deg\n", sel + 1, c == '[' ? "min" : "max", rel[sel]); }
    }
  }
  else if (c == 'c') { stopAll(); zero_[sel] = mn[sel] = mx[sel] = NAN; contOk[sel] = false; saveJoint(sel); Serial.printf("# J%d zero + limits cleared\n", sel + 1); }
  else if (c == 'i') { stopAll(); msign[sel] = -msign[sel]; saveJoint(sel);
    Serial.printf("# J%d motor direction %s\n", sel + 1, msign[sel] > 0 ? "normal" : "INVERTED"); }
  else if (c == 'n') {
    stopAll(); ssign[sel] = -ssign[sel];
    float a = mn[sel], b = mx[sel];
    mn[sel] = isnan(b) ? NAN : -b; mx[sel] = isnan(a) ? NAN : -a;
    rel[sel] = -rel[sel];
    saveJoint(sel); readAll();
    Serial.printf("# J%d angle sign %s (limits mirrored)\n", sel + 1, ssign[sel] > 0 ? "normal" : "INVERTED");
  }
  else if (c == 'p') printCfg();
}

void setup() {
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);
  for (int i = 0; i < 3; i++) {
    pinMode(J[i].in1, OUTPUT); pinMode(J[i].in2, OUTPUT);
    digitalWrite(J[i].in1, LOW); digitalWrite(J[i].in2, LOW);
    ledcAttach(J[i].pwm, PWM_FREQ, PWM_BITS);
    ledcWrite(J[i].pwm, 0);
    analogSetPinAttenuation(J[i].sense, ADC_11db);
  }
  for (int i = 0; i < 2; i++) {                        // servos AFTER the motors, on their own channels
    ledcAttachChannel(SV_PIN[i], SV_FREQ, SV_BITS, SV_CH[i]);
    ledcWrite(SV_PIN[i], 0);                           // no signal until the first command
  }
  analogReadResolution(12);
  prefs.begin("arm", false);
  for (int i = 0; i < 3; i++) {
    char k[3] = {0, (char)('1' + i), 0};
    k[0] = 'z'; zero_[i] = prefs.getFloat(k, NAN);
    k[0] = 'n'; mn[i] = prefs.getFloat(k, NAN);
    k[0] = 'x'; mx[i] = prefs.getFloat(k, NAN);
    k[0] = 'm'; msign[i] = prefs.getChar(k, 1) < 0 ? -1 : 1;
    k[0] = 's'; ssign[i] = prefs.getChar(k, 1) < 0 ? -1 : 1;
  }
  loadParams();
  svLoad(prefs);
  Serial.begin(115200);
  delay(200);
  Serial.println("# ready: esp32_arm_pid v5 (position control + sensor protection + servos)");
  readAll();
  for (int i = 0; i < 3; i++) qPrev[i] = qf[i] = rel[i];
  printCfg();
  printParams();
  svPrint();
  lastCtrl = micros();
}

void loop() {
  while (Serial.available()) handleChar(Serial.read());

  uint32_t now = micros();
  if (now - lastCtrl >= CTRL_US) {
    float dt = (now - lastCtrl) * 1e-6f;
    lastCtrl = now;
    readAll();
    if (dir != 0 && blocked(dir)) { stopAll(); Serial.printf("# J%d stopped at soft limit (%+.1f deg)\n", sel + 1, rel[sel]); }
    if (dir != 0 && fault[sel]) stopAll();
    control(dt);
  }
  if (dir != 0 && (long)(millis() - offAt) >= 0) stopAll();
  if (millis() - lastSv >= SV_MS) { lastSv = millis(); svUpdate(); }
  if ((posMode || olJ >= 0) && millis() - lastCmd > WD_MS) { toJog(" (watchdog: no heartbeat)"); }

  if (qStream && millis() - lastQ >= Q_MS) {
    lastQ = millis();
    uint8_t f = 0;
    for (int i = 0; i < 3; i++) { if (rejNow[i]) f |= 1 << i; if (fault[i]) f |= 8 << i; }
    if (posMode) f |= 64;
    if (olJ >= 0) f |= 128;
    Serial.printf("Q,%lu,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u\n", millis(),
      rel[0], rel[1], rel[2], ref[0], ref[1], ref[2], u[0], u[1], u[2], f);
  } else if (!qStream && millis() - lastS >= S_MS) {
    lastS = millis();
    Serial.print("S");
    for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(deg[i], 1); }
    for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(mv[i], 0); }
    Serial.print(','); Serial.print(sel + 1);
    Serial.print(','); Serial.print(dir);
    Serial.print(','); Serial.print(pwmLevel);
    for (int i = 0; i < 3; i++) { Serial.print(','); Serial.print(rel[i], 1); }
    Serial.println();
  }
}
