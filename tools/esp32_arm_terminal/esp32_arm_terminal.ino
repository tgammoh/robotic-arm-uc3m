// 3-joint jog terminal for commissioning, with zero + soft limits stored in flash (23 Nov 2026).
// ESP32 Dev Module, 115200 baud. Pins from claude/full-schematic-2026-11-23.md.
// Commands (single bytes):
//   '1' '2' '3'  select joint J1 base / J2 shoulder / J3 elbow
//   '+' '-'      run the selected joint for PULSE_MS (each new key restarts the timer: hold = continuous)
//   '0' or ' '   stop everything
//   'u' 'd'      PWM +10 / -10
//   'z'          zero of the selected joint = here (clears its limits, they are relative to the zero)
//   '[' ']'      min / max soft limit of the selected joint = here (needs a zero first)
//   'c'          clear zero + limits of the selected joint
//   'i'          invert the motor direction of the selected joint ("+" button runs the other way)
//   'n'          invert the angle sign of the selected joint (stored limits are mirrored)
//   'p'          print the stored config of all joints
// Zero and limits are saved in flash (Preferences namespace "arm", keys z1 n1 x1 ... z3 n3 x3, NAN = not set).
// Inversions: keys m1..m3 (motor sign) and s1..s3 (angle sign), +1 or -1.
// Goal after commissioning: "+" = positive physical direction AND the angle grows.
// Limits block motion that goes further past them and stop a running joint when it reaches one.
// Output at 20 Hz: S,deg1,deg2,deg3,mv1,mv2,mv3,sel,dir,pwm,rel1,rel2,rel3
// Angle continuity (25 Nov): rel is NOT wrapped at +-180 around the zero any more.
//   - both limits set: rel lives in a 360 deg window centred on the middle of [min, max], so the jump
//     sits in the part of the circle the joint never reaches (zero may even be outside the travel).
//   - otherwise (while finding the limits): rel is unwrapped sample by sample from the zero, so a sweep
//     past 180 deg gives -200, -250 ... instead of jumping to +160.
//   The travel max - min must stay below 340 deg.

#include <Preferences.h>

struct Joint { uint8_t pwm, in1, in2, sense; };
const Joint J[3] = {
  {25, 26, 27, 36},   // J1 base:     D1 ch A, sensor SVP
  {33, 32, 13, 39},   // J2 shoulder: D1 ch B, sensor SVN
  {18, 19, 23, 34},   // J3 elbow:    D2 ch A, sensor P34
};
// Sign of the RAW sensor change when IN1 is HIGH (measured 23 Nov: J1 up, J2 down, J3 up).
const int8_t M2A[3] = {+1, -1, +1};
int8_t msign[3] = {1, 1, 1}, ssign[3] = {1, 1, 1};

const uint8_t STBY = 4;
const float VDD_SENSOR_MV = 3300.0;
const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 8;
const uint8_t PWM_MIN = 30, PWM_MAX = 200;
const unsigned long PULSE_MS = 250, PRINT_MS = 50, SENSE_MS = 10;

Preferences prefs;
float zero_[3], mn[3], mx[3];
float mv[3], deg[3], rel[3];
float lastDeg[3];
bool contOk[3] = {false, false, false};   // rel[i] valid for sample-by-sample unwrapping
const float MAX_TRAVEL = 340.0f;
uint8_t pwmLevel = 70, sel = 0;
int8_t dir = 0;
unsigned long offAt = 0, lastPrint = 0, lastSense = 0;

float wrap180(float a) { a = fmodf(a + 180.0f, 360.0f); if (a < 0) a += 360.0f; return a - 180.0f; }

void readAll() {
  for (int i = 0; i < 3; i++) {
    uint32_t s = 0;
    for (uint8_t k = 0; k < 8; k++) s += analogReadMilliVolts(J[i].sense);
    mv[i] = s / 8.0f;
    deg[i] = 360.0f * mv[i] / VDD_SENSOR_MV;
    if (isnan(zero_[i])) { rel[i] = deg[i]; contOk[i] = false; continue; }
    float d = ssign[i] * wrap180(deg[i] - zero_[i]);            // -180..+180 around the zero
    if (!isnan(mn[i]) && !isnan(mx[i])) {
      float lo = 0.5f * (mn[i] + mx[i]) - 180.0f;                // window [lo, lo + 360) centred on the travel
      rel[i] = lo + fmodf(fmodf(d - lo, 360.0f) + 360.0f, 360.0f);
    } else if (contOk[i]) {
      rel[i] += ssign[i] * wrap180(deg[i] - lastDeg[i]);        // unwrap: no jump while sweeping
    } else {
      rel[i] = d;
    }
    contOk[i] = true;
    lastDeg[i] = deg[i];
  }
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

void stopAll() {
  for (int i = 0; i < 3; i++) {
    ledcWrite(J[i].pwm, 0);
    digitalWrite(J[i].in1, LOW);
    digitalWrite(J[i].in2, LOW);
  }
  digitalWrite(STBY, LOW);
  dir = 0;
}

// true if running the selected joint in motor direction d would push it further past a limit
bool blocked(int8_t d) {
  float change = d * M2A[sel] * msign[sel] * ssign[sel];
  if (change < 0 && !isnan(mn[sel]) && rel[sel] <= mn[sel]) return true;
  if (change > 0 && !isnan(mx[sel]) && rel[sel] >= mx[sel]) return true;
  return false;
}

void run(int8_t d) {
  if (blocked(d)) {
    if (dir != 0) stopAll();
    Serial.printf("# J%d at %s limit, only the other direction is allowed\n", sel + 1,
                  d * M2A[sel] * msign[sel] * ssign[sel] < 0 ? "min" : "max");
    return;
  }
  if (dir != 0 && d != dir) { stopAll(); delay(30); }   // brief brake before reversing
  for (int i = 0; i < 3; i++) if (i != sel) { ledcWrite(J[i].pwm, 0); digitalWrite(J[i].in1, LOW); digitalWrite(J[i].in2, LOW); }
  digitalWrite(STBY, HIGH);
  int8_t dm = d * msign[sel];              // physical driver direction
  digitalWrite(J[sel].in1, dm > 0 ? HIGH : LOW);
  digitalWrite(J[sel].in2, dm > 0 ? LOW : HIGH);
  ledcWrite(J[sel].pwm, pwmLevel);
  dir = d;
  offAt = millis() + PULSE_MS;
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
  Serial.begin(115200);
  delay(200);
  Serial.println("# ready: 3-joint terminal with soft limits");
  readAll();
  printCfg();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c >= '1' && c <= '3') { uint8_t s = c - '1'; if (s != sel) { stopAll(); sel = s; } }
    else if (c == '+') run(+1);
    else if (c == '-') run(-1);
    else if (c == '0' || c == ' ') stopAll();
    else if (c == 'u') { pwmLevel = min<int>(PWM_MAX, pwmLevel + 10); if (dir) ledcWrite(J[sel].pwm, pwmLevel); }
    else if (c == 'd') { pwmLevel = max<int>(PWM_MIN, pwmLevel - 10); if (dir) ledcWrite(J[sel].pwm, pwmLevel); }
    else if (c == 'z') {
      stopAll(); readAll();
      zero_[sel] = deg[sel]; mn[sel] = NAN; mx[sel] = NAN; contOk[sel] = false; saveJoint(sel); readAll();
      Serial.printf("# J%d zero saved at raw %.1f deg (limits cleared)\n", sel + 1, zero_[sel]);
    }
    else if (c == '[' || c == ']') {
      stopAll(); readAll();
      if (isnan(zero_[sel])) { Serial.printf("# J%d: set the zero (z) first\n", sel + 1); }
      else {
        float oldMn = mn[sel], oldMx = mx[sel];
        if (c == '[') mn[sel] = rel[sel]; else mx[sel] = rel[sel];
        if (!isnan(mn[sel]) && !isnan(mx[sel]) && mn[sel] > mx[sel]) { float t = mn[sel]; mn[sel] = mx[sel]; mx[sel] = t; }
        if (!isnan(mn[sel]) && !isnan(mx[sel]) && mx[sel] - mn[sel] > MAX_TRAVEL) {
          mn[sel] = oldMn; mx[sel] = oldMx;
          Serial.printf("# J%d limit refused: travel over %.0f deg\n", sel + 1, MAX_TRAVEL);
        } else {
          saveJoint(sel);
          Serial.printf("# J%d %s limit saved at %+.1f deg\n", sel + 1, c == '[' ? "min" : "max", rel[sel]);
        }
      }
    }
    else if (c == 'c') { stopAll(); zero_[sel] = mn[sel] = mx[sel] = NAN; contOk[sel] = false; saveJoint(sel); Serial.printf("# J%d zero + limits cleared\n", sel + 1); }
    else if (c == 'i') {
      stopAll(); msign[sel] = -msign[sel]; saveJoint(sel);
      Serial.printf("# J%d motor direction %s\n", sel + 1, msign[sel] > 0 ? "normal" : "INVERTED");
    }
    else if (c == 'n') {
      stopAll(); ssign[sel] = -ssign[sel];
      float a = mn[sel], b = mx[sel];            // mirror the limits: new min = -old max
      mn[sel] = isnan(b) ? NAN : -b; mx[sel] = isnan(a) ? NAN : -a;
      rel[sel] = -rel[sel];                      // keep the unwrapped branch
      saveJoint(sel); readAll();
      Serial.printf("# J%d angle sign %s (limits mirrored)\n", sel + 1, ssign[sel] > 0 ? "normal" : "INVERTED");
    }
    else if (c == 'p') printCfg();
  }

  if (millis() - lastSense >= SENSE_MS) {
    lastSense = millis();
    readAll();
    if (dir != 0 && blocked(dir)) {
      stopAll();
      Serial.printf("# J%d stopped at soft limit (%+.1f deg)\n", sel + 1, rel[sel]);
    }
  }
  if (dir != 0 && (long)(millis() - offAt) >= 0) stopAll();

  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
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
