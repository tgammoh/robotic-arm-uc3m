/*
 * joint_test.ino - motor + AS5600 together: live angle, total rotation,
 *                  speed, and a simple closed-loop "go to angle"
 *
 * Board: ESP32 38-pin (Arduino IDE, "esp32 by Espressif Systems" core 3.x)
 * Pins as in the ESP32 wiring map (20 Nov 2026):
 *   base     PWM 25, IN1 26, IN2 27, sensor OUT 36
 *   shoulder PWM 33, IN1 32, IN2 13, sensor OUT 39
 *   elbow    PWM 18, IN1 19, IN2 23, sensor OUT 34
 *   STBY (both drivers) 4
 *
 * Serial Monitor 115200 baud, line ending "New Line". Type + Enter:
 *   c        calibrate direction (short forward move, required before g)
 *   g90      go to 90 deg (any number 0..360), closed loop
 *   d / a    nudge forward / backward
 *   s        stop now
 *   l        live readout on / off (10 lines/s)
 *   z        reset the total-rotation counter
 *   + / -    max speed up / down
 *   1 2 3    select base / shoulder / elbow
 *   h        help
 *
 * The sensor reads whatever the magnet sits on (motor shaft on the bench,
 * or the joint output once assembled).
 */

struct Joint {
  const char *name;
  int pwm, in1, in2, ang;
};
Joint J[3] = {
  {"base",     25, 26, 27, 36},
  {"shoulder", 33, 32, 13, 39},
  {"elbow",    18, 19, 23, 34},
};
const int STBY = 4;

const float    VCC_MV   = 3300.0f;   // ESP32 3V3 pin, measured
const uint32_t PWM_FREQ = 20000;
const uint8_t  PWM_BITS = 10;
const int      PWM_MAX  = 1023;

// ---- closed-loop settings (tune here) ----
const float    KP        = 1.5f;     // % motor power per degree of error
const int      MIN_PCT   = 25;       // below this the motor does not start
const float    DEADBAND  = 1.5f;     // "arrived" when within +-1.5 deg
const uint32_t TIMEOUT_MS = 6000;    // give up after 6 s
const uint32_t STALL_MS  = 600;      // stop if no movement for 0.6 s

// ---- state ----
int      sel = 0;
int      maxPct = 50;
uint32_t nudgeMs = 100;
int      dirSign[3] = {0, 0, 0};     // +1: forward raises the angle, -1: lowers, 0: unknown

enum Mode { IDLE, NUDGE, GOTO };
Mode     mode = IDLE;
uint32_t stopAt = 0;
float    target = 0, startErr = 0;
uint32_t gotoStart = 0, progT = 0;
float    progAng = 0;
int      outPct = 0;

float    ang = 0, prevAng = 0, total = 0, speedDps = 0;
uint32_t lastSample = 0, lastLive = 0;
bool     live = false;

String   numBuf;
bool     readingNum = false;

// ---------- helpers ----------
float wrap360(float a) { while (a < 0) a += 360; while (a >= 360) a -= 360; return a; }
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

float readAngle() {
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(J[sel].ang);
  return wrap360((mv / 16.0f) * 360.0f / VCC_MV);
}

void setOut(int pct) {                       // signed %, 0 = brake
  const Joint &j = J[sel];
  ledcWrite(j.pwm, 0);
  if (pct == 0) {
    digitalWrite(j.in1, HIGH); digitalWrite(j.in2, HIGH);   // short brake
  } else {
    digitalWrite(j.in1, pct > 0 ? HIGH : LOW);
    digitalWrite(j.in2, pct > 0 ? LOW : HIGH);
    ledcWrite(j.pwm, (uint32_t)abs(pct) * PWM_MAX / 100);
  }
  outPct = pct;
}

void resetTracking() {
  ang = prevAng = readAngle();
  total = 0; speedDps = 0;
  lastSample = millis();
}

void sampleAngle() {                         // every 20 ms: unwrap -> total rotation
  uint32_t now = millis();
  if (now - lastSample < 20) return;
  float dt = (now - lastSample) / 1000.0f;
  lastSample = now;
  float a = readAngle();
  float d = wrap180(a - prevAng);
  total += d;
  speedDps = 0.8f * speedDps + 0.2f * (d / dt);
  prevAng = a;
  ang = a;
}

void printState(const char *tag) {
  Serial.printf("%-8s angle %6.1f deg | total %+8.1f deg (%+.2f turns) | speed %+6.1f deg/s | out %+4d %%\n",
                tag, ang, total, total / 360.0f, speedDps, outPct);
}

void stopAll(const char *why) {
  setOut(0);
  mode = IDLE;
  if (why) { Serial.printf("stop: %s\n", why); printState(J[sel].name); }
}

// ---------- commands ----------
void calibrate() {
  stopAll(nullptr);
  delay(100);
  float a0 = readAngle();
  setOut(maxPct);
  delay(300);
  setOut(0);
  delay(150);
  float a1 = readAngle();
  float d = wrap180(a1 - a0);
  total += d; prevAng = ang = a1;
  if (fabs(d) < 2.0f) {
    dirSign[sel] = 0;
    Serial.printf("calibrate: angle changed only %.1f deg. Check 12 V, motor wires, magnet, or raise speed (+).\n", d);
  } else {
    dirSign[sel] = d > 0 ? 1 : -1;
    Serial.printf("calibrate %s: forward moved %+.1f deg in 0.3 s -> forward %s the angle\n",
                  J[sel].name, d, d > 0 ? "RAISES" : "LOWERS");
  }
}

void startGoto(float t) {
  if (dirSign[sel] == 0) { Serial.println("run c (calibrate) first"); return; }
  target = wrap360(t);
  startErr = fabs(wrap180(target - ang));
  mode = GOTO;
  gotoStart = progT = millis();
  progAng = total;
  Serial.printf("go to %.1f deg (now %.1f, error %.1f)\n", target, ang, wrap180(target - ang));
}

void nudge(int dir) {
  uint32_t now = millis();
  if (mode != NUDGE || (outPct > 0) != (dir > 0)) {
    setOut(dir * maxPct);
    mode = NUDGE;
    stopAt = now + nudgeMs;
  } else {
    stopAt += nudgeMs;
    if ((int32_t)(stopAt - (now + 600)) > 0) stopAt = now + 600;
  }
}

void printHelp() {
  Serial.println();
  Serial.println("=== Joint test: motor + AS5600 ===");
  Serial.println("c calibrate | g<deg> go to angle (e.g. g90) | d/a nudge | s stop");
  Serial.println("l live on/off | z reset total | +/- max speed | 1 2 3 joint | h help");
  Serial.printf("Joint: %s | max speed %d %% | direction %s\n", J[sel].name, maxPct,
                dirSign[sel] == 0 ? "not calibrated" : (dirSign[sel] > 0 ? "forward raises angle" : "forward lowers angle"));
  printState(J[sel].name);
}

void handleKey(char c) {
  if (readingNum) {
    if (isdigit(c) || c == '.' || c == '-') { numBuf += c; return; }
    readingNum = false;
    if (c == '\n' || c == '\r') {
      if (numBuf.length()) startGoto(numBuf.toFloat());
      else Serial.println("type g followed by an angle, e.g. g90");
      return;
    }
  }
  switch (c) {
    case 'g': case 'G': readingNum = true; numBuf = ""; break;
    case 'c': case 'C': calibrate(); break;
    case 'd': case 'D': nudge(+1); break;
    case 'a': case 'A': nudge(-1); break;
    case 's': case 'S': case ' ': stopAll("key"); break;
    case 'l': case 'L': live = !live; Serial.println(live ? "live on" : "live off"); break;
    case 'z': case 'Z': total = 0; Serial.println("total rotation reset to 0"); break;
    case '+': case '=': maxPct = min(maxPct + 10, 100); Serial.printf("max speed %d %%\n", maxPct); break;
    case '-': case '_': maxPct = max(maxPct - 10, MIN_PCT); Serial.printf("max speed %d %%\n", maxPct); break;
    case '1': case '2': case '3':
      stopAll(nullptr); sel = c - '1'; resetTracking(); printHelp(); break;
    case 'h': case 'H': case '?': printHelp(); break;
    case '\r': case '\n': break;
    default: Serial.printf("key '%c' not used, press h for help\n", c); break;
  }
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  for (int i = 0; i < 3; i++) {
    pinMode(J[i].in1, OUTPUT);
    pinMode(J[i].in2, OUTPUT);
    ledcAttach(J[i].pwm, PWM_FREQ, PWM_BITS);
    ledcWrite(J[i].pwm, 0);
    digitalWrite(J[i].in1, HIGH); digitalWrite(J[i].in2, HIGH);
  }
  delay(500);
  digitalWrite(STBY, HIGH);
  resetTracking();
  printHelp();
}

void loop() {
  while (Serial.available()) handleKey((char)Serial.read());
  sampleAngle();
  uint32_t now = millis();

  if (mode == NUDGE && (int32_t)(now - stopAt) >= 0) {
    setOut(0);
    mode = IDLE;
    delay(80);
    sampleAngle();
    printState(J[sel].name);
  }

  if (mode == GOTO) {
    float err = wrap180(target - ang);
    if (fabs(err) <= DEADBAND) {
      stopAll("arrived");
    } else if (now - gotoStart > TIMEOUT_MS) {
      stopAll("timeout (6 s)");
    } else if (fabs(err) > startErr + 15.0f) {
      dirSign[sel] = 0;
      stopAll("moving AWAY from the target. Run c again");
    } else {
      int pct = (int)(KP * fabs(err));
      pct = constrain(pct, MIN_PCT, maxPct);
      setOut((err > 0 ? 1 : -1) * dirSign[sel] * pct);
      if (fabs(total - progAng) > 0.5f) { progAng = total; progT = now; }
      else if (now - progT > STALL_MS) stopAll("no movement for 0.6 s (12 V off? stalled? raise MIN_PCT?)");
    }
  }

  if ((live || mode == GOTO) && now - lastLive >= 100) {
    lastLive = now;
    printState(mode == GOTO ? "moving" : J[sel].name);
  }
}
