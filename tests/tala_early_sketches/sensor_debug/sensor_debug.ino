/*
 * sensor_debug.ino - automatic AS5600 diagnostic report
 *
 * Board: ESP32 38-pin (Arduino IDE, "esp32 by Espressif Systems" core 3.x)
 *
 * Wiring for the full report (one sensor):
 *   AS5600 VCC -> ESP32 3V3     AS5600 GND -> ESP32 GND
 *   AS5600 OUT -> GPIO 36 (VP / SVP)
 *   AS5600 DIR -> AS5600 VCC
 *   AS5600 SDA -> GPIO 21       AS5600 SCL -> GPIO 22   (for the chip check)
 * Motors stay off (STBY held LOW).
 *
 * How to use:
 *   1. Upload, open the Serial Monitor at 115200, press EN on the board.
 *   2. When it says TURN THE MAGNET, turn the magnet slowly by hand
 *      (at least one full turn) for 10 seconds.
 *   3. Copy everything from "===== SENSOR DEBUG REPORT" to "===== END" and send it.
 *   Type r + Enter to run it again.
 */

#include <Wire.h>

const int   PINS[3]  = {36, 39, 34};
const char *NAMES[3] = {"base GPIO36 (VP)", "shoulder GPIO39 (VN)", "elbow GPIO34"};
const int   SDA_PIN = 21, SCL_PIN = 22, STBY = 4;
const uint8_t AS = 0x36;

// Defined before any function: the Arduino IDE puts its automatic
// function declarations above the first function.
struct Stats { float avg, sd, mn, mx; };

// ---------- helpers ----------
bool rd(uint8_t reg, uint8_t *b, int n) {
  Wire.beginTransmission(AS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
int rd12(uint8_t reg) {                       // 12-bit register pair, -1 on error
  uint8_t b[2];
  if (!rd(reg, b, 2)) return -1;
  return ((b[0] & 0x0F) << 8) | b[1];
}
float mvToDeg(float mv) { return mv * 360.0f / 3300.0f; }

Stats sampleMv(int pin, int n) {
  float s = 0, s2 = 0, mn = 1e9, mx = -1e9;
  for (int i = 0; i < n; i++) {
    float v = analogReadMilliVolts(pin);
    s += v; s2 += v * v; mn = min(mn, v); mx = max(mx, v);
    delayMicroseconds(500);
  }
  float a = s / n;
  return {a, sqrtf(max(0.0f, s2 / n - a * a)), mn, mx};
}

// ---------- report ----------
void runReport() {
  int problems = 0;
  Serial.println();
  Serial.println("===== SENSOR DEBUG REPORT =====");
  Serial.printf("chip %s rev %d, sketch built %s %s\n", ESP.getChipModel(), ESP.getChipRevision(), __DATE__, __TIME__);

  // 1. analog pins, magnet still
  Serial.println("-- 1. analog pins (200 samples each, magnet still)");
  Stats base{};
  for (int p = 0; p < 3; p++) {
    Stats st = sampleMv(PINS[p], 200);
    if (p == 0) base = st;
    const char *look = st.sd > 40 ? "NOISY: floating or PWM"
                     : st.avg > 3080 ? "at the TOP (>= ~3.1 V)"
                     : st.avg < 60  ? "at the BOTTOM (~0 V)"
                     : "steady mid value";
    Serial.printf("%-22s avg %4.0f mV  sd %5.1f  min %4.0f  max %4.0f  -> %6.1f deg  [%s]\n",
                  NAMES[p], st.avg, st.sd, st.mn, st.mx, mvToDeg(st.avg), look);
  }

  // 2. I2C
  Serial.println("-- 2. I2C bus (SDA 21, SCL 22)");
  int found = 0; bool asFound = false;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("device at 0x%02X%s\n", a, a == AS ? " (AS5600)" : "");
      found++; if (a == AS) asFound = true;
    }
  }
  if (!found) Serial.println("no I2C device found");

  int  rawStart = -1;
  bool md = false, ml = false, mh = false;
  int  outs = -1, agc = -1;
  if (asFound) {
    uint8_t st = 0, zmco = 0, c[2] = {0, 0}, g = 0;
    rd(0x0B, &st, 1); rd(0x00, &zmco, 1); rd(0x07, c, 2); rd(0x1A, &g, 1);
    md = st & 0x20; ml = st & 0x10; mh = st & 0x08; agc = g;
    int zpos = rd12(0x01), mpos = rd12(0x03), mang = rd12(0x05);
    int raw = rd12(0x0C), ang = rd12(0x0E), mag = rd12(0x1B);
    rawStart = raw;
    outs = (c[1] >> 4) & 3;
    int pm = c[1] & 3, pwmf = (c[1] >> 6) & 3, sf = c[0] & 3;
    const char *outsTxt[4] = {"analog 0-100% (default)", "analog 10-90%", "PWM", "reserved"};
    Serial.printf("STATUS 0x%02X: magnet %s%s%s\n", st, md ? "DETECTED" : "NOT detected",
                  ml ? ", TOO WEAK" : "", mh ? ", TOO STRONG" : "");
    Serial.printf("AGC %d | MAGNITUDE %d | RAW ANGLE %.1f deg | ANGLE %.1f deg\n",
                  agc, mag, raw * 360.0f / 4096, ang * 360.0f / 4096);
    Serial.printf("CONF: OUTS=%d %s | PM=%d | PWMF=%d | SF=%d | ZMCO(burns)=%d\n",
                  outs, outsTxt[outs], pm, pwmf, sf, zmco & 3);
    Serial.printf("ZPOS %d | MPOS %d | MANG %d %s\n", zpos, mpos, mang,
                  (zpos || mpos || mang) ? "(custom range programmed!)" : "(full 360, default)");
  } else {
    Serial.println("AS5600 not answering on I2C (fine if SDA/SCL are not wired)");
  }

  // 3. live test
  Serial.println("-- 3. TURN THE MAGNET slowly now (10 s, at least one full turn)");
  for (int i = 3; i > 0; i--) { Serial.printf("   starting in %d...\n", i); delay(1000); }
  float omn = 1e9, omx = -1e9; float rawMoved = 0; int lastRaw = rawStart;
  int jumps = 0; float lastMv = -1;
  uint32_t t0 = millis(), nextLine = t0;
  while (millis() - t0 < 10000) {
    float mv = 0; for (int k = 0; k < 4; k++) mv += analogReadMilliVolts(PINS[0]); mv /= 4;
    omn = min(omn, mv); omx = max(omx, mv);
    if (lastMv >= 0 && fabs(mv - lastMv) > 1500) jumps++;
    lastMv = mv;
    int r = -1;
    if (asFound) {
      r = rd12(0x0C);
      if (r >= 0 && lastRaw >= 0) {
        int d = r - lastRaw; if (d > 2048) d -= 4096; if (d < -2048) d += 4096;
        rawMoved += fabs(d * 360.0f / 4096);
      }
      if (r >= 0) lastRaw = r;
    }
    if (millis() >= nextLine) {
      nextLine += 1000;
      if (asFound) {
        uint8_t st = 0; rd(0x0B, &st, 1);
        Serial.printf("   t=%2lus  OUT %4.0f mV (%5.1f deg) | I2C raw %5.1f deg | MD=%d\n",
                      (unsigned long)((millis() - t0) / 1000), mv, mvToDeg(mv), r * 360.0f / 4096, (st >> 5) & 1);
      } else {
        Serial.printf("   t=%2lus  OUT %4.0f mV (%5.1f deg)\n",
                      (unsigned long)((millis() - t0) / 1000), mv, mvToDeg(mv));
      }
    }
    delay(20);
  }
  Serial.printf("OUT range during turn: %.0f .. %.0f mV (span %.0f mV), wrap jumps %d\n", omn, omx, omx - omn, jumps);
  if (asFound) Serial.printf("I2C raw angle travelled %.0f deg in total\n", rawMoved);

  // 4. verdict
  Serial.println("-- 4. verdict");
  float span = omx - omn;
  if (base.sd > 40) { Serial.println("* OUT is NOISY at rest: GPIO36 wire not connected (floating) or OUT is in PWM mode"); problems++; }
  if (asFound) {
    if (!md)     { Serial.println("* chip works but sees NO MAGNET: check position (centred, 1-3 mm, chip side) and that it is DIAMETRIC"); problems++; }
    else if (ml) { Serial.println("* magnet TOO WEAK / too far: bring it closer (target ~1.8 mm)"); problems++; }
    else if (mh) { Serial.println("* magnet TOO STRONG / too close: move it away a little"); problems++; }
    if (outs != 0 && outs >= 0) { Serial.println("* output mode is not analog 0-100%: needs re-config (ask Claude)"); problems++; }
    if (rawMoved < 30)          { Serial.println("* I2C angle barely moved: magnet not turning over the chip, off-centre, or not diametric"); problems++; }
    if (rawMoved >= 30 && span < 300) { Serial.println("* chip sees the magnet turning but OUT does not follow: check OUT solder joint, OUT wire to GPIO36, DIR tied to VCC"); problems++; }
  } else {
    if (span < 300) { Serial.println("* OUT hardly changed while turning: magnet not seen (or not turned). Wire SDA->21, SCL->22 and run again for a chip check"); problems++; }
  }
  if (span >= 2500 && base.sd <= 40) Serial.println("* OUT swept the full range while turning: analog output WORKS");
  if (!problems) Serial.println("* no problem found");
  Serial.println("===== END (copy from SENSOR DEBUG REPORT to here) =====");
  Serial.println("type r + Enter to run again");
}

void setup() {
  Serial.begin(115200);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);   // motors off
  analogSetAttenuation(ADC_11db);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(1500);
  runReport();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') runReport();
  }
}
