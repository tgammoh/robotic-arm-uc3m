/*
 * sensor_test.ino - read the three AS5600 angle sensors and check the magnets
 *
 * Board: ESP32 38-pin (Arduino IDE, "esp32 by Espressif Systems" core 3.x)
 * Sensors: AS5600 boards in analog mode (DIR tied to VCC, OUT to an ADC1 pin)
 *   base     OUT -> GPIO 36 (VP)
 *   shoulder OUT -> GPIO 39 (VN)
 *   elbow    OUT -> GPIO 34
 * Optional magnet check (one sensor at a time): SDA -> GPIO 21, SCL -> GPIO 22
 *
 * Serial Monitor at 115200 baud. Type a key + Enter:
 *   p   pause / resume the live readout
 *   z   set the current angles as zero (display only)
 *   r   remove the zero offsets
 *   i   magnet check over I2C (needs SDA/SCL wired)
 *   h   help
 *
 * A pin with no sensor connected reads random values: ignore that column.
 */

#include <Wire.h>

struct Sensor {
  const char *name;
  int pin;
};
Sensor sensors[3] = {
  {"base",     36},
  {"shoulder", 39},
  {"elbow",    34},
};

const float    VCC_MV   = 3300.0f;  // measure the ESP32 3V3 pin and put it here
const int      SDA_PIN  = 21, SCL_PIN = 22;
const uint8_t  AS5600   = 0x36;     // fixed I2C address of the AS5600
const uint32_t PRINT_MS = 250;      // 4 lines per second
const int      HIST     = 8;        // noise measured over the last 2 s

float    hist[3][HIST];
int      histCount = 0, histPos = 0;
float    zeroDeg[3] = {0, 0, 0};
bool     paused = false;
uint32_t lastPrint = 0;

// ---------- analog angle ----------
float readMv(int pin) {                        // average of 16 reads
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(pin);
  return sum / 16.0f;
}

float mvToDeg(float mv) { return mv * 360.0f / VCC_MV; }

float wrap360(float a) {
  while (a < 0) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

// ---------- I2C magnet check ----------
bool readRegs(uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(AS5600);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void magnetCheck() {
  uint8_t st = 0, agc = 0, raw[2] = {0, 0}, mag[2] = {0, 0};
  if (!readRegs(0x0B, &st, 1)) {
    Serial.println("I2C: no AS5600 answers on SDA 21 / SCL 22. Wire SDA and SCL of ONE sensor to check its magnet.");
    return;
  }
  readRegs(0x1A, &agc, 1);
  readRegs(0x0C, raw, 2);
  readRegs(0x1B, mag, 2);
  bool md = st & 0x20, ml = st & 0x10, mh = st & 0x08;
  uint16_t rawAngle  = ((raw[0] & 0x0F) << 8) | raw[1];
  uint16_t magnitude = ((mag[0] & 0x0F) << 8) | mag[1];

  Serial.printf("I2C: magnet %s | AGC %u | magnitude %u | raw angle %.1f deg\n",
                md ? "detected" : "NOT detected", agc, magnitude, rawAngle * 360.0f / 4096.0f);
  if (!md)      Serial.println("  -> no magnet seen: check it is there, centred over the chip, diametric type");
  else if (ml)  Serial.println("  -> magnet TOO WEAK / too far: bring it closer to the chip");
  else if (mh)  Serial.println("  -> magnet TOO STRONG / too close: move it further away");
  else          Serial.println("  -> magnet distance OK");
}

// ---------- user interface ----------
void printHelp() {
  Serial.println();
  Serial.println("=== AS5600 sensor test ===");
  Serial.println("p pause/resume | z zero here | r clear zero | i magnet check (I2C) | h help");
  Serial.printf("Angle = OUT voltage / %.0f mV x 360. Noise = half the spread over 2 s.\n", VCC_MV);
  Serial.println("Unconnected pins show random numbers.");
}

void handleKey(char c) {
  switch (c) {
    case 'p': case 'P':
      paused = !paused;
      Serial.println(paused ? "paused (p to resume)" : "running");
      break;
    case 'z': case 'Z':
      for (int s = 0; s < 3; s++) zeroDeg[s] = mvToDeg(readMv(sensors[s].pin));
      Serial.println("zero set at the current position");
      break;
    case 'r': case 'R':
      for (int s = 0; s < 3; s++) zeroDeg[s] = 0;
      Serial.println("zero cleared");
      break;
    case 'i': case 'I': magnetCheck(); break;
    case 'h': case 'H': case '?': printHelp(); break;
    case '\r': case '\n': break;
    default:
      Serial.printf("key '%c' not used, press h for help\n", c);
      break;
  }
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);              // 0 .. ~3.1 V range
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(300);
  printHelp();
}

void loop() {
  while (Serial.available()) handleKey((char)Serial.read());
  if (paused || millis() - lastPrint < PRINT_MS) return;
  lastPrint = millis();

  float mv[3], deg[3];
  for (int s = 0; s < 3; s++) {
    mv[s]  = readMv(sensors[s].pin);
    deg[s] = mvToDeg(mv[s]);
    hist[s][histPos] = deg[s];
  }
  histPos = (histPos + 1) % HIST;
  if (histCount < HIST) histCount++;

  for (int s = 0; s < 3; s++) {
    float lo = 1e9, hi = -1e9;
    for (int k = 0; k < histCount; k++) { lo = min(lo, hist[s][k]); hi = max(hi, hist[s][k]); }
    Serial.printf("%-8s %4.0f mV %6.1f deg +-%4.1f", sensors[s].name, mv[s],
                  wrap360(deg[s] - zeroDeg[s]), (hi - lo) / 2.0f);
    Serial.print(s < 2 ? "  |  " : "\n");
  }
}
