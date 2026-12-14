/*
 * motor_jog.ino - turn one arm motor a little at a time from the keyboard
 *
 * Board:  ESP32 38-pin (Arduino IDE, "esp32 by Espressif Systems" core 3.x)
 * Driver: TB6612FNG, pins as in the ESP32 wiring map (20 Nov 2026)
 *
 * Open the Serial Monitor at 115200 baud. Type a key and press Enter.
 * You can type several at once: "ddd" + Enter = 3 nudges in a row.
 *
 *   d / a        nudge forward / backward
 *   s or space   stop now (brake)
 *   + / -        speed up / down (10 % steps)
 *   ] / [        longer / shorter nudge (x2 / /2)
 *   1 / 2 / 3    select base / shoulder / elbow
 *   g            read the joint angle (also printed after every nudge)
 *   h            show help
 *
 * Angle readout: AS5600 OUT on GPIO 36 (base), 39 (shoulder), 34 (elbow).
 * With no sensor wired the angle is a random number: ignore it.
 *
 * Safety: the motor only runs for the nudge time after a key, never more
 * than MAX_RUN_MS after the last key, and stops with a brake.
 */

struct Motor {
  const char *name;
  int pwm, in1, in2;
  int angPin;                       // AS5600 OUT of the same joint
};

Motor motors[3] = {
  {"base (driver 1, channel A)",     25, 26, 27, 36},
  {"shoulder (driver 1, channel B)", 33, 32, 13, 39},
  {"elbow (driver 2, channel A)",    18, 19, 23, 34},
};
const float VCC_MV = 3300.0f;       // ESP32 3V3 pin, measured
const int STBY = 4;                 // both drivers, HIGH = enabled

const uint32_t PWM_FREQ = 20000;    // 20 kHz, silent
const uint8_t  PWM_BITS = 10;       // duty 0..1023
const int      PWM_MAX  = 1023;
const uint32_t MAX_RUN_MS = 600;    // hard limit after the last key

int      sel      = 0;              // selected motor (0 = base)
int      speedPct = 40;             // start gentle
uint32_t nudgeMs  = 100;            // how long one key press drives
int      runDir   = 0;              // +1 forward, -1 backward, 0 stopped
uint32_t stopAt   = 0;

// ---------- low level ----------
void brake(const Motor &m) {        // IN1 = IN2 = HIGH -> short brake
  ledcWrite(m.pwm, 0);
  digitalWrite(m.in1, HIGH);
  digitalWrite(m.in2, HIGH);
}

void drive(const Motor &m, int dir, int pct) {
  ledcWrite(m.pwm, 0);              // PWM off while direction changes
  digitalWrite(m.in1, dir > 0 ? HIGH : LOW);
  digitalWrite(m.in2, dir > 0 ? LOW : HIGH);
  ledcWrite(m.pwm, (uint32_t)pct * PWM_MAX / 100);
}

void stopMotor() {
  brake(motors[sel]);
  runDir = 0;
}

void printAngle() {                 // joint angle from its AS5600 (needs the sensor wired)
  uint32_t mv = 0;
  for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(motors[sel].angPin);
  float avg = mv / 16.0f;
  Serial.printf("  angle %6.1f deg  (%4.0f mV on GPIO %d)\n",
                avg * 360.0f / VCC_MV, avg, motors[sel].angPin);
}

// ---------- user interface ----------
void printStatus() {
  Serial.printf("Motor: %s | speed %d %% | nudge %lu ms\n",
                motors[sel].name, speedPct, (unsigned long)nudgeMs);
}

void printHelp() {
  Serial.println();
  Serial.println("=== Motor jog ===");
  Serial.println("d / a      nudge forward / backward");
  Serial.println("s, space   stop (brake)");
  Serial.println("+ / -      speed up / down");
  Serial.println("] / [      longer / shorter nudge");
  Serial.println("1 2 3      base / shoulder / elbow");
  Serial.println("g          read the joint angle (AS5600)");
  Serial.println("h          this help");
  Serial.println("Type keys, then press Enter. \"ddd\" = 3 nudges.");
  printStatus();
}

void nudge(int dir) {
  uint32_t now = millis();
  Serial.printf("%s %s  (speed %d %%, %lu ms)\n", dir > 0 ? "FORWARD" : "BACKWARD",
                motors[sel].name, speedPct, (unsigned long)nudgeMs);
  if (runDir != dir) {              // start (or reverse)
    if (runDir != 0) { stopMotor(); delay(30); }
    drive(motors[sel], dir, speedPct);
    runDir = dir;
    stopAt = now + nudgeMs;
  } else {                          // same direction again: run a bit longer
    stopAt += nudgeMs;
    if ((int32_t)(stopAt - (now + MAX_RUN_MS)) > 0) stopAt = now + MAX_RUN_MS;
  }
}

void handleKey(char c) {
  switch (c) {
    case 'd': case 'D': nudge(+1); break;
    case 'a': case 'A': nudge(-1); break;

    case 's': case 'S': case ' ':
      stopMotor();
      Serial.println("stop");
      break;

    case '+': case '=':
      speedPct = min(speedPct + 10, 100);
      printStatus();
      break;
    case '-': case '_':
      speedPct = max(speedPct - 10, 10);
      printStatus();
      break;

    case ']':
      nudgeMs = min<uint32_t>(nudgeMs * 2, 500);
      printStatus();
      break;
    case '[':
      nudgeMs = max<uint32_t>(nudgeMs / 2, 20);
      printStatus();
      break;

    case '1': case '2': case '3':
      stopMotor();
      sel = c - '1';
      printStatus();
      break;

    case 'g': case 'G':
      printAngle();
      break;

    case 'h': case 'H': case '?':
      printHelp();
      break;

    case '\r': case '\n':           // Enter: ignore
      break;

    default:                        // anything else: say so, helps debugging
      Serial.printf("key '%c' (code %d) not used, press h for help\n", c, (int)c);
      break;
  }
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);   // AS5600 OUT range 0 .. ~3.1 V

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);          // drivers off while setting up

  for (Motor &m : motors) {
    pinMode(m.in1, OUTPUT);
    pinMode(m.in2, OUTPUT);
    ledcAttach(m.pwm, PWM_FREQ, PWM_BITS);
    brake(m);
  }

  delay(500);
  digitalWrite(STBY, HIGH);         // enabled, but PWM = 0 so nothing moves
  printHelp();
}

void loop() {
  while (Serial.available()) handleKey((char)Serial.read());

  if (runDir != 0 && (int32_t)(millis() - stopAt) >= 0) {
    stopMotor();
    delay(80);                      // let the joint settle
    printAngle();
  }
}
