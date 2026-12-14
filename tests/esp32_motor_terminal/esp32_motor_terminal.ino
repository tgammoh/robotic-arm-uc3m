// Base joint terminal firmware, ESP32 version of mega_motor_terminal.
// ESP32 + driver 1 ch A + AS5600 analog OUT on GPIO 36 (SVP, ADC1).
// Serial 115200. Commands: '+' forward pulse, '-' reverse pulse, '0' stop, 'u'/'d' PWM up/down.
// A pulse lasts PULSE_MS and then the motor stops by itself. Prints "A,angle,mV,dir,pwm" at 10 Hz,
// the same line format as the Mega, so motor_terminal.py works unchanged.
// Needs esp32 Arduino core 3.x (ledcAttach / ledcWrite by pin).
const uint8_t PWMA = 25, AIN1 = 26, AIN2 = 27, STBY = 4, SENSE = 36;
const float VDD_SENSOR_MV = 3300.0;           // sensor supply, OUT is ratiometric to it
const uint32_t PWM_FREQ = 20000;              // 20 kHz: no motor whine
const uint8_t PWM_BITS = 8;                   // 0..255, same scale as the Mega's analogWrite
const unsigned long PULSE_MS = 400, PRINT_MS = 100;
uint8_t pwmLevel = 80;
int8_t dir = 0;
unsigned long offAt = 0, lastPrint = 0;

void motorStop() {
  ledcWrite(PWMA, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(STBY, LOW);
  dir = 0;
}

void motorRun(int8_t d) {
  digitalWrite(STBY, HIGH);
  digitalWrite(AIN1, d > 0 ? HIGH : LOW);
  digitalWrite(AIN2, d > 0 ? LOW : HIGH);
  ledcWrite(PWMA, pwmLevel);
  dir = d;
  offAt = millis() + PULSE_MS;
}

void setup() {
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(STBY, OUTPUT);
  ledcAttach(PWMA, PWM_FREQ, PWM_BITS);
  motorStop();
  analogReadResolution(12);
  analogSetPinAttenuation(SENSE, ADC_11db);   // about 0.15 .. 3.1 V usable
  Serial.begin(115200);
  delay(200);
  Serial.println("# ready (ESP32)");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '+') motorRun(+1);
    else if (c == '-') motorRun(-1);
    else if (c == '0') motorStop();
    else if (c == 'u' && pwmLevel < 150) pwmLevel += 10;
    else if (c == 'd' && pwmLevel > 50) pwmLevel -= 10;
  }
  if (dir != 0 && (long)(millis() - offAt) >= 0) motorStop();
  if (millis() - lastPrint >= PRINT_MS) {
    lastPrint = millis();
    uint32_t s = 0;
    for (uint8_t i = 0; i < 16; i++) s += analogReadMilliVolts(SENSE);
    float mv = s / 16.0;
    Serial.print("A,");
    Serial.print(360.0 * mv / VDD_SENSOR_MV, 1); Serial.print(',');
    Serial.print(mv, 0); Serial.print(',');
    Serial.print(dir); Serial.print(',');
    Serial.println(pwmLevel);
  }
}
