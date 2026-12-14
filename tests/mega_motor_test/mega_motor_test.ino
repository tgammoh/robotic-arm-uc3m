// Base joint bench test: Mega + TB6612-style driver ch A + AS5600 analog OUT on A0.
// Serial 115200. Commands: '+' forward pulse, '-' reverse pulse, '0' stop.
// Each pulse: PWM_LEVEL for PULSE_MS, then motor off. Logs every 20 ms.
const uint8_t PWMA = 2, AIN1 = 22, AIN2 = 23, STBY = 30, SENSE = A0;
const uint8_t PWM_LEVEL = 80;
const unsigned long PULSE_MS = 400, LOG_MS = 1200, STEP_MS = 20;
const float VDD_SENSOR = 3.3;
const uint8_t CYCLES = 0;
const unsigned long REST_MS = 2500;
bool abortRun = false;

long readVccmV() {
  ADMUX = _BV(REFS0) | _BV(MUX4) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  ADCSRB &= ~_BV(MUX5);
  delay(3);
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC));
  long v = ADC;
  return 1125300L / v;
}

float readAngle(long vcc) {
  long s = 0;
  for (uint8_t i = 0; i < 8; i++) s += analogRead(SENSE);
  float raw = s / 8.0;
  float mv = raw * vcc / 1023.0;
  return 360.0 * (mv / 1000.0) / VDD_SENSOR;
}

void motorStop() {
  analogWrite(PWMA, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(STBY, LOW);
}

void pulse(int dir) {
  long vcc = readVccmV();
  float a0 = readAngle(vcc);
  Serial.print(F("# start dir=")); Serial.print(dir);
  Serial.print(F(" angle0=")); Serial.println(a0, 1);
  digitalWrite(STBY, HIGH);
  digitalWrite(AIN1, dir > 0 ? HIGH : LOW);
  digitalWrite(AIN2, dir > 0 ? LOW : HIGH);
  analogWrite(PWMA, PWM_LEVEL);
  unsigned long t0 = millis();
  bool off = false;
  while (millis() - t0 < LOG_MS) {
    if (!off && millis() - t0 >= PULSE_MS) { motorStop(); off = true; }
    if (Serial.available() && Serial.read() == '0') { motorStop(); off = true; abortRun = true; }
    Serial.print(millis() - t0); Serial.print(',');
    Serial.print(off ? 0 : dir); Serial.print(',');
    Serial.println(readAngle(vcc), 1);
    delay(STEP_MS);
  }
  motorStop();
  Serial.print(F("# end angle=")); Serial.println(readAngle(vcc), 1);
}

void setup() {
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(STBY, OUTPUT);
  motorStop();
  Serial.begin(115200);
  Serial.println(F("# ready: + forward, - reverse, 0 stop"));
  Serial.println(F("# loop test in 3 s: forward pulse, rest, reverse pulse, rest (30 cycles)"));
  delay(3000);
  for (uint8_t i = 0; i < CYCLES && !abortRun; i++) {
    pulse(+1);
    for (unsigned long t = 0; t < REST_MS && !abortRun; t += 50) { if (Serial.available() && Serial.read() == '0') abortRun = true; delay(50); }
    if (abortRun) break;
    pulse(-1);
    for (unsigned long t = 0; t < REST_MS && !abortRun; t += 50) { if (Serial.available() && Serial.read() == '0') abortRun = true; delay(50); }
  }
  motorStop();
  Serial.println(F("# done"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '+') pulse(+1);
    else if (c == '-') pulse(-1);
    else if (c == '0') motorStop();
  }
}
