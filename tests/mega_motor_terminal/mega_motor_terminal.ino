// Base joint terminal firmware: Mega + driver 1 ch A + AS5600 analog OUT on A0.
// Serial 115200. Commands: '+' forward pulse, '-' reverse pulse, '0' stop, 'u'/'d' PWM up/down.
// A pulse lasts PULSE_MS and then the motor stops by itself. Prints "A,angle,mV,dir,pwm" at 10 Hz.
const uint8_t PWMA = 2, AIN1 = 22, AIN2 = 23, STBY = 30, SENSE = A0;
const float VDD_SENSOR = 3.3;
const unsigned long PULSE_MS = 400, PRINT_MS = 100;
uint8_t pwmLevel = 80;
int8_t dir = 0;
unsigned long offAt = 0, lastPrint = 0;

long readVccmV() {
  ADMUX = _BV(REFS0) | _BV(MUX4) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  ADCSRB &= ~_BV(MUX5);
  delay(3);
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC));
  return 1125300L / ADC;
}

void motorStop() {
  analogWrite(PWMA, 0);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(STBY, LOW);
  dir = 0;
}

void motorRun(int8_t d) {
  digitalWrite(STBY, HIGH);
  digitalWrite(AIN1, d > 0 ? HIGH : LOW);
  digitalWrite(AIN2, d > 0 ? LOW : HIGH);
  analogWrite(PWMA, pwmLevel);
  dir = d;
  offAt = millis() + PULSE_MS;
}

void setup() {
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(STBY, OUTPUT);
  motorStop();
  Serial.begin(115200);
  Serial.println(F("# ready"));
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
    long vcc = readVccmV();
    long s = 0;
    for (uint8_t i = 0; i < 8; i++) s += analogRead(SENSE);
    float mv = (s / 8.0) * vcc / 1023.0;
    Serial.print(F("A,"));
    Serial.print(360.0 * (mv / 1000.0) / VDD_SENSOR, 1); Serial.print(',');
    Serial.print(mv, 0); Serial.print(',');
    Serial.print(dir); Serial.print(',');
    Serial.println(pwmLevel);
  }
}
