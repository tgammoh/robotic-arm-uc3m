// AS5600 analog OUT on A0, sensor powered from Mega 3.3V pin.
// The ADC reference is the Mega's real Vcc, measured with the internal 1.1 V bandgap.
const int SENSOR_PIN = A0;
const float VDD_SENSOR = 3.3;   // sensor supply (V), output is ratiometric to it

long readVccmV() {
  ADMUX = _BV(REFS0) | _BV(MUX4) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  ADCSRB &= ~_BV(MUX5);
  delay(5);
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    ADCSRA |= _BV(ADSC);
    while (bit_is_set(ADCSRA, ADSC));
    sum += ADC;
  }
  float adc = sum / 8.0;
  return (long)(1125300.0 / adc);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("vcc_mV,raw,mV,angle_deg");
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last < 100) return;
  last = millis();
  long vcc = readVccmV();
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(SENSOR_PIN);
  float raw = sum / 16.0;
  float mv  = raw * vcc / 1023.0;
  float deg = 360.0 * (mv / 1000.0) / VDD_SENSOR;
  Serial.print(vcc); Serial.print(",");
  Serial.print(raw, 1); Serial.print(",");
  Serial.print(mv, 0);  Serial.print(",");
  Serial.println(deg, 1);
}
