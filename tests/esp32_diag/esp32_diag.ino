// ESP32 diagnostic: blinks the blue LED, keeps the motor driver off, prints the AS5600 on GPIO 36.
// No WiFi, so the first line appears right after boot. Board: ESP32 Dev Module, 115200 baud.
const int LED_PIN    = 2;
const int SENSOR_PIN = 36;   // SVP, AS5600 OUT
const int STBY_PIN = 4, PWMA = 25, AIN1 = 26, AIN2 = 27;

void setup() {
  Serial.begin(115200);
  pinMode(STBY_PIN, OUTPUT); digitalWrite(STBY_PIN, LOW);   // driver in standby
  pinMode(PWMA, OUTPUT);     digitalWrite(PWMA, LOW);
  pinMode(AIN1, OUTPUT);     digitalWrite(AIN1, LOW);
  pinMode(AIN2, OUTPUT);     digitalWrite(AIN2, LOW);
  pinMode(LED_PIN, OUTPUT);
  analogSetAttenuation(ADC_11db);
  Serial.println("DIAG START");
}

void loop() {
  static unsigned long last = 0;
  static bool led = false;
  if (millis() - last >= 500) {
    last = millis();
    led = !led;
    digitalWrite(LED_PIN, led);
    unsigned long raw = 0, mv = 0;
    for (int i = 0; i < 16; i++) {
      raw += analogRead(SENSOR_PIN);
      mv  += analogReadMilliVolts(SENSOR_PIN);
    }
    Serial.printf("t=%lus raw=%lu mV=%lu\n", millis() / 1000, raw / 16, mv / 16);
  }
}
