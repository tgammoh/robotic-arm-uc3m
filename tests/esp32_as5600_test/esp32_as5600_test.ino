// AS5600 base sensor, analog OUT on GPIO 36 (SVP). Board: ESP32 Dev Module, 115200 baud.
// Keeps wireless upload (the 3 lines marked WIFI, plus arm_wifi.h and secrets.h in this folder).
#include "arm_wifi.h"     // WIFI

const int SENSOR_PIN = 36;
const int STBY_PIN   = 4;   // both TB6612 STBY: LOW = motors off

void setup() {
  pinMode(STBY_PIN, OUTPUT);
  digitalWrite(STBY_PIN, LOW);
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);   // input range up to about 3.1 V
  delay(300);
  armWifiBegin();         // WIFI
  Serial.println("mV,angle_deg");
}

void loop() {
  armWifiHandle();        // WIFI (keep loop() fast, no long delay())

  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();

  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(SENSOR_PIN);
  float mv  = sum / 16.0;
  float deg = 360.0 * mv / 3300.0;   // rough angle, calibrated later

  Serial.print(mv, 0);
  Serial.print(",");
  Serial.println(deg, 1);
}
