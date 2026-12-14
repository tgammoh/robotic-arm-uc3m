// 3x AS5600 analog OUT check. J1 base SVP (36), J2 shoulder SVN (39), J3 elbow P34 (34).
// Board: ESP32 Dev Module, 115200 baud. All driver inputs held LOW, STBY LOW (motors off).
#include "arm_wifi.h"     // WIFI

const int SENS[3] = {36, 39, 34};
const char* NAME[3] = {"J1", "J2", "J3"};
const int DRV_PINS[] = {4, 25, 26, 27, 33, 32, 13, 18, 19, 23};  // STBY + all driver inputs

void setup() {
  for (int p : DRV_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  analogSetAttenuation(ADC_11db);
  delay(300);
  armWifiBegin();         // WIFI
  Serial.println("J1_mV,J1_deg,J2_mV,J2_deg,J3_mV,J3_deg,flags");
}

void loop() {
  armWifiHandle();        // WIFI

  static uint32_t last = 0;
  if (millis() - last < 200) return;
  last = millis();

  String flags = "";
  for (int s = 0; s < 3; s++) {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(SENS[s]);
    float mv = sum / 16.0;
    float deg = 360.0 * mv / 3300.0;
    Serial.print(mv, 0); Serial.print(","); Serial.print(deg, 1); Serial.print(",");
    if (mv < 60)        flags += String(NAME[s]) + ":LOW ";
    else if (mv > 3100) flags += String(NAME[s]) + ":HIGH ";
  }
  Serial.println(flags.length() ? flags : "ok");
}
