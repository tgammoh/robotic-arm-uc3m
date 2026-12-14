// arm_wifi.h - WiFi + wireless (OTA) upload for the robotic arm.
// Use in ANY sketch: copy arm_wifi.h and secrets.h into the sketch folder, then
//   #include "arm_wifi.h"     at the top
//   armWifiBegin();           in setup()
//   armWifiHandle();          in loop()   (keep loop() fast: no long delay())
// Tries the network in secrets.h for 15 s; if not found, makes its own network named OTA_HOSTNAME.
#pragma once
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include "secrets.h"

#ifndef ARM_STBY_PIN
#define ARM_STBY_PIN 4   // TB6612 STBY: forced LOW (motors off) during a wireless upload
#endif

inline IPAddress armWifiIP() {
  return (WiFi.getMode() == WIFI_AP) ? WiFi.softAPIP() : WiFi.localIP();
}

inline void armWifiBegin() {
  bool joined = false;
  if (String(WIFI_SSID) != "your-network-name") {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(OTA_HOSTNAME);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("Connecting to %s", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
      delay(500);
      Serial.print('.');
    }
    joined = (WiFi.status() == WL_CONNECTED);
  }
  if (joined) {
    WiFi.setAutoReconnect(true);
    Serial.printf("\nJoined %s. IP %s, signal %d dBm\n", WIFI_SSID, armWifiIP().toString().c_str(), WiFi.RSSI());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(OTA_HOSTNAME, AP_PASS);
    Serial.printf("\nOwn WiFi network '%s' started (password = AP_PASS). ESP32 IP %s\n",
                  OTA_HOSTNAME, armWifiIP().toString().c_str());
  }
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    pinMode(ARM_STBY_PIN, OUTPUT);
    digitalWrite(ARM_STBY_PIN, LOW);
    Serial.println("OTA upload starting, motors off");
  });
  ArduinoOTA.onEnd([]() { Serial.println("OTA upload done, rebooting"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", e); });
  ArduinoOTA.begin();
  Serial.printf("OTA ready: in Arduino IDE choose the network port '%s at %s'\n",
                OTA_HOSTNAME, armWifiIP().toString().c_str());
}

inline void armWifiHandle() {
  ArduinoOTA.handle();
}
