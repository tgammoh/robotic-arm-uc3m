# Build and flash setup (for Tala, 13 Dec 2026)

Everything below was read from Alberto's laptop on 13 Dec 2026: the setup log, the Arduino tools, the firmware and the chats where it was flashed. Today `esp32_arm_pid.ino` (v4) was compiled again with these exact settings and it compiles fine: 342,151 bytes, 26 % of the app partition.

## ESP32 Arduino core

- Boards Manager: **esp32 by Espressif Systems 4.0.0**. It was installed on 21 Nov 2026 and is the only version that was ever on the laptop, so v4 was built with it.
- Boards Manager URL: `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
- Arduino IDE 2 (its arduino-cli is 1.5.1). Every flash was done with arduino-cli, which is what the IDE runs underneath.
- USB chip: CP2102. Windows needs the Silicon Labs CP210x driver.

## Libraries

| Library | Version | Used by |
| --- | --- | --- |
| Preferences | 4.0.0 (comes with the core) | `esp32_arm_pid`, `esp32_arm_terminal` (calibration and gains in flash) |
| WiFi, ESPmDNS, ArduinoOTA | 4.0.0 (come with the core) | only the test sketches `esp32_3sensor_test` and `esp32_as5600_test`, through `arm_wifi.h` |

Nothing was installed from Library Manager: the library list is empty. **ESP32Servo is not installed and was never used.** Whether ESP32Servo works with core 4.0.0, and which LEDC channels it would take, was never tested: unknown, Alberto to check. Plain LEDC (below) needs no library.

## Board settings used for upload

FQBN `esp32:esp32:esp32` with no extra options, so every menu was at its default. These are the defaults of core 4.0.0, read with `arduino-cli board details`:

| Arduino IDE menu | Setting |
| --- | --- |
| Board | ESP32 Dev Module |
| Upload Speed | 921600 |
| CPU Frequency | 240 MHz (WiFi/BT) |
| Flash Frequency | 80 MHz |
| Flash Mode | QIO |
| Flash Size | 4MB (32Mb) |
| Partition Scheme | Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS) |
| Core Debug Level | None |
| PSRAM | Disabled |
| Arduino Runs On / Events Run On | Core 1 / Core 1 |
| **Erase All Flash Before Sketch Upload** | **Disabled** (this is what was used) |
| Port | COM4 on Alberto's laptop (on yours it can be different) |
| Serial Monitor | 115200 baud |

**Keep "Erase All Flash" disabled and keep the default partition scheme.** The zero, limits, signs and all gains are stored in the ESP32 flash (Preferences namespace `arm`; keys `z1..z3`, `n1..n3`, `x1..x3`, `m1..m3`, `s1..s3`, `kp1..kp3`, `ki1..ki3`, `kd1..kd3`, `us1..us3`, `um1..um3`, `db1..db3`, `ga`, `gb`, `vm`). A normal upload does not touch them.

Before flashing:
1. Connect with the console (or any serial monitor at 115200), send `P` (gains) and `p` (zero and limits), and save the reply. That is your backup, and the numbers the report needs.
2. Close the console, ARM PID and the Serial Monitor. Only one program can use the COM port, and the upload fails if one is open.
3. If the upload hangs at "Connecting....", hold the BOOT button on the ESP32 until it starts.

## LEDC channels and timers

The firmware uses `ledcAttach(pin, 20000, 8)` for the three motor PWMs. In core 4.0.0 (`cores/esp32/esp32-hal-ledc.c`), `ledcAttach` takes the lowest free channel. Channels with the same frequency and resolution share a timer, and a different frequency gets a free timer of its own. The ESP32 has 16 channels in two groups (0 to 7 and 8 to 15), each group with 4 timers.

| Pin | Use | Channel | Group / timer | Signal |
| --- | --- | --- | --- | --- |
| 25 | J1 PWM | 0 | group 0, timer 0 | 20 kHz, 8-bit |
| 33 | J2 PWM | 1 | group 0, timer 0 | 20 kHz, 8-bit |
| 18 | J3 PWM | 2 | group 0, timer 0 | 20 kHz, 8-bit |

Free: channels 3 to 15, timers 1 to 3 in group 0, and all 4 timers in group 1.

For the 50 Hz servos on pins 17 and 16, the cleanest choice is to put them in the other group, so they cannot touch the motor timer. Do this in `setup()`, after the motor loop:

```cpp
ledcAttachChannel(17, 50, 14, 8);   // wrist servo:   channel 8, group 1, its own timer
ledcAttachChannel(16, 50, 14, 9);   // gripper servo: channel 9, group 1, same 50 Hz timer
// pulse in microseconds -> duty: ledcWrite(17, us * 16383UL / 20000);
```

`ledcAttach(17, 50, 14)` after the motor loop would also work: it takes channel 3 and a new timer. Do not do these:
- attach a servo with `ledcAttachChannel` on channel 0, 1 or 2;
- call `ledcChangeFrequency` on pins 25, 33 or 18;
- attach a servo before the motors with an explicit channel that the motors would then share.

## Anything else needed to compile

- `esp32_arm_pid` compiles as it is. It needs no `secrets.h`.
- `secrets.h` was left out of the zip because it holds a real Wi-Fi network name and passwords. Only `esp32_3sensor_test` and `esp32_as5600_test` need it (through `arm_wifi.h`). To compile them, create `secrets.h` in that sketch folder with:

```cpp
#pragma once
#define WIFI_SSID    "your-network-name"   // left as is: skips joining a network
#define WIFI_PASS    ""
#define OTA_HOSTNAME "robot-arm"
#define OTA_PASS     "change-me"
#define AP_PASS      "change-me-123"       // at least 8 characters
```

With `WIFI_SSID` left as `your-network-name`, `arm_wifi.h` does not try to join a network. It starts its own access point instead.

## Servo commands the console already sends

`arm_console.html` sends `W q4` (wrist, degrees from "in line with the forearm") and `G g` (gripper, 0 % closed to 100 % open). v4 answers both with `# unknown command: W` or `G`. A new `if (c == 'W' ...)` / `if (c == 'G' ...)` in `handleLine()`, before the last "unknown command" line, is where they go. No servo calibration (in-line angle, direction, open and closed angles) was ever measured: unknown, Alberto to check.
