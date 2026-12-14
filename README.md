# robotic-arm-uc3m

Design and control of a 5-DOF desktop robotic arm, built for the course **Robot Control Architectures** at Universidad Carlos III de Madrid (UC3M), December 2026.

**Team:** Alberto Tono, Tala Issa Gammoh, Paula Blasco Sanchez, Rodrigo Sebastian Mariz Cid
**Professor:** Adrián Prados Carrasco

The arm has three DC gearmotor joints under closed-loop position control (J1 base, J2 shoulder, J3 elbow), each with an AS5600 magnetic angle sensor at the joint output, plus two SG90 servos (wrist pitch and gripper). An ESP32 runs one PID loop per joint at 200 Hz with gravity and friction feedforward, anti-windup, a deadband with motor braking and seven safety layers. A browser console on the laptop solves the direct and inverse kinematics, generates quintic and obstacle-avoiding (dynamical system) trajectories, shows a live 3D model of the arm and provides tuning and recording tools.

- Full report: [`report/report.pdf`](report/report.pdf)
- Presentation: [`presentation/robotic_arm_presentation.pptx`](presentation/robotic_arm_presentation.pptx)
- Final video: https://youtu.be/VPFVQQySp38

## Repository structure

| Folder | Contents |
| --- | --- |
| `firmware/esp32_arm_pid/` | **Final ESP32 firmware** (v5): PID + feedforward for J1 to J3, sensor protection, soft limits, calibration in flash, wrist and gripper servos |
| `firmware/old_versions/` | Earlier firmware versions (v1 to v4) |
| `tools/` | `arm_console.html` (main interface, opened with `ARM CONSOLE.bat`), `pid_gui.py` (tuning tool), commissioning tools (`arm_gui.py`, `esp32_arm_terminal/`) |
| `tests/` | Bench test sketches for the ESP32 and the earlier Arduino Mega stage |
| `data/` | PID test recordings and auto-tune results (`pid_tests/`), commissioning notes, ESP32 settings backup |
| `docs/` | Wiring schematic (`wiring_schematic.html`, `schematic.png`) and the build and flash setup |
| `report/` | LaTeX report, figures and `plot_pid_test.py` |
| `presentation/` | Final presentation |

## Hardware

| Part | Use |
| --- | --- |
| ESP32 38-pin (CP2102) on a screw-terminal breakout | Controller |
| 3 × 25GA-370 DC gearmotor, 12 V, 30 rpm | J1, J2, J3 |
| 2 × TB6612FNG dual motor driver | Driver 1: J1 + J2, driver 2: J3 |
| 3 × AS5600 magnetic angle sensor (analog output) | Joint angles at the joint outputs |
| 2 × SG90 micro servo | Wrist pitch, gripper |
| 12 V 5 A supply, T4A slow-blow fuse, 2 × WAGO 221, 12 V to 5 V step-down | Power |
| 31 printed parts, white PLA | Structure, gears, gripper |

Pin map, power chain and wire list: `docs/wiring_schematic.html` and Section 3 of the report.

## Build and flash the firmware

1. Arduino IDE 2 with **esp32 by Espressif Systems** (firmware v5 was built with 3.3.12, v4 with 4.0.0). No extra libraries are needed.
2. Board **ESP32 Dev Module**, default settings, and **Tools → Erase All Flash Before Sketch Upload: Disabled**, so the calibration and gains stored in flash survive.
3. Open `firmware/esp32_arm_pid/esp32_arm_pid.ino`, close any program using the serial port, and upload.

Details: `docs/BUILD_AND_FLASH_SETUP.md`.

## Run the arm

1. 12 V off, arm in a middle pose, forearm supported. Plug in USB.
2. Open `tools/arm_console.html` in Chrome or Edge (or double-click `tools/ARM CONSOLE.bat`) and click **Connect USB**. The **Simulator** button runs the same protocol and controller on a plant model, without the arm.
3. Switch the 12 V on, jog each joint to check its direction, then turn on **Position hold**.
4. Move joints with the sliders, the tip with **Move the tip** (inverse kinematics), or play a waypoint sequence (Motion tab) for pick and place.

## Serial protocol (115200 baud)

| Command | Meaning |
| --- | --- |
| `M P` / `M J` | Position mode / jog mode |
| `T a b c` | Joint targets in degrees (`*` keeps one) |
| `K j kp ki kd` | Gains of joint j |
| `U j us umax db` | Friction feedforward, maximum duty, deadband of joint j |
| `A ga gb` | Gravity feedforward constants |
| `V v` | Reference speed limit (deg/s, 0 = off) |
| `O j duty ms max` | Open-loop test move |
| `E` / `P` | Save gains to flash / print them |
| `Q 1` / `Q 0` | 100 Hz telemetry on / off |
| `H` | Heartbeat (watchdog after 1.5 s) |
| `Z j angle` | Set the zero so joint j reads this angle |
| `R` / `X` | Reset sensor faults / stop everything |
| `W q4` / `G pct` | Wrist angle (0 = in line with the forearm) / gripper opening (0 % closed, 100 % open) |
| `Y s angle` | Raw servo angle for calibration (s = 1 wrist, 2 gripper; negative = signal off) |
| `L` / `L key value` / `L save` | Print / set (`wc wd wlo whi gc go rate`) / save the servo calibration |

Telemetry: `Q,ms,q1,q2,q3,r1,r2,r3,u1,u2,u3,flags` at 100 Hz.

## Final controller

| Joint | Kp (%/°) | Ki (%/(°·s)) | Kd (%/(°/s)) | Friction FF | Deadband |
| --- | --- | --- | --- | --- | --- |
| J1 base | 2.5 | 0.5 | 0.03 | 6 % | 0.8° |
| J2 shoulder | 2.5 | 1.0 | 0.08 | 3 % | 1.0° |
| J3 elbow | 2.0 | 0.8 | 0.06 | 2 % | 1.0° |

Maximum duty 50 %. Plot a recording made with the console's **Record** button with:

```
python report/plot_pid_test.py recording.csv
```

## Notes

- The Wi-Fi test sketches in `tests/` need a `secrets.h` next to them: copy `secrets.h.example` to `secrets.h` and fill it in. `secrets.h` is ignored by git and must never be committed.
- Final demo (14 Dec): the gripper servo jammed and was replaced by the wrist servo (signal on pin 16), so the wrist is fixed. Gripper calibration: `L gc 10`, `L go 50`, `L rate 30`, `L save`. A new SG90 on pin 17 restores the wrist after measuring its in-line angle (`Y 1 ...`, then `L wc ...`).
- Servos have no position feedback: the first command after power-up gets a 6 s soft start, and every later move is rate-limited.
