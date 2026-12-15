# StampFly firmware

The drone side of the project: flight control (the PID chain today, the pilot network in shadow mode), the BLE link to
the app, failsafes, and the black box flight recorder that everything in `../nn/` is calibrated on.

**Hardware:** M5Stamp Fly v1.1 (ESP32-S3, IMU, barometer, ToF distance sensors facing down and forward, 300mAh LiPo; no optical flow, so no position hold). iPhone with the app in `app/`.

## What changed from the stock firmware
Based on [m5stack/M5StampFly](https://github.com/m5stack/M5StampFly) (MIT, original authors Kouhei Ito and M5Stack).

- `src/rc.cpp`: the ESP-NOW joystick link is replaced by BLE using the [RoboLink protocol](../docs/robolink-protocol.md).
- `src/mission.cpp` (new): the hop mission and failsafes; sticks and the obstacle stop also work while landing.
- `src/blackbox.cpp` (new): flight recorder (25 Hz, plus one 2 s fast tilt burst per flight), pulled over WiFi.
- `src/i2c_task.cpp` (new): the slow I2C sensors (ToFs, barometer, battery) on their own core. Reading them in the
  flight loop made it run at 338 Hz with 5 ms gaps instead of 400 Hz.
- `src/sensor.cpp`: the attitude filter gets the real time step (it assumed 400 Hz, so every turn read 16% short).
- `src/nn_pilot.cpp` (new): the pilot network in **shadow mode**: it computes thrust and roll/pitch/yaw push next to
  the PID every 2nd loop and only records them. Weights come from `../nn/rl_pilot.py export`.
- Height hold: barometer + ToF, surface steps (tables, beds) kept out of the height; tuned gains.
- `platformio.ini`: platform and libraries pinned. The newest ESP32 platform does not build this code.

## Behaviour
| Trigger | Result |
|---|---|
| **Hop** in the app | Calibrates first on the ground (about 3.5 s, app shows PREPARING: keep it flat and still), then spins up (about 2.5 s), takes off to 0.60 m, hovers 15 s, lands by itself. Touch any control and it stays up under your control until you land. Land or Kill during PREPARING cancels the takeoff |
| **Land** | Auto landing (descends about 0.15 m/s) |
| **Kill** (hold) | Motors off immediately |
| **Drag pad** / **▲ ▼** while flying | Tilts up to about 5° toward the drag (gentle mode); ▲ ▼ climb or sink at up to 0.4 m/s and hold where released (max 1.2 m). Height is from the down ToF; when it jumps (onto a bed or table) and the barometer says the drone did not move, the height is kept. Release = level and hover (it will drift: no position hold yet). The first stick input turns the hop timer off |
| No heartbeat from the app for 0.5 s (app closed, phone locked, out of range) | Auto landing |
| Something within 0.40 m in front (front ToF, about 10 Hz in flight) | Forward drag ignored; within 0.25 m it tilts back gently. Front only: sides and back are unprotected, thin things (cables, chair legs) may be missed |
| Tilt over 60° | Motors off |
| Above 1.2 m, or battery low | Auto landing |
| Button on the StampS3 | Reboots (motors off) |

Takeoff is refused unless the drone is parked, the app is connected, the battery is at least 3.7 V, and the drone is level.

## Setup
- **Flash over USB:** unplug the battery, connect USB-C, then `pio run -t upload` in this folder. The port shows up as `/dev/cu.usbmodem*`.
- **Flash over WiFi (OTA):** put your WiFi name and password in `src/secrets.h` (gitignored, template in `src/secrets.example.h`) and flash once over USB. After that, with the drone on battery, parked, and the Mac on the same WiFi: `pio run -e ota -t upload`. The app shows "OTA ready at stampfly.local" when it joins the WiFi. macOS may ask to allow incoming connections for Python: allow it.
- **Restore stock firmware:** see `../firmware-backups/README.md` (kept local).
- **App:** `cd app && flutter run` on the iPhone. The scan list also has a **Simulated StampFly** for testing the UI without the drone.
- **Logs for analysis:** the drone records each flight (black box, `src/blackbox.cpp`) and keeps about 10 in flash. With it parked and on WiFi, `python3 tools/pull_blackbox.py` on the Mac pulls them into `logs/blackbox/vN/` (one folder per record format) as CSV.

## Safety
- First tests: **props off**. Then props on, on a short cord tied under the body to something heavy.
- First manual test: tiny drags only, and check the direction. If it goes the wrong way, flip `STICK_ROLL_SIGN` or `STICK_PITCH_SIGN` in `src/rc.cpp`.
- Empty room, soft floor, nobody within 2 m.

## Notes
- 2026-12-14, first hardware tests: BLE link, telemetry, Mac logs and calibration work.
  - Hop spins up for about 2.5 s before lift-off. Land pressed during that time stops the motors (it is still on the ground), which looked like a kill.
  - One lift-off to about 0.2 m ended in a motor cut from the stock over-G protection (jolt over 2 g). Now logged.
  - Battery at 3.70 V resting sags to 3.4 V under load: takeoff is refused below 3.7 V. The drone cannot charge its battery over USB-C (no charger on the board); use the Atom JoyStick slot or a JST-PH LiPo charger, checking polarity first.
  - Calibrate only on a flat table, untouched: hand-held runs gave trims that varied by several degrees.
  - Next: charged battery, tethered hop without touching anything, then check whether drift is steady (calibration) or random (needs optical flow).
