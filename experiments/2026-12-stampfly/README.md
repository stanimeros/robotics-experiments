# Stamp Fly: autonomous hop with a phone kill switch

**Goal:** the drone flies by itself (take off, hover, land) while the phone app only watches and can stop it. No manual steering.

**Hardware:** M5Stamp Fly v1.1 (ESP32-S3, IMU, barometer, ToF distance sensors facing down and forward, 300mAh LiPo; no optical flow, so no position hold). iPhone with the app in `app/`.

## What changed from the stock firmware
Based on [m5stack/M5StampFly](https://github.com/m5stack/M5StampFly) (MIT, original authors Kouhei Ito and M5Stack). The flight control code is untouched.

- `src/rc.cpp`: the ESP-NOW joystick link is replaced by BLE using the [RoboLink protocol](../../docs/robolink-protocol.md).
- `src/mission.cpp` (new): the hop mission and failsafes.
- `platformio.ini`: platform and libraries pinned. The newest ESP32 platform does not build this code.

## Behaviour
| Trigger | Result |
|---|---|
| **Hop** in the app | Takes off to 0.30 m, hovers 5 s, lands by itself |
| **Land** | Auto landing (descends about 0.15 m/s) |
| **Kill** (hold) | Motors off immediately |
| **Drag pad** / **▲ ▼** while flying | Tilts up to about 10° toward the drag; ▲ ▼ move the target height (max 1.0 m). Release = level and hover (it will drift: no position hold yet). The first stick input turns the hop timer off; flights are then capped at 60 s |
| No heartbeat from the app for 0.5 s (app closed, phone locked, out of range) | Auto landing |
| Something within 0.40 m in front (front ToF, about 10 Hz in flight) | Forward drag ignored; within 0.25 m it tilts back gently. Front only: sides and back are unprotected, thin things (cables, chair legs) may be missed |
| Tilt over 60° | Motors off |
| Above 1.2 m, or battery low | Auto landing |
| Button on the StampS3 | Reboots (motors off) |

Takeoff is refused unless the drone is parked, the app is connected, the battery is at least 3.7 V, and the drone is level.

## Setup
- **Flash:** unplug the battery, connect USB-C, then `pio run -t upload` in this folder. The port shows up as `/dev/cu.usbmodem*`.
- **Restore stock firmware:** see `../../firmware-backups/README.md`.
- **App:** `cd app && flutter run` on the iPhone. The scan list also has a **Simulated StampFly** for testing the UI without the drone.
- **Logs for analysis:** `python3 tools/robolink_bridge.py` on the Mac. The app finds it over WiFi and the logs land in `logs/`.

## Safety
- First tests: **props off**. Then props on, on a short cord tied under the body to something heavy.
- First manual test: tiny drags only, and check the direction. If it goes the wrong way, flip `STICK_ROLL_SIGN` or `STICK_PITCH_SIGN` in `src/rc.cpp`.
- Empty room, soft floor, nobody within 2 m.

## Notes
- Not flown yet (2026-12-14). Firmware and app written, not tested on hardware.
