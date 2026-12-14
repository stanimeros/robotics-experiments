# robotics-experiments

Hands-on experiments with robotics hardware: microcontrollers, sensors, motors, and whatever comes next.

## Layout
- `experiments/<YYYY-MM>-<name>/` — one folder per experiment, each with its own `README.md`:
  - **Goal:** what I'm trying to make work
  - **Hardware:** boards, parts, wiring (photo or diagram)
  - **Setup:** toolchain, libraries, how to flash/run
  - **Notes:** what worked, what didn't, next steps
- `hardware.md` — inventory of the parts I own (local only, gitignored)
- `app/` — iOS app (Flutter) that finds and controls the devices
- `docs/robolink-protocol.md` — how devices talk to the app
- `tools/robolink_bridge.py` — Mac listener that saves what the app sees to `logs/`
- `tools/pull_blackbox.py` — pulls the StampFly black box (flights stored on the drone) over WiFi into `logs/blackbox/`

## Roadmap
Every purchase maps to one of these. Before buying anything, ask: which project is it for?

| # | Project | Hardware | Learn | Still needs |
|---|---|---|---|---|
| 1 | Ultrasonic "radar": a servo sweeps the HC-SR04, the LED matrix shows obstacles | ESP32-S3 Matrix, FS90 servo, HC-SR04 | GPIO, PWM, timing, 5V→3.3V voltage divider | 1k + 2k resistors |
| 2 | Autonomous drone hop, phone app as monitor and kill switch | Stamp Fly, iPhone | BLE, failsafes, PID control, Flutter | — |
| 3 | Arm that mirrors your hand: MPU-6050 on the wrist, or camera hand tracking | 3DOF arm, MPU-6050 / FireBeetle | servos, kinematics, power | 5V 3A+ supply (existing USB charger) |
| 4 | AI camera that wakes on presence and describes the scene with a vision model | FireBeetle (camera), mmWave LD2410 | deep sleep, battery, camera, vision API | — (USB power first; LiPo later) |

## Experiments
| Folder | What |
|---|---|
| [2026-12-stampfly](experiments/2026-12-stampfly/) | Autonomous hop over BLE, with a kill switch in the app |
| [2026-12-matrix-guard](experiments/2026-12-matrix-guard/) | Motion guard: PIR, servo and temperature on the 8x8 LED matrix |
