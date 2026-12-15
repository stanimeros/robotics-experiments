# stampfly-neural-pilot

An end-to-end project on the [M5Stack StampFly](https://github.com/m5stack/M5StampFly) (a 37 g ESP32-S3 quadcopter):
a neural network, trained with reinforcement learning (PPO) in a simulator, that replaces the drone's whole PID chain
and flies it from a phone app's sticks.

```
phone app ──BLE──▶ drone (ESP32-S3) ──▶ 4 motors
  sticks              PID chain today; pilot network in shadow mode, recording what it would do
                        │
                        └─ black box ──WiFi──▶ Mac: logs ──▶ simulator calibration ──▶ PPO training ──▶ weights ─┐
                                                                                                                 │
                        pilot network on the drone  ◀────────────────────────────────────── export (C header) ◀─┘
```

## Layout
| Folder | What |
|---|---|
| [`firmware/`](firmware/) | Drone firmware (PlatformIO): flight control, BLE link, failsafes, black box, the network in shadow mode |
| [`nn/`](nn/) | Simulator calibrated on the black box, PPO training of the pilot network, anomaly detector |
| [`app/`](app/) | Flutter app: finds the drone over BLE, sticks, Hop / Land / Kill, live telemetry |
| [`tools/`](tools/) | `pull_blackbox.py`: pulls the drone's recorded flights over WiFi into `logs/blackbox/vN/` |
| [`docs/`](docs/) | The RoboLink BLE protocol between devices and the app |

Flight logs, hardware notes and firmware backups stay local (gitignored).

## How it works
1. **Black box.** The drone records every flight (25 Hz, plus a 2 s burst at ~170 Hz of the tilt dynamics) and serves
   it over WiFi.
2. **Simulator from the logs.** `nn/sim3d.py` models the drone (4 motors, roll/pitch/yaw, height, battery, air,
   hits) and contains the firmware's PID chain ported 1:1. Its numbers come from the logs: hover thrust vs battery,
   air turbulence, rotation strength and motor lag from the bursts, the restoring push when moving sideways.
   `nn/sim3d_check.py` flies the logged sticks through the simulated PID and compares with the real flights.
3. **PPO.** `nn/rl_pilot.py` trains a 21 -> 64 -> 64 -> 4 network (thrust and roll/pitch/yaw push, limited, through
   the firmware mixer) on thousands of randomised drones: warm start by copying the PID, then PPO with a curriculum
   of problems seen in the logs (weak motor, battery sag, calibration error, air, hits).
4. **Shadow mode.** The exported network runs on the drone next to the PID and only records its decisions.
5. **Then it flies** (next): a PID / network switch in the app, tethered, with automatic fallback to the PID.

## Status
- PID flies; the network runs in shadow mode. First PPO run: tilt on par with the PID, heading and height not yet.
- Found through the black box and fixed in the firmware: the "400 Hz" loop ran at 338 Hz (I2C sensors stalled it),
  the attitude filter under-read every turn by 16% (fixed 400 Hz step), sticks and the obstacle stop were off while
  landing.

## Safety
Props off for first tests, then a short tether. The app's Kill button cuts the motors; the drone lands by itself when
the app's heartbeat stops, the battery is low, or it flies too high, and cuts the motors past 60° of tilt.

## Credits
Firmware based on [m5stack/M5StampFly](https://github.com/m5stack/M5StampFly) (MIT, Kouhei Ito and M5Stack).

## License

MIT, see [LICENSE](LICENSE). The firmware builds on M5Stack's StampFly firmware (MIT, see
[`firmware/LICENSE`](firmware/LICENSE)), and `firmware/lib/bmi270` keeps Bosch Sensortec's license.
