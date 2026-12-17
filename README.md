# stampfly-neural-pilot

A neural network that flies a [M5Stack StampFly](https://github.com/m5stack/M5StampFly) (a 37 g ESP32-S3 quadcopter) from a
phone app's sticks, in place of the drone's whole PID chain.

## Goal
The network starts as a copy of the PID, then explores in a simulator (reinforcement learning, PPO) how to fly better than it:

- smoother flight, less wobble
- softer take-off and landing
- follows the sticks more closely and stops sooner when they are released
- holds its height when it passes over a step or furniture
- uses less battery

The PID stays on board: it is what the network is measured against, and it takes over and lands if the network gets into trouble.

### Where this is going
1. **Hold its place.** With the sticks centred it stays over its spot, using the floor movement sensor. First in the PID, which
   then becomes the baseline to beat.
2. **A network that feels where it is going.** It gets the drone's speed over the floor next to the height, barometer and motion
   sensors, so it can learn steadier hovering, cleaner take-offs and landings, and more precise moves than the PID.
3. **Follow directions.** Commands like "1 m forward, turn left, stop" in place of sticks: a planner gives the directions, the
   pilot network flies them.
4. **Do a task by itself.** For example map a room: fly a route, turn to measure the walls with the front sensor, avoid
   obstacles, come back and land.

### Status (2026-12-17)
- **New firmware base, 1.0** ([`stampfly/`](stampfly/)): the makers' current StampFly firmware
  ([stampfly_ecosystem](https://github.com/M5Fly-kanazawa/stampfly_ecosystem)), with our phone app link, black box, front
  obstacle stop and update over WiFi added, and the furniture fix: over a couch or table the height now moves under 0.12 m
  (was up to 0.5 m, or a fall into it, black box flights 6-8). Tested in its simulator (it runs the real firmware code):
  169 of 175 test flights pass; the 6 others fail the same way on the makers' original code. On the drone (bench, motors
  off, 2026-12-17): boots, WiFi, the phone connects over Bluetooth, black box download, firmware update
  over WiFi (22 s); 28 KB RAM free (it was 2 KB before trimming oversized stacks and buffers). **Not flown yet**: next a
  props-off hop from the app, then a short tethered hop.
- **Firmware before 1.0** (Arduino, in the git history up to 2026-12-17): position hold, network p13 on board (not flown).
- **Network**: p18 (simulator before the furniture collisions were fixed) beats the PID on most measures but fails the
  acceptance test on take-off overshoot. The network is not in firmware 1.0 yet: it is the next step, on the new
  simulator.

## What we changed over the original firmware
Base: **https://github.com/M5Fly-kanazawa/stampfly_ecosystem** (the StampFly makers' firmware and simulator, MIT). Its
PID, estimator, failsafes and tests are kept as they are. Ours, all tested in its simulator ([`stampfly/README.md`](stampfly/README.md)):

- **Furniture:** an edge under the drone moves the height and its target together (method after
  [tinyflight](https://github.com/hybridgroup/tinyflight)): it neither climbs over a couch nor drops off it.
- **Phone app** over Bluetooth (the same protocol, the app is unchanged): Hop / Land / Kill, sticks, telemetry, the hop timer,
  landing when the phone goes silent, the front obstacle stop.
- **Black box** of every flight (25 Hz, last 12 flights), pulled over WiFi; **firmware update over WiFi**.
- No pairing with the makers' joystick needed (`comm.auto_pair`).

The changes before 1.0, on the original M5Stack firmware: [docs/tuned-pid.md](docs/tuned-pid.md).

```
phone app ──BLE──▶ drone (ESP32-S3) ──▶ 4 motors
  sticks              PID chain, or the pilot network (chosen in the app)
                        │
                        └─ black box ──WiFi──▶ Mac: logs ──▶ simulator calibration ──▶ PPO training ──▶ weights ─┐
                                                                                                                 │
                        pilot network on the drone  ◀────────────────────────────────────── export (C header) ◀─┘
```

## Layout
| Folder | What |
|---|---|
| [`stampfly/`](stampfly/) | Drone firmware 1.0 (ESP-IDF) and the simulator that runs it, from stampfly_ecosystem plus our changes |
| [`nn/`](nn/) | Simulator calibrated on the black box, PPO training of the pilot network; `nn/core/` the network's code for the drone |
| [`app/`](app/) | Flutter app: finds the drone over BLE, sticks, Hop / Land / Kill, live telemetry |
| [`tools/`](tools/) | `pull_blackbox.py`: pulls the drone's recorded flights over WiFi into `logs/blackbox/v12/`; `flash_wifi.py`: firmware update over WiFi |
| [`docs/`](docs/) | The RoboLink BLE protocol, and [what we changed over the original PID](docs/tuned-pid.md) |

Flight logs, hardware notes and firmware backups stay local (gitignored).

## How it works
1. **Black box.** The drone records every flight (25 Hz) and serves it over WiFi.
2. **Simulator from the logs.** `nn/sim3d.py` models the drone (4 motors, roll/pitch/yaw, height, battery, air,
   hits) and contains the firmware's PID chain ported 1:1. Its numbers come from the logs: hover thrust vs battery,
   air turbulence, rotation strength and motor lag from the bursts, the restoring push when moving sideways.
   `nn/sim3d_check.py` flies the logged sticks through the simulated PID and compares with the real flights.
3. **PPO.** `nn/rl_pilot.py` trains a small network (64 -> 64, thrust and roll/pitch/yaw push, limited, through the
   firmware mixer) on thousands of randomised drones: it starts as a copy of the PID, then PPO improves it with a curriculum
   of problems seen in the logs (weak motor, battery sag, calibration error, air, hits).
4. **Test.** It must beat the PID on simulated flights it never saw before it goes on the drone.
5. **Fly.** PID / network switch in the app; on any trouble the PID takes over and lands.

## Safety
Props off for first tests, then a short tether. The app's Kill button cuts the motors; the drone lands by itself when
the app's heartbeat stops, the battery is low, or it flies too high, and cuts the motors past 60° of tilt.

## Credits
Firmware and its simulator: [M5Fly-kanazawa/stampfly_ecosystem](https://github.com/M5Fly-kanazawa/stampfly_ecosystem) (MIT,
Kouhei Ito), see [`stampfly/LICENSE`](stampfly/LICENSE) and the sensor driver notices in
[`stampfly/firmware/vehicle/NOTICE.md`](stampfly/firmware/vehicle/NOTICE.md). Furniture edge detection after
[hybridgroup/tinyflight](https://github.com/hybridgroup/tinyflight) (Apache 2.0). The firmware before 1.0 was based on
[m5stack/M5StampFly](https://github.com/m5stack/M5StampFly) (MIT, Kouhei Ito and M5Stack).

## License

MIT, see [LICENSE](LICENSE). `stampfly/` keeps its own MIT license and the sensor drivers' licenses (Bosch, ST).
