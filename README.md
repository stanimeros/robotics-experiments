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
- **Position hold works** (PID, firmware 0.10.0): first flight stayed within 0.11 x 0.17 m for 18 s. Height is the weak spot.
- **Firmware 0.10.1**: take-off only needs the drone still, not flat (up to 5 deg tilted); "level" is remembered and corrected in
  flight. Not flown yet.
- **Network p13**: in the simulator about 25% better than the PID over take-off, hold, move and landing, on 768 unseen flights,
  with no crashes. It does **not** pass the acceptance test yet: it rolls on 28 cm after the stick is let go (PID 18) and goes
  4.6 cm past the take-off height (PID 1.0).
- **Firmware 0.11.0** carries p13 for a first try (app switch Network; PID at power-on): `firmware/src/nn_core.hpp` runs it every
  loop before the motors, checked against training by `nn/nn_core_check.py`. Not flown yet.
- **Next**: the two failed points (late braking, take-off overshoot).

## What we changed over the original firmware
Original: **https://github.com/m5stack/M5StampFly**. The PID and all its gains are the original ones.

- **Fixes:** the height sensor answered late, turns were read 16% short, a landing could cut the motors in mid-air.
- **Flight:** the up/down buttons set the climb speed directly, the nose holds its direction, height is kept over furniture,
  and take-off no longer overshoots.
- **New:** position hold with the floor movement sensor, phone app over Bluetooth, failsafes and a front obstacle stop, a flight recorder, updates over WiFi, and the pilot network.

Settings and reasons: [docs/tuned-pid.md](docs/tuned-pid.md). Every firmware change: [firmware/README.md](firmware/README.md).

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
| [`firmware/`](firmware/) | Drone firmware (PlatformIO): flight control, BLE link, failsafes, black box, the pilot network |
| [`nn/`](nn/) | Simulator calibrated on the black box, PPO training of the pilot network |
| [`app/`](app/) | Flutter app: finds the drone over BLE, sticks, Hop / Land / Kill, live telemetry |
| [`tools/`](tools/) | `pull_blackbox.py`: pulls the drone's recorded flights over WiFi into `logs/blackbox/vN/` |
| [`docs/`](docs/) | The RoboLink BLE protocol, and [what we changed over the original PID](docs/tuned-pid.md) |

Flight logs, hardware notes and firmware backups stay local (gitignored).

## How it works
1. **Black box.** The drone records every flight (25 Hz, plus a 2 s burst at ~170 Hz of the tilt dynamics) and serves
   it over WiFi.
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
Firmware based on [m5stack/M5StampFly](https://github.com/m5stack/M5StampFly) (MIT, Kouhei Ito and M5Stack). Floor sensor axes
and method from [hybridgroup/tinyflight](https://github.com/hybridgroup/tinyflight) (Apache 2.0), its register setup from the
[Bitcraze PMW3901 driver](https://github.com/bitcraze/Bitcraze_PMW3901) (MIT).

## License

MIT, see [LICENSE](LICENSE). The firmware builds on M5Stack's StampFly firmware (MIT, see
[`firmware/LICENSE`](firmware/LICENSE)), and `firmware/lib/bmi270` keeps Bosch Sensortec's license.
