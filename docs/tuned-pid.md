# PID flight settings (firmware 0.9.6)

**History:** this is the firmware before 1.0 (Arduino, on M5Stack's original code; in the git history up to 2026-12-17).
Firmware 1.0 is the makers' newer firmware with our changes: [`stampfly/README.md`](../stampfly/README.md).

Original code: **https://github.com/m5stack/M5StampFly** (compared against its commit `2b96752`). This is the PID to beat with
the pilot network: the original PID and gains, plus the few changes below that made a big difference. Compared on
the drone on 2026-12-16: 0.9.5 (the maker's behaviour, only bug fixes) flew clearly worse (black box v7 flight 1).

## What we changed over the original: flight

| Change | Settings | Without it |
|---|---|---|
| Up/down buttons set the climb speed, then brake and hold | `PILOT_VZ_MPS` 0.4 m/s | 0.9.5: reacted 1-3 s late, kept going after release |
| Heading hold | `YAW_HOLD_KP` 2.0, at most 60 deg/s | 0.9.5: the nose wandered by itself |
| Height kept over furniture (steps over 25 cm) | `CHECK_*` in `sensor.cpp` | 0.9.5: climbed about 0.5 m over a bed |
| Height loops held empty on the floor during take-off | below 0.10 m | hop overshot 0.4 -> 0.85 m (early flights) |
| Hover thrust 97% of the maker's model | `HOVER_SCALE` | take-off overshoot 0.4 -> 0.63 m (early flights) |

## What we changed over the original: bug fixes

- Height sensor histogram merging off (delay ~0.4 s -> ~0.16 s).
- The same for the front sensor (~0.4-0.5 s late): the obstacle stop came too late (from 0.9.7).
- Real loop time in the attitude filter (turns read 16% short).
- Landing thrust limited to +-15% of hover (it cut the motors in mid-air).
- Known and not fixed: the height filter takes acceleration in g as if it were m/s^2.

## Dropped from 0.9.4 (commit `55edac2`)

- Corrections scaled by battery voltage: 3.7 V / measured, 0.85-1.2 (changes them by -12% at 4.2 V, +9% at 3.4 V).
- Height target at most 0.25 m ahead (`ALT_REF_LEAD`): no effect once the buttons set the speed.

## What we changed over the original: not the PID, the same for every pilot

Sticks (`STICK_TILT_SCALE` 0.32, `STICK_EXPO` 0.5, `STICK_CLIMB_SCALE` 0.75, turn 90 deg/s), level trim before take-off, height
limits, failsafes, obstacle stop, `-O2`.

## Height gains tried earlier (0.4-0.9.1, before the sensor fix)

`alt_kp` 0.8 (maker 0.38), `z_dot_ti` 3.0 (maker 0.95). Not used now.
