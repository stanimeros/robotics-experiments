# StampFly neural networks

Tools trained on the Mac from the black box logs (`tools/pull_blackbox.py` -> `logs/blackbox/vN/`).
Goal: one network that replaces the whole PID chain (sticks -> 4 motors), first in shadow mode on the drone.

Setup once: `uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python numpy pandas torch gymnasium stable-baselines3 matplotlib`

## Simulator

- `sim.py`: height, battery, wandering air (fitted: the simulated PID holds height like the real one, ~7 cm), hits,
  sensors, and the firmware's height PID.
- `sim3d.py`: adds roll, pitch, yaw and four motors, runs at the drone's real ~330 Hz loop rate, plus the firmware's
  whole PID chain (sticks -> tilt -> rotation speed -> mixer, heading hold, height). Rotation strength and motor lag
  were fitted on the black box fast tilt burst.
- `sim3d_check.py`: flies the logged sticks through the simulated PID and compares tilt, rotation and stick
  following with the real flights.

## Anomaly detector

`anomaly.py` predicts the next sample from the last 0.2 s; a large error relative to normal is an alarm, labelled
attitude / height / accel / tof. Evaluated leave-one-flight-out, with plots in `out/`.

```
.venv/bin/python anomaly.py            # score every v3/v4 flight with a model that never saw it
```
