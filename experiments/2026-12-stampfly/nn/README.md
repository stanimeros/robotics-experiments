# StampFly neural networks

Two small networks trained on the Mac from the black box logs (`tools/pull_blackbox.py`).

Setup once: `uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python numpy pandas torch gymnasium stable-baselines3 matplotlib`

## Height controller (RL): pilot -> network -> motors

`sim.py` is a 400 Hz vertical-flight model of the drone with the firmware's height PID ported 1:1. The hover point comes
from the logs: the drone hovers at the firmware's `hover_duty(V)` within 1% on every v3 flight. The motor curve,
lag and drag can't be measured from the logs (the PID's corrections hide cause and effect), so they and the sensor
quality are randomised in every episode. The simulated PID holds height like the real one does with today's gains:
4–6 cm RMS (real flights 11 and 13: 4.3 and 5.9 cm).

```
.venv/bin/python rl_height.py train     # PPO, ~10 min on an M4 -> out/height_policy.zip
.venv/bin/python rl_height.py compare   # network vs PID on the same 200 simulated flights
.venv/bin/python rl_height.py replay    # network on real logged flights vs what the PID did
.venv/bin/python rl_height.py export    # -> ../src/nn_height_weights.h
```

The network's output is limited to the same ±15% hover-thrust window the firmware clamps the PID to. On the drone it
runs in **shadow mode** (`src/nn_height.cpp`): computed at 100 Hz, recorded in the black box (v4: `nn_a`, `nn_ok`,
`nn_us`), never sent to the motors.

## Anomaly detector: "is the drone doing what a normal flight would do next?"

`anomaly.py` predicts the next sample from the last 0.2 s. A large error, relative to normal, is an alarm, labelled
attitude / height / accel / tof. Evaluated leave-one-flight-out, with plots in `out/`.

```
.venv/bin/python anomaly.py            # score every v3 flight with a model that never saw it
```
