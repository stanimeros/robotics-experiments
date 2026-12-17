# Next steps (from 2026-12-17)

Firmware 1.0 (`stampfly/`, the makers' StampFly Ecosystem + our changes) is on the drone and flew: overall good, not
amazing. No network training until step 4.

## 1. The 161 ms stall in flight (safety, first)
The CLI `status` after the first flights: while armed, ControlTask once took **161 ms** (156 cycles over budget) and ImuTask
paused up to 40 ms. Normal is under 2.5 ms. A stall that long in the air can drop the drone.
- [x] USB in, boot log: on that USB boot the web server started (before Bluetooth); free memory then fell to 23.6 KB
      (lowest 20.2 KB). Likely the flight boot ran out of memory for it. 1.0.1: retried every 10 s while parked, logs
      the free memory when it fails.
- [x] Pull the black box: **empty, no 1.0 flight was ever kept.** v11 wrote a flight's header only 1.5 s after
      disarming; a flight without one was erased at the next boot (the scan found no flight, so it reused slot 0).
      1.0.1 (format v12): header and flight number written at arming, so such a flight is kept and listed.
- [x] Cause (most likely, from the code): at touchdown the PID saves the learned trim and hover thrust with
      `params::save()` (all 149 parameters to NVS) inside ControlTask, while still armed, twice per landing.
      1.0.1: ControlTask only asks; the black box task saves once disarmed (a takeoff waits for it).
- [x] Loop timing in the black box sample (v12): `ctrl_period_ms`, `ctrl_busy_ms`, `imu_period_ms`, longest in the
      last 40-80 ms.
- [x] Flight with 1.0.1: `status` armed `period max` 5.3 ms control, 4.6 ms IMU (was 161 ms): the stall is gone. Free
      memory with the battery 33 KB (lowest 30 KB). But the black box recorded nothing again and the web server was
      down: the recorder task (priority 4, core 0) never ran on battery; likely the USB console (priority 5) spins
      with no USB host. Same on 1.0.0, which is why no 1.0 flight was ever kept.
- [x] 1.0.2 flight: `bb` showed storage ready but 0 loop passes: the recorder hung starting the web server
      (`mdns_init` / `httpd_start`) on battery boots. Same in 1.0.0/1.0.1.
- [x] 1.0.3: web server and mDNS removed; over the WiFi CLI: `bb`, `bb get <slot>` (tools/pull_blackbox.py) and `ota`
      (tools/flash_wifi.py, port 3232, parked only). No battery alarm on USB power. Bench on USB: a test flight pulled
      byte for byte, an update over WiFi in 18 s, free memory 34 KB (lowest 32.6 KB, was 18 KB with the server).
- [x] Flight with 1.0.3 (black box flight 1, 36 s, tethered): recorded and pulled over WiFi. Loop max in the record
      4.0 ms control, 3.9 ms IMU; `status` armed period max 5.0 ms (was 161 ms). Free memory lowest 28.8 KB.
      Hover: height error sd 6.6 cm, roll sd 0.4 deg, pitch sd 1.0 deg.
- [ ] Seen in flight 1: the landing comes down at a constant 0.33 m/s and ends with the impact detector (4.4 G ->
      emergency disarm) instead of a soft touchdown; ControlTask busy time up to 3.6 ms (165 cycles over the 2.5 ms
      budget, no stall). Both the makers' behaviour; look at them in step 3.

## 2. RAM and hardware use
Now 28-32 KB free with WiFi + Bluetooth + black box. Stack readings after flights (CLI `stack`): ControlTask 3.2 of 8 KB,
ImuTask 4.5 of 8 KB, the rest under 3 KB.
- [ ] Keep at least 25 KB free at all times; recheck `stack` after every firmware change.
      1.0.1 on USB power: 23 KB free, lowest 18 KB (below the rule): check with the battery in.
- [ ] Look at the biggest fixed users: the two ToF driver objects (11 KB each), the log rings, the params table.
- [ ] Measure the WiFi stall at a connection attempt on the bench (IMU period up to 195 ms): only on the ground now, see if
      the makers' code can avoid it.

## 3. Tests
- [ ] The simulator suite after every change: `stampfly/simulator/sils` (169 of 175 pass; the 6 others fail the same way
      on the makers' original code).
      1.0.1 run: 168 pass, 5 known-fail, 2 fail (`diagnostics_log`, `tof_silent_stabilize_commloss`) identically on 1.0.0.
- [ ] A faster suite runner: their `sf sils regression` runs the 175 one by one (about 17 min) and writes ~1,000 files
      (295 MB) into `simulator/sils/viz/`. Run them in parallel (8 cores, or on aida), output to a temp folder; for a
      small change run only the scenarios it touches.
- [ ] On the drone, every firmware: props-off hop from the app, then a short tethered hop, black box pulled and checked.
- [ ] Compare the black box of 1.0 with the old firmware's flights (logs/blackbox/v10): hover steadiness, take-off,
      landing, furniture.

## 4. PPO on the makers' simulator
The network runs inside the real firmware, in the simulator and on the drone: what is trained is what flies.
- [ ] **Network slot:** the network as the firmware's controller (their custom program hook replaces the PID); the PID
      stays the fallback that lands.
- [ ] **Python link:** drive the simulator step by step from Python (observations out, motor commands in, reward), reset
      per episode, randomised drones (battery, motor delay, thrust, turbulence, sensor noise, furniture).
- [ ] **Speed check:** about 6,000 steps/s per simulator copy measured; on aida 6 copies, about 35,000/s (to confirm).
- [ ] **Warm start** from their PID (copy its behaviour), then PPO, in stages: normal flying first, extreme cases later.
- [ ] **Accept test:** their scenarios + ours; the network must beat their PID before it goes on the drone.
- [ ] Our old simulator (`nn/sim3d.py`, `nn/rl_pilot.py`) is removed once this one is confirmed better.

## Rules
- Ask before flashing, commit, push or a training run.
- One change at a time on the drone; pull the black box after each test.
- Kill switch in reach; tethered first.
