# Drone firmware 1.0 and its simulator

Copied from [M5Fly-kanazawa/stampfly_ecosystem](https://github.com/M5Fly-kanazawa/stampfly_ecosystem) at commit `043ed70`
(2026-12-06; MIT, Kouhei Ito, see [`LICENSE`](LICENSE), and [`firmware/vehicle/NOTICE.md`](firmware/vehicle/NOTICE.md) for the
sensor drivers). Same folder layout, so their later changes can be compared and taken over. Only what the drone firmware and
the simulator need was copied (not their controller, workshop, other simulators, installer); the ST sensor driver's example
project and Windows help files were left out.

- [`firmware/vehicle`](firmware/vehicle): the flight firmware (ESP-IDF 5.5.2). Their documentation: [`firmware/vehicle/docs`](firmware/vehicle/docs)
- [`simulator/sils`](simulator/sils): runs that same firmware code on the Mac, with MuJoCo physics, from scripted scenarios
  (`scenarios/*.scn`) checked against `*.expect`
- `lib/`, `tools/`: their scenario runner and flight-log reader (Python)

## Our changes
| What | Where | Tested in the simulator |
|---|---|---|
| **Furniture.** An edge under the drone (the ToF jumps more than the drone could have moved) shifts the height to the new surface at once, and every height target with it (PID, API, take-off). Nothing is remembered about the furniture, so a missed edge moves the drone once and leaves no error behind. Edge detection after tinyflight's altitude filter, `checkStep()` ([hybridgroup/tinyflight](https://github.com/hybridgroup/tinyflight), Apache 2.0), rewritten in C++. Also: after 4 readings in a row outside the estimator's gate the reading wins (before, it refused the floor for good and climbed away). Parameter `eskf.gate.tof_edge` (0.10 m, 0 = off) | `sf_estimator_eskf/eskf_core.cpp` `changeOfSurface()`, `sf_controller_pid` `followSurface()`, `tasks/api_task.cpp` `followSurface()`, `StateEstimate::surface_shift` | `surface_step_furniture_pos_hold` (0.6 m piece of furniture: within 0.12 m, was a fall into it); `surface_step_low_object_alt_hold` (their known failure: climbed to 4.3 m, now 1.07 m); 20 flights over 0.15-0.6 m furniture: at most 0.10 m (was up to 0.50 m) |
| **Phone app link** (RoboLink over Bluetooth LE, [`docs/robolink-protocol.md`](../docs/robolink-protocol.md); the app is unchanged). App commands become the firmware's own API commands, so every flight goes through its state machine and checks: Hop = `command` + `takeoff` (then `up`/`down` to the asked height), sticks = `rc` at 25 Hz, Land = `land`, Kill = `emergency`. On top: the hop timer (lands after `p:hover` seconds unless a stick was touched), landing when the app's heartbeat stops (`robolink.link_timeout_ms`, 500 ms), the **front obstacle stop** (forward speed cut from 1.2 m to nothing at 0.35 m, backs off nearer than 0.25 m), telemetry (`mode`, `alt`, `ref`, `bat`, ... and `mem`, the free memory in KB), log lines (warnings, errors, state changes, surface changes). Scenario channel `app "<command>"` | `components/sf_robolink` (`robolink_ble.cpp`: NimBLE, hardware only), `simulator/sils/devices/scenario.cpp` | `app_flight`, `app_linkloss`, `app_hop` |
| **No pairing with their joystick needed.** Unpaired, the stock firmware looks for a transmitter by itself, which blocks every take-off. `comm.auto_pair` (default 0; 1 = stock; long press 3 s still pairs) | `tasks/state_task.cpp`, `sf_core/params.cpp` | their `pairing*` scenarios run with it on |
| **Black box.** Every flight at 25 Hz (height, target, raw ToF down/front, barometer, speeds, attitude, rates, motors, sticks, floor sensor, battery) plus its events, in its own 256 KB slot of the `blackbox` partition (12 slots, about 3 minutes each). The slot is erased while parked, so in flight only 256-byte page writes happen (well under a millisecond each; an erase stalls both cores for tens of ms, which is why their own logger is off). A flight that loses power keeps its samples. Pulled with [`tools/pull_blackbox.py`](../tools/pull_blackbox.py) | `components/sf_blackbox` | recording counted in the app scenarios; the file format checked against the decoder on the Mac |
| **Over WiFi, all through the CLI on TCP port 23** (1.0.3; the web server of 1.0.0-1.0.2 hung on battery boots and the recorder with it): `bb` (recorder running?, saved flights), `bb get <slot>` (one flight, base64), `ota` (opens port 3232 for 60 s for one firmware image, parked only; the update task exists only then). Clients: `tools/pull_blackbox.py`, `tools/flash_wifi.py` (`--host <ip>` or `STAMPFLY_HOST`; no mDNS). WiFi network: CLI `wifi ssid/pass`, or an untracked `components/sf_comm/secrets.h` (`WIFI_SSID`, `WIFI_PASSWORD`) | `sf_blackbox/ota.cpp`, `tasks/cli_task.cpp`, `sf_comm/comm.cpp` | bench on USB: a flight pulled byte for byte, an update in 18 s |
| **Partitions:** two 2.25 MB app slots (update over WiFi), `blackbox` 3 MB, their `storage` SPIFFS 256 KB | `firmware/vehicle/partitions.csv` | |
| Their tests that pinned behaviour we changed: the pairing ones set `comm.auto_pair 1`; the low object one is no longer a known failure | `simulator/sils/scenarios` | |

Simulator results (all scenarios with an `.expect`): see the root README's status. The scenarios that fail failed the same
way on their original code.

## Build, flash, update
**Firmware** (ESP-IDF 5.5.2 in `~/esp/esp-idf-v5.5.2`):

    cd stampfly/firmware/vehicle
    . ~/esp/esp-idf-v5.5.2/export.sh
    idf.py build

**First time (and whenever `partitions.csv` changes): over USB.** Battery out, USB-C in, then
`idf.py -p /dev/cu.usbmodem* flash monitor`. This replaces the Arduino firmware before 1.0 completely; the stock M5Stack
image to go back: `firmware-backups/` (local).

**After that, over WiFi** (parked, same WiFi):

    python3 tools/flash_wifi.py --host <drone ip>      # repo root; the image of `idf.py build`

**Black box:** `python3 tools/pull_blackbox.py --host <drone ip>` (repo root).

**Simulator:**

    cd stampfly/simulator/sils
    cmake -S . -B build -DSILS_BUILD_PYBIND_CONTROL=OFF && cmake --build build --target emu_vehicle -j 6
    build/emu_vehicle models/stampfly.xml <duration in us> scenarios/<name>.scn

**Simulator GUI** (their `simulator/sils/gui`, copied at the same commit, unmodified; pick a scenario, run it, graphs and
3D playback in the browser, localhost only): `python3 simulator/sils/gui/server.py` from `stampfly/`, with an `sf` on the
PATH that runs `python -m sfcli` (their `lib/`). Runs go to `simulator/sils/viz/out_*/` (git-ignored).

Environment for the run: `SILS_EMU_FLIGHTLOG=<dir>` (CSV of every topic, `truth.csv` the real motion), `SILS_EMU_NOISE=n2`
with `SILS_EMU_SEED=<n>` (sensor noise), `SILS_EMU_UNPAIRED=1` (as our drone: no joystick). Their runner with the
`.expect` checks: `lib/sfcli` (`sf sils scenario`), which expects their full repository layout.

## First flight with 1.0
1. Bench, props off, USB: flash, watch the boot log: `free memory at start`, Bluetooth advertising, WiFi address.
2. App: connect, check telemetry (`mem` = free memory in KB: below about 20 is a problem), Hop with the props off: the state
   should go to FLY and back.
3. Pull the black box of that bench run: the loop timing must look normal while it recorded.
4. Props on, short tether, Hop over clear floor. Then furniture.
