# RoboLink protocol

How every device in this repo (drone, Matrix, arm, camera, ...) talks to the phone app (`app/`). A new device only has to implement this; the app finds it, reads what it can do, and draws its controls. A device can also get a hand-made screen in the app (`app/lib/devices/registry.dart`); without one it gets the generic screen built from its manifest.

```
device  <--BLE-->  iPhone app  --UDP over WiFi-->  Mac bridge (tools/robolink_bridge.py)  -->  logs/*.jsonl
```

## BLE GATT

One service, four characteristics. UUID base `6e0fXXXX-7a1c-4b2e-9c3d-52a1f0e4b7d1`.

| Characteristic | UUID | Properties | Content |
|---|---|---|---|
| Service | `6e0f0000-…` | advertised | The app scans for this |
| INFO | `6e0f0001-…` | read | Manifest, JSON (below) |
| CMD | `6e0f0002-…` | write, write without response | Commands, UTF-8 text (below) |
| TELEM | `6e0f0003-…` | notify | Telemetry, about 10 Hz: `key=value;key=value` |
| LOG | `6e0f0004-…` | notify | Events: `L\|text`, L = `I` info, `W` warning, `E` error |

Advertised name: `<Type>-<last 4 hex of MAC>`, e.g. `StampFly-1A2B`.

## Manifest (INFO)

```json
{
  "v": 1, "type": "stampfly", "name": "StampFly", "fw": "0.1.0",
  "heartbeat_ms": 50, "failsafe_ms": 500,
  "telemetry": [{"k": "alt", "label": "Altitude", "unit": "m", "min": 0, "max": 1.5}],
  "controls":  [{"id": "kill", "label": "Kill", "kind": "tap|hold", "style": "primary|warn|danger"}],
  "params":    [{"k": "alt", "label": "Height", "unit": "m", "min": 0.15, "max": 1.0, "step": 0.05, "val": 0.3}]
}
```

- **Keep the manifest under 512 bytes**: that is the BLE limit for one value, and longer ones end up empty. `telemetry`, `controls` and `params` are optional.
- `heartbeat_ms`: how often the app must send `hb`. Omit or `0` if the device needs no heartbeat.
- `failsafe_ms`: after this long without any command, the device goes to its safe state (the drone auto-lands).
- `kind: hold`: the app requires a press-and-hold, for destructive controls.
- `sticks: true`: the device takes manual stick input (`s:` command).

## Commands (CMD)

| Text | Meaning |
|---|---|
| `hb` | Heartbeat. Any command also counts as one |
| `c:<id>` | Run control `<id>` from the manifest, e.g. `c:land` |
| `s:<x>,<y>,<z>` | Manual sticks, each -1..1: x right, y forward, z up. Only if the manifest has `"sticks": true`. Sent instead of `hb`, so it is also the heartbeat |
| `p:<key>=<value>` | Set param, e.g. `p:alt=0.4` |

## Mac bridge (UDP)

The Mac runs `tools/robolink_bridge.py`, which advertises Bonjour service `_robolink._udp` on port 47800. The app finds it and sends one JSON object per datagram:

```json
{"ts": 1765700000123, "dev": "StampFly-1A2B", "type": "telem|log|event|cmd", ...}
```

- `telem`: `{"data": {"alt": "0.312", ...}}`
- `log`: `{"level": "W", "text": "auto land: link lost"}` (from the device)
- `event`: `{"text": "connected"}` (from the app)
- `cmd`: `{"text": "c:takeoff"}` (what the app sent)

The bridge appends them to `logs/robolink-YYYY-MM-DD.jsonl`. It is read-only: nothing flows from the Mac to the device.
