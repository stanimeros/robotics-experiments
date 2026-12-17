#!/usr/bin/env python3
"""Pull StampFly black box flights over WiFi into logs/blackbox/ and decode them to CSV.

The drone must be on, parked, and on the same WiFi as the Mac (stampfly/firmware/vehicle: CLI `wifi ssid/pass`, or
the untracked components/sf_comm/secrets.h). It keeps its last 12 flights (about 3 minutes each) in flash, so this
works any time later, e.g. after flying outdoors without WiFi. Firmware 1.0 and later (stampfly/, black box format
v11: stampfly/firmware/vehicle/components/sf_blackbox/blackbox.cpp). Flights of the firmware before 1.0 were
decoded when they were pulled (logs/blackbox/v10 and older).

Files go to logs/blackbox/v11/flight-NNNN.*: .bin (raw), .csv (25 Hz samples), -events.txt (log lines). A flight
already pulled (same bytes) is skipped; a different flight under a number already taken is kept as flight-NNNN-b,
-c, ... Never overwrites. A flight that lost power before landing has no number: it is kept as lost-<slot>-<hash>.
Standard library only.

    python3 tools/pull_blackbox.py                 # from stampfly.local
    python3 tools/pull_blackbox.py --host 192.168.1.42
    python3 tools/pull_blackbox.py --decode FILE   # re-decode a saved .bin

Columns: t (s since arming); state (firmware FlightState) and mode (PARK / FLY / LAND, as before 1.0); alt, alt_ref
(m, height above whatever is below, and its target); below_mm, front_mm (raw ToF); baro_alt_m (barometric height,
floor zero); surface_m (sum of the height shifts made at furniture edges); vz (climb speed), vx, vy (speed forward,
right, m/s); roll, pitch, yaw (deg); p, q, r (deg/s); az (specific force on body z, m/s^2, about -9.8 hovering);
m_fr, m_rr, m_rl, m_fl (motor duty 0..1); stick_x, stick_y, stick_z, stick_r (app sticks -1..1); flow_dx, flow_dy,
flow_q (floor sensor counts, quality); vbat (V); tof_ok, link, front_ok (0/1).
"""
import argparse
import csv
import hashlib
import json
import pathlib
import struct
import sys
import urllib.request

OUT_DIR = pathlib.Path(__file__).resolve().parent.parent / "logs" / "blackbox" / "v11"
HEADER = struct.Struct("<4sHHHHIIIII16s16s")
DATA_START = 256
SAMPLE = struct.Struct("<IBBhhhhhhhhhhhhhhhhBBBBbbbbhhBH")
STATES = ["INIT", "IDLE_GROUND", "IDLE_HELD", "ARMED_GROUND", "TAKEOFF", "FLYING", "LANDING", "FLIP"]
MODE_OF = {"INIT": "INIT", "IDLE_GROUND": "PARK", "IDLE_HELD": "PARK", "LANDING": "LAND"}
COLUMNS = ["t", "state", "mode", "alt", "alt_ref", "below_mm", "front_mm", "baro_alt_m", "surface_m", "vz", "vx", "vy",
           "roll", "pitch", "yaw", "p", "q", "r", "az", "m_fr", "m_rr", "m_rl", "m_fl",
           "stick_x", "stick_y", "stick_z", "stick_r", "flow_dx", "flow_dy", "flow_q", "vbat", "tof_ok", "link", "front_ok"]
assert SAMPLE.size == 53, "must match Sample in blackbox.cpp"


def decode(raw: bytes, stem: pathlib.Path) -> str:
    """Write stem.csv and stem-events.txt from one flight slot; returns a one-line summary."""
    magic, version, sample_bytes, hz, _, flight, n_samples, n_events, data_bytes, heap, fw, _ = HEADER.unpack_from(raw)
    finished = magic == b"SFBB" and data_bytes != 0xFFFFFFFF
    if finished and (version != 11 or sample_bytes != SAMPLE.size):
        raise ValueError(f"format v{version} with {sample_bytes}-byte samples: this tool reads v11 / {SAMPLE.size}")
    if not finished:  # lost power before landing: samples up to the first erased bytes, no events
        n_samples, n_events, hz = (len(raw) - DATA_START) // SAMPLE.size, 0, 25
    rows, pos = [], DATA_START
    for _ in range(n_samples):
        if pos + SAMPLE.size > len(raw):
            break
        v = SAMPLE.unpack_from(raw, pos)
        pos += SAMPLE.size
        if not finished and v[0] == 0xFFFFFFFF:
            break
        (t_ms, state, flags, alt, ref, below, front, baro, surface, vz, vx, vy, roll, pitch, yaw, p, q, r, az,
         m1, m2, m3, m4, sx, sy, sz, sr, fdx, fdy, fq, vbat) = v
        name = STATES[state] if state < len(STATES) else str(state)
        rows.append([t_ms / 1000, name, MODE_OF.get(name, "FLY"), alt / 1000, ref / 1000, below, front, baro / 1000,
                     surface / 1000, vz / 1000, vx / 1000, vy / 1000, roll / 100, pitch / 100, yaw / 100,
                     p / 10, q / 10, r / 10, az / 100, m1 / 250, m2 / 250, m3 / 250, m4 / 250,
                     sx / 100, sy / 100, sz / 100, sr / 100, fdx, fdy, fq, vbat / 1000,
                     flags & 1, flags >> 1 & 1, flags >> 2 & 1])
    with open(stem.with_suffix(".csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows(rows)
    events = []
    for _ in range(n_events):
        if pos + 5 > len(raw):
            break
        t_ms, length = struct.unpack_from("<IB", raw, pos)
        events.append(f"{t_ms / 1000:8.2f}  {raw[pos + 5:pos + 5 + length].decode('utf-8', 'replace')}")
        pos += 5 + length
    stem.with_name(stem.name + "-events.txt").write_text("\n".join(events) + "\n")
    seconds = rows[-1][0] if rows else 0.0
    what = f"flight {flight}" if finished else "flight without a header (lost power?)"
    return f"{what}: {seconds:.0f} s at {hz} Hz, {len(events)} events, fw {fw.rstrip(b'\0').decode() if finished else '?'}" + \
           (f", {heap // 1024} KB free memory" if finished and heap else "") + f" -> {stem.with_suffix('.csv')}"


def free_stem(name: str, raw: bytes) -> pathlib.Path | None:
    """Where to keep this flight: None if it is already there (same bytes), else a name not taken yet."""
    for suffix in [""] + [f"-{c}" for c in "bcdefghijklmnopqrstuvwxyz"]:
        stem = OUT_DIR / f"{name}{suffix}"
        if not stem.with_suffix(".bin").exists():
            return stem
        if stem.with_suffix(".bin").read_bytes() == raw:
            return None
    raise RuntimeError(f"too many different flights named {name}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="stampfly.local")
    parser.add_argument("--decode", type=pathlib.Path, help="decode a saved .bin instead of downloading")
    args = parser.parse_args()
    if args.decode:
        print(decode(args.decode.read_bytes(), args.decode.with_suffix("")))
        return
    base = f"http://{args.host}"
    try:
        listing = json.load(urllib.request.urlopen(f"{base}/bb", timeout=10))
    except OSError as e:
        sys.exit(f"cannot reach the drone at {base}: {e}\n(on, parked, same WiFi? --host <ip> if stampfly.local is not found)")
    flights = sorted(listing["flights"], key=lambda f: (f["n"] == 0, f["n"]))
    print(f"drone fw {listing['fw']}, {len(flights)} flights stored")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for f in flights:
        raw = urllib.request.urlopen(f"{base}/bb/{f['slot']}", timeout=30).read()
        name = f"flight-{f['n']:04d}" if f["n"] else f"lost-{f['slot']}-{hashlib.sha1(raw).hexdigest()[:6]}"
        stem = free_stem(name, raw)
        if stem is None:
            continue
        stem.with_suffix(".bin").write_bytes(raw)
        print(decode(raw, stem))


if __name__ == "__main__":
    main()
