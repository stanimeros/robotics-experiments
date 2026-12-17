#!/usr/bin/env python3
"""Pull StampFly black box flights over WiFi (the drone's CLI, TCP port 23) into logs/blackbox/ and decode them to CSV.

The drone must be on, parked, and on the same WiFi as the Mac (stampfly/firmware/vehicle: CLI `wifi ssid/pass`, or
the untracked components/sf_comm/secrets.h). It keeps its last 12 flights (about 3 minutes each) in flash, so this
works any time later, e.g. after flying outdoors without WiFi. Firmware 1.0.3 and later read over the CLI (`bb`,
`bb get <slot>`; 1.0.0-1.0.2 had a web server that never started on battery). Format (stampfly/, black box format
v12: stampfly/firmware/vehicle/components/sf_blackbox/blackbox.cpp); 1.0.0's v11 is still read (--decode). Flights
of the firmware before 1.0 were decoded when they were pulled (logs/blackbox/v10 and older).

Files go to logs/blackbox/v12/flight-NNNN.*: .bin (raw), .csv (25 Hz samples), -events.txt (log lines). A flight
already pulled (same bytes) is skipped; a different flight under a number already taken is kept as flight-NNNN-b,
-c, ... Never overwrites. A flight that lost power before landing is kept as flight-NNNN-lost (v12 knows its
number) or lost-<slot>-<hash>.
Standard library only.

    python3 tools/pull_blackbox.py --host 192.168.1.42   # the drone's address (or STAMPFLY_HOST)
    python3 tools/pull_blackbox.py --decode FILE   # re-decode a saved .bin

Columns: t (s since arming); state (firmware FlightState) and mode (PARK / FLY / LAND, as before 1.0); alt, alt_ref
(m, height above whatever is below, and its target); below_mm, front_mm (raw ToF); baro_alt_m (barometric height,
floor zero); surface_m (sum of the height shifts made at furniture edges); vz (climb speed), vx, vy (speed forward,
right, m/s); roll, pitch, yaw (deg); p, q, r (deg/s); az (specific force on body z, m/s^2, about -9.8 hovering);
m_fr, m_rr, m_rl, m_fl (motor duty 0..1); stick_x, stick_y, stick_z, stick_r (app sticks -1..1); flow_dx, flow_dy,
flow_q (floor sensor counts, quality); vbat (V); tof_ok, link, front_ok (0/1); v12 only: ctrl_period_ms,
ctrl_busy_ms, imu_period_ms (the longest ControlTask / ImuTask loop interval and ControlTask busy time in the 40-80
ms before the sample: 2.5 ms is normal, above 5 ms is a stall).
"""
import argparse
import csv
import base64
import hashlib
import os
import pathlib
import re
import socket
import struct
import sys
import time

OUT_DIR = pathlib.Path(__file__).resolve().parent.parent / "logs" / "blackbox" / "v12"
HEADER = struct.Struct("<4sHHHHIIIII16s16s")
DATA_START = 256
SAMPLE_V11 = struct.Struct("<IBBhhhhhhhhhhhhhhhhBBBBbbbbhhBH")
SAMPLE = struct.Struct("<IBBhhhhhhhhhhhhhhhhBBBBbbbbhhBHHHH")   # v12: + ctrl_period, ctrl_busy, imu_period (0.1 ms)
STATES = ["INIT", "IDLE_GROUND", "IDLE_HELD", "ARMED_GROUND", "TAKEOFF", "FLYING", "LANDING", "FLIP"]
MODE_OF = {"INIT": "INIT", "IDLE_GROUND": "PARK", "IDLE_HELD": "PARK", "LANDING": "LAND"}
COLUMNS = ["t", "state", "mode", "alt", "alt_ref", "below_mm", "front_mm", "baro_alt_m", "surface_m", "vz", "vx", "vy",
           "roll", "pitch", "yaw", "p", "q", "r", "az", "m_fr", "m_rr", "m_rl", "m_fl",
           "stick_x", "stick_y", "stick_z", "stick_r", "flow_dx", "flow_dy", "flow_q", "vbat", "tof_ok", "link", "front_ok",
           "ctrl_period_ms", "ctrl_busy_ms", "imu_period_ms"]
assert SAMPLE_V11.size == 53 and SAMPLE.size == 59, "must match Sample in blackbox.cpp"


def decode(raw: bytes, stem: pathlib.Path) -> str:
    """Write stem.csv and stem-events.txt from one flight slot; returns a one-line summary."""
    magic, version, sample_bytes, hz, _, flight, n_samples, n_events, data_bytes, heap, fw, _ = HEADER.unpack_from(raw)
    finished = magic == b"SFBB" and data_bytes != 0xFFFFFFFF
    if magic == b"SFBB" and (version, sample_bytes) not in ((11, 53), (12, 59)):
        raise ValueError(f"format v{version} with {sample_bytes}-byte samples: this tool reads v11 / 53 and v12 / 59")
    if magic != b"SFBB":
        version = 11   # v11 without a header (lost power); v12 always has its fixed part
    sample = SAMPLE if version == 12 else SAMPLE_V11
    if not finished:  # lost power before landing: samples up to the first erased bytes, no events
        n_samples, n_events, hz = (len(raw) - DATA_START) // sample.size, 0, 25
    rows, pos = [], DATA_START
    for _ in range(n_samples):
        if pos + sample.size > len(raw):
            break
        v = sample.unpack_from(raw, pos)
        pos += sample.size
        if not finished and v[0] == 0xFFFFFFFF:
            break
        (t_ms, state, flags, alt, ref, below, front, baro, surface, vz, vx, vy, roll, pitch, yaw, p, q, r, az,
         m1, m2, m3, m4, sx, sy, sz, sr, fdx, fdy, fq, vbat) = v[:31]
        loop = [x / 10 for x in v[31:]] if version == 12 else ["", "", ""]
        name = STATES[state] if state < len(STATES) else str(state)
        rows.append([t_ms / 1000, name, MODE_OF.get(name, "FLY"), alt / 1000, ref / 1000, below, front, baro / 1000,
                     surface / 1000, vz / 1000, vx / 1000, vy / 1000, roll / 100, pitch / 100, yaw / 100,
                     p / 10, q / 10, r / 10, az / 100, m1 / 250, m2 / 250, m3 / 250, m4 / 250,
                     sx / 100, sy / 100, sz / 100, sr / 100, fdx, fdy, fq, vbat / 1000,
                     flags & 1, flags >> 1 & 1, flags >> 2 & 1] + loop)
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
    what = f"flight {flight}" if finished else f"flight {flight if magic == b'SFBB' else '?'}, not finished (lost power?)"
    worst = max((max(row[-3], row[-1]) for row in rows if row[-3] != ""), default=None)
    return f"{what}: {seconds:.0f} s at {hz} Hz, {len(events)} events, fw {fw.rstrip(b'\0').decode() if magic == b'SFBB' else '?'}" + \
           (f", {heap // 1024} KB free memory" if finished and heap else "") + \
           (f", loop max {worst:.1f} ms (control/IMU; 2.5 normal)" if worst is not None else "") + f" -> {stem.with_suffix('.csv')}"


def free_stem(name: str, raw: bytes) -> pathlib.Path | None:
    """Where to keep this flight: None if it is already there (same bytes), else a name not taken yet."""
    for suffix in [""] + [f"-{c}" for c in "bcdefghijklmnopqrstuvwxyz"]:
        stem = OUT_DIR / f"{name}{suffix}"
        if not stem.with_suffix(".bin").exists():
            return stem
        if stem.with_suffix(".bin").read_bytes() == raw:
            return None
    raise RuntimeError(f"too many different flights named {name}")


class Cli:
    """The drone's CLI over TCP port 23: one command, its output lines (colour codes and prompts removed)."""

    def __init__(self, host: str):
        self.sock = socket.create_connection((host, 23), timeout=10)
        self.buf = b""
        time.sleep(0.5)
        self.sock.settimeout(0.5)
        try:
            self.sock.recv(65536)   # the greeting
        except socket.timeout:
            pass

    def run(self, command: str, until: str, timeout: float = 120.0) -> list[str]:
        """Send command, return the lines up to (and with) the first one starting with until."""
        self.sock.sendall((command + "\r\n").encode())
        lines, end = [], time.time() + timeout
        while time.time() < end:
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = re.sub(r"\x1b\[[0-9;]*m", "", raw.decode("utf-8", "replace")).replace("stampfly> ", "").strip()
                lines.append(line)
                if line.startswith(until):
                    return lines
            try:
                data = self.sock.recv(65536)
            except socket.timeout:
                continue
            if not data:
                break
            self.buf += data
        raise TimeoutError(f"no '{until}' after '{command}'")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default=os.environ.get("STAMPFLY_HOST"), help="the drone's IP address")
    parser.add_argument("--decode", type=pathlib.Path, help="decode a saved .bin instead of downloading")
    args = parser.parse_args()
    if args.decode:
        print(decode(args.decode.read_bytes(), args.decode.with_suffix("")))
        return
    if not args.host:
        sys.exit("--host <the drone's IP> (or STAMPFLY_HOST): shown at boot on USB, or by your router")
    try:
        cli = Cli(args.host)
        status = cli.run("bb", "flights :", timeout=20)
    except OSError as e:
        sys.exit(f"cannot reach the drone's CLI at {args.host}:23: {e} (on, parked, same WiFi?)")
    print("\n".join(line for line in status if line.startswith(("recorder", "flights"))))
    flights = []
    for line in status:
        m = re.match(r"slot\s+(\d+): flight (\d+), (\d+) bytes, (finished|not finished)", line)
        if m:
            flights.append({"slot": int(m[1]), "n": int(m[2]), "bytes": int(m[3]), "finished": m[4] == "finished"})
    flights.sort(key=lambda f: (f["n"] == 0, f["n"]))
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    for f in flights:
        lines = cli.run(f"bb get {f['slot']}", "BB END", timeout=300)
        start = next(i for i, line in enumerate(lines) if line.startswith("BB ") and not line.startswith("BB END"))
        raw = base64.b64decode("".join(lines[start + 1:-1]))
        if len(raw) != f["bytes"]:
            print(f"slot {f['slot']}: got {len(raw)} of {f['bytes']} bytes, skipped (try again)")
            continue
        if f["n"]:
            name = f"flight-{f['n']:04d}" + ("" if f.get("finished", True) else "-lost")
        else:
            name = f"lost-{f['slot']}-{hashlib.sha1(raw).hexdigest()[:6]}"
        stem = free_stem(name, raw)
        if stem is None:
            continue
        stem.with_suffix(".bin").write_bytes(raw)
        print(decode(raw, stem))


if __name__ == "__main__":
    main()
