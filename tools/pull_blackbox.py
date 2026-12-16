#!/usr/bin/env python3
"""Pull StampFly black box flights over WiFi into logs/blackbox/ and decode them to CSV.

The drone must be on, parked, and on the same WiFi as the Mac (src/secrets.h). It keeps the last
~10 flights in flash, so this works any time later, e.g. after flying outdoors without WiFi.
Files go to logs/blackbox/vN/flight-NNNN.*, one folder per record format (the drone restarts its flight
numbers when the format changes). A flight already pulled (same bytes) is skipped; a different flight under a
number already taken (e.g. after the drone's flash was wiped) is kept as flight-NNNN-b, -c, ... Never overwrites.
Standard library only.

    python3 tools/pull_blackbox.py                 # from stampfly.local
    python3 tools/pull_blackbox.py --host 192.168.1.42
    python3 tools/pull_blackbox.py --decode FILE   # re-decode a saved .bin

Per flight: .bin (raw), .csv (25 Hz samples), -events.txt (log lines), and -fast.csv when the flight has a
fast tilt burst (2 s at 200 Hz from the first roll/pitch/yaw stick move: rates, angles, motors, sticks).
v3 adds every sensor: accelerometer (g), barometer (Pa, deg C, and baro_alt_m: height change from the
first sample, from pressure alone), raw bottom/front ToF in mm.
v5: the pilot network in shadow mode: nn_t, nn_r, nn_p, nn_y (its thrust and roll/pitch/yaw push, -1..1), nn_ok
(boot self-test), nn_us (forward pass time), and loop_max_us (slowest loop since the previous sample; > 2500 = a lost
timer tick). v4 had the (removed) height network: its nn_a is shown as nn_t.
v6: est_alt, est_vz (the second height estimate, firmware/src/height_est.cpp, not flown on), vz (the climb speed the PID
uses) and push_g (mean upward push since the previous sample, 1 = hover).
Format: firmware/src/blackbox.cpp.
"""
import argparse
import csv
import json
import pathlib
import struct
import sys
import urllib.request

OUT_DIR = pathlib.Path(__file__).resolve().parent.parent / "logs" / "blackbox"
HEADER = struct.Struct("<IHHHHIIII16s20s")
SAMPLE_V1 = struct.Struct("<IBBhhhhhhhhHBBBBbbbB")
SAMPLE_V2 = struct.Struct("<IBBhhhhhhhhHBBBBbbbBBb")  # v2: + below_cm, stick_r
SAMPLE_V3 = struct.Struct("<IBBhhhhhhhhHBBBBbbbBBbhhhHhHH")  # v3: + ax ay az, baro, baro_c, below_mm, front_mm
SAMPLE_V4 = struct.Struct("<IBBhhhhhhhhHBBBBbbbBBbhhhHhHHbBH")  # v4: + height network (shadow): nn_a, nn_ok, nn_us
SAMPLE_V5 = struct.Struct("<IBBhhhhhhhhHBBBBbbbBBbhhhHhHHbbbbHH")  # v5: pilot network 4 outputs, nn_us, loop_max_us
SAMPLE = struct.Struct("<IBBhhhhhhhhHBBBBbbbBBbhhhHhHHbbbbHHhhhh")  # v6: + est_alt, est_vz, vz, push
FAST_HDR = struct.Struct("<HHIII")  # header spare bytes: fast burst sample size, nominal Hz, count, t0 ms, t1 ms (0 before fw 0.4.4)
FAST = struct.Struct("<hhhhhBBBBbbbB")  # p q r (deg/s*10), roll pitch (deg*100), 4 motors, sticks x y r (*100), mode
FAST_COLUMNS = ["t", "mode", "p", "q", "r", "roll", "pitch", "m_fr", "m_fl", "m_rr", "m_rl", "stick_x", "stick_y", "stick_r"]
MAGIC = 0x42424653
MODES = {0: "INIT", 1: "CAL", 2: "FLY", 3: "PARK", 4: "LOG", 5: "LAND", 6: "FLIP"}
COLUMNS = ["t", "mode", "link", "undervolt", "roll", "pitch", "yaw", "p", "q", "r", "alt", "alt_ref", "vbat",
           "m_fr", "m_fl", "m_rr", "m_rl", "stick_x", "stick_y", "stick_z", "front_cm", "below_cm", "stick_r",
           "ax", "ay", "az", "baro_pa", "baro_c", "baro_alt_m", "below_mm", "front_mm", "nn_t", "nn_r", "nn_p", "nn_y",
           "nn_ok", "nn_us", "loop_max_us", "nn_on", "est_alt", "est_vz", "vz", "push_g"]


def decode(raw: bytes, stem: pathlib.Path) -> str:
    magic, version, sample_size, rate, flags, seq, n, ev_len, t0, fw, spare = HEADER.unpack_from(raw)
    fast_size, fast_rate, fast_n, fast_t0, fast_t1 = FAST_HDR.unpack_from(spare)
    # Real sample spacing: t0..t1 when recorded; before 0.4.4 only t0, at the measured ~165 Hz (loop ~330 Hz, not 400)
    fast_dt = ((fast_t1 - fast_t0) / 1000 / (fast_n - 1) if fast_t1 > fast_t0 and fast_n > 1
               else 1 / (fast_rate * 0.82) if fast_rate else 0.0)
    if not fast_t1 and fast_n:
        fast_t0 = fast_t0 + (fast_n - 1) * (1000 / fast_rate - 1000 * fast_dt)  # t0 was computed at the nominal rate
    fmt = {SAMPLE_V1.size: SAMPLE_V1, SAMPLE_V2.size: SAMPLE_V2, SAMPLE_V3.size: SAMPLE_V3, SAMPLE_V4.size: SAMPLE_V4, SAMPLE_V5.size: SAMPLE_V5, SAMPLE.size: SAMPLE}.get(sample_size)
    if magic != MAGIC or fmt is None:
        raise ValueError(f"{stem}: not a black box record (version {version})")
    with stem.with_suffix(".csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        p0 = None
        for i in range(n):
            v = fmt.unpack_from(raw, HEADER.size + i * fmt.size)
            (t, mode, fl, roll, pitch, yaw, p, q, r, alt, ref, mv, fr, fl_, rr, rl, sx, sy, sz, front) = v[:20]
            below, sr = (v[20], v[21] / 100) if fmt is not SAMPLE_V1 else ("", "")
            extra = [""] * 15
            if fmt in (SAMPLE_V3, SAMPLE_V4, SAMPLE_V5, SAMPLE):
                ax, ay, az, baro, baro_c, below_mm, front_mm = v[22:29]
                pa = 80000 + baro / 2 if baro else None
                if pa and p0 is None:
                    p0 = pa
                balt = f"{44330 * (1 - (pa / p0) ** 0.1903):.3f}" if pa else ""
                if fmt in (SAMPLE_V5, SAMPLE):
                    nn = [v[29] / 100, v[30] / 100, v[31] / 100, v[32] / 100, (fl >> 2) & 1, v[33], v[34]]
                elif fmt is SAMPLE_V4:
                    nn = [v[29] / 100, "", "", "", v[30], v[31], ""]
                else:
                    nn = [""] * 7
                extra = [ax / 1000, ay / 1000, az / 1000, pa or "", baro_c / 100, balt, below_mm, front_mm, *nn]
            w.writerow([f"{(t - t0) / 1000:.2f}", MODES.get(mode, mode), fl & 1, (fl >> 1) & 1,
                        roll / 100, pitch / 100, yaw / 100, p / 10, q / 10, r / 10, alt / 1000, ref / 1000,
                        mv / 1000, fr, fl_, rr, rl, sx / 100, sy / 100, sz / 100, front, below, sr, *extra,
                        (fl >> 3) & 1,  # nn_on (fw 0.7.0+): the pilot network was driving the motors
                        *([x / 1000 for x in v[35:39]] if fmt is SAMPLE else [""] * 4)])
    events = raw[HEADER.size + n * fmt.size:][:ev_len].decode("utf-8", "replace")
    # Event lines carry the drone's millis(); make them relative to the first sample like the CSV
    lines = []
    for line in events.splitlines():
        ms, _, text = line.partition(" ")
        lines.append(f"{(int(ms) - t0) / 1000:8.2f}  {text}" if ms.isdigit() else line)
    stem.with_name(stem.name + "-events.txt").write_text("\n".join(lines) + "\n")
    fast = ""
    if fast_n and fast_size == FAST.size:
        base = HEADER.size + n * fmt.size + ev_len
        with stem.with_name(stem.name + "-fast.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(FAST_COLUMNS)
            for i in range(fast_n):
                p_, q_, r_, roll, pitch, fr, fl_, rr, rl, sx, sy, sr, mode = FAST.unpack_from(raw, base + i * FAST.size)
                w.writerow([f"{(fast_t0 - t0) / 1000 + i * fast_dt:.4f}", MODES.get(mode, mode), p_ / 10, q_ / 10,
                            r_ / 10, roll / 100, pitch / 100, fr, fl_, rr, rl, sx / 100, sy / 100, sr / 100])
        fast = f", fast tilt burst {fast_n * fast_dt:.1f} s at {1 / fast_dt:.0f} Hz"
    cut = " (start cut: longer than the RAM ring)" if flags & 1 else ""
    return f"flight {seq}: {n / rate:.0f} s at {rate} Hz, fw {fw.rstrip(b'\0').decode()}{cut}{fast}"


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
        with urllib.request.urlopen(base + "/", timeout=10) as r:
            index = json.load(r)
    except Exception as e:  # noqa: BLE001 - one message for every way the drone can be unreachable
        sys.exit(f"cannot reach the drone at {base}: {e}\n(on, parked, same WiFi? 503 means it is flying or busy)")

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    flights = index.get("flights", [])
    print(f"drone fw {index.get('fw')}, {len(flights)} flights stored")
    for fl in sorted(flights, key=lambda f: f["seq"]):
        with urllib.request.urlopen(f"{base}/flight?seq={fl['seq']}", timeout=60) as r:
            raw = r.read()
        if len(raw) != fl["bytes"]:
            print(f"flight {fl['seq']}: short download ({len(raw)} of {fl['bytes']} bytes), skipped")
            continue
        version = HEADER.unpack_from(raw)[1]
        folder = OUT_DIR / f"v{version}"
        folder.mkdir(exist_ok=True)
        stem, suffix = None, ""
        for suffix in [""] + [f"-{c}" for c in "bcdefghijklmnopqrstuvwxyz"]:
            stem = folder / f"flight-{fl['seq']:04d}{suffix}"
            if not stem.with_suffix(".bin").exists() or stem.with_suffix(".bin").read_bytes() == raw:
                break
        if stem.with_suffix(".bin").exists():
            continue  # already pulled
        stem.with_suffix(".bin").write_bytes(raw)
        print(decode(raw, stem), "->", stem.with_suffix(".csv").relative_to(OUT_DIR.parent.parent))


if __name__ == "__main__":
    main()
