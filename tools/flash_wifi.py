#!/usr/bin/env python3
"""Update the StampFly firmware over WiFi (firmware 1.0.3 and later; parked, same WiFi).

Opens the update window with the CLI (`ota`, TCP port 23), sends the image to port 3232 (a u32 size, little endian,
then the bytes), waits for the reboot and prints the new `version`. Anything wrong leaves the old firmware running.
Standard library only.

    python3 tools/flash_wifi.py --host 192.168.1.42            # stampfly/firmware/vehicle/build/stampfly_vehicle.bin
    python3 tools/flash_wifi.py --host 192.168.1.42 --bin other.bin
"""
import argparse
import os
import pathlib
import socket
import struct
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from pull_blackbox import Cli  # noqa: E402

DEFAULT_BIN = pathlib.Path(__file__).resolve().parent.parent / "stampfly/firmware/vehicle/build/stampfly_vehicle.bin"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default=os.environ.get("STAMPFLY_HOST"), help="the drone's IP address")
    parser.add_argument("--bin", type=pathlib.Path, default=DEFAULT_BIN)
    args = parser.parse_args()
    if not args.host:
        sys.exit("--host <the drone's IP> (or STAMPFLY_HOST)")
    image = args.bin.read_bytes()
    cli = Cli(args.host)
    answer = cli.run("ota", "OTA ", timeout=10)[-1]
    if not answer.startswith("OTA OPEN"):
        sys.exit(answer)
    cli.sock.close()
    print(f"sending {len(image)} bytes ({args.bin.name})...")
    with socket.create_connection((args.host, 3232), timeout=30) as s:
        s.sendall(struct.pack("<I", len(image)) + image)
        s.settimeout(120)   # the image check takes a few seconds
        reply = s.recv(256).decode(errors="replace").strip()
    print(reply)
    if not reply.startswith("ok"):
        sys.exit(1)
    for _ in range(30):   # the reboot and the WiFi join
        time.sleep(2)
        try:
            print(next(line for line in Cli(args.host).run("version", "build", timeout=10) if line.startswith(("StampFly", "build"))))
            return
        except (OSError, TimeoutError, StopIteration):
            continue
    sys.exit("no answer after the reboot: check it over USB")


if __name__ == "__main__":
    main()
