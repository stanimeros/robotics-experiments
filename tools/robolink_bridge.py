#!/usr/bin/env python3
"""RoboLink Mac bridge: receives what the phone app sees from devices and appends it to logs/.

The app finds this bridge over Bonjour (_robolink._udp) and sends one JSON object per UDP datagram.
See docs/robolink-protocol.md. Standard library only.

    python3 tools/robolink_bridge.py            # log to logs/robolink-YYYY-MM-DD.jsonl
    python3 tools/robolink_bridge.py --quiet    # no console output (for background use)
"""
import argparse
import datetime as dt
import json
import pathlib
import signal
import socket
import subprocess
import sys

SERVICE_TYPE = "_robolink._udp"
DEFAULT_PORT = 47800
LOG_DIR = pathlib.Path(__file__).resolve().parent.parent / "logs"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--quiet", action="store_true", help="do not print telemetry and events")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))

    # Advertise over Bonjour with the dns-sd tool built into macOS
    advert = subprocess.Popen(
        ["dns-sd", "-R", "RoboLink Bridge", SERVICE_TYPE, "local", str(args.port)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    def stop(*_):
        advert.terminate()
        sys.exit(0)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    LOG_DIR.mkdir(exist_ok=True)
    print(f"RoboLink bridge on UDP {args.port}, advertising {SERVICE_TYPE}, logging to {LOG_DIR}/", flush=True)

    while True:
        data, (host, _) = sock.recvfrom(65535)
        try:
            msg = json.loads(data)
        except ValueError:
            continue
        msg["rx"] = dt.datetime.now().isoformat(timespec="milliseconds")
        msg["from"] = host
        path = LOG_DIR / f"robolink-{dt.date.today().isoformat()}.jsonl"
        with path.open("a") as f:
            f.write(json.dumps(msg, separators=(",", ":")) + "\n")
        if not args.quiet and msg.get("type") != "telem":
            print(f"{msg['rx'][11:]} {msg.get('dev', '?'):>14} {msg.get('type'):5} "
                  f"{msg.get('level', '')} {msg.get('text', '')}", flush=True)


if __name__ == "__main__":
    main()
