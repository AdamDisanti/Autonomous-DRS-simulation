"""Run the mock ESP32 on its own, sending real telemetry frames over UDP or a serial port.

    python scripts/mock_esp32.py --udp 127.0.0.1:5005      # then pick "Wi-Fi (UDP)" in the pit wall
    python scripts/mock_esp32.py --serial /dev/cu.usbserial-0001 --baud 921600

Uses the same frames, mock and MoTeC replay as the dashboard's built-in "Mock ESP32" source, but over a
real transport, so the laptop's UDP/serial receive path can be exercised without the car or the board.
SIMULATION ONLY: frames carry the SIMULATED flag.
"""
from __future__ import annotations

import argparse
import socket
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))

from active_aero_sim.scenario import load_config  # noqa: E402
from pitwall.mock_esp32 import TICK_MS, MockEsp32, default_source  # noqa: E402
from pitwall.protocol import cobs_encode  # noqa: E402
from pitwall.service import CAR_DATA  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    dest = ap.add_mutually_exclusive_group(required=True)
    dest.add_argument("--udp", metavar="HOST:PORT")
    dest.add_argument("--serial", metavar="PORT", help="any pyserial port/URL")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--config", default="simulation_example_only.json")
    args = ap.parse_args()

    mock = MockEsp32(load_config(args.config), default_source(CAR_DATA))
    if args.udp:
        host, port = args.udp.rsplit(":", 1)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        send = lambda data: sock.sendto(data, (host, int(port)))  # noqa: E731
    else:
        import serial

        ser = serial.serial_for_url(args.serial, baudrate=args.baud)
        send = lambda data: ser.write(cobs_encode(data) + b"\x00")  # noqa: E731
    print(f"mock ESP32 replaying {mock.source.label} -> {args.udp or args.serial}  (Ctrl+C to stop)", flush=True)

    start, sent = time.monotonic(), 0
    try:
        while True:
            for data in mock.tick():
                send(data)
                sent += 1
            lag = start + mock.t_ms / 1000.0 - time.monotonic()  # keep ESP32 time locked to wall time
            if lag > 0:
                time.sleep(lag)
            if sent and sent % 500 == 0 and mock.ticks % 4 == 0:
                print(f"  {sent} frames, replay t = {mock.replay_t:.1f} s", flush=True)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
