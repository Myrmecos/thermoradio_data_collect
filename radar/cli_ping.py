"""
Quick UART sanity check for IWR1843 XDS110 Application/User UART.

Usage:
  python radar/cli_ping.py COM8
  python radar/cli_ping.py COM8 --baud 115200
"""
from __future__ import annotations

import argparse
import sys
import time

import serial
import serial.tools.list_ports as lp


def main() -> int:
    p = argparse.ArgumentParser(description="Ping mmWave demo CLI over UART")
    p.add_argument("port", nargs="?", default="COM8")
    p.add_argument("--baud", type=int, default=115200)
    args = p.parse_args()

    print("Available ports:")
    for port in lp.comports():
        mark = " <<<" if port.device.upper() == args.port.upper() else ""
        print(f"  {port.device}: {port.description}{mark}")

    print(f"\nOpening {args.port} @ {args.baud} ...")
    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    time.sleep(0.3)
    try:
        n = ser.in_waiting
        if n:
            boot = ser.read(n)
            print(f"Buffered on open: {boot!r}")
        else:
            print("Buffered on open: (empty)")

        for cmd in (b"sensorStop\r\n", b"version\r\n"):
            ser.reset_input_buffer()
            print(f"TX {cmd!r}")
            ser.write(cmd)
            ser.flush()
            time.sleep(1.0)
            resp = ser.read(4096)
            print(f"RX {resp!r}")
            # Echo-only (same bytes as TX) is NOT success — demo must reply Done.
            if b"done" in resp.lower():
                print("OK — mmWave demo replied Done.")
                return 0
            if resp and resp.strip() in (cmd.strip(), cmd.replace(b"\r\n", b"\n").strip()):
                print("NOTE — echo only, no Done (demo may not be running).")
        print(
            "FAIL — no Done from demo. Power-cycle IWR1843BOOST and ensure "
            "mmWave SDK demo firmware is flashed/running."
        )
        return 1
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
