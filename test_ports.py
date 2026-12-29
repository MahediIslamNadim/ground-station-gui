#!/usr/bin/env python3
"""Cross-platform serial port discovery and connection diagnostic utility."""

import argparse
from typing import Optional, Sequence

import serial
import serial.tools.list_ports


def scan_ports(baud: int = 115200, timeout: float = 1.0) -> int:
    """List available serial ports and verify whether each can be opened."""
    print("=== Serial Port Test ===\n")
    print("1. Scanning serial ports...")
    ports = list(serial.tools.list_ports.comports())
    print(f"   Found {len(ports)} port(s):")

    for port in ports:
        print(f"   - {port.device}: {port.description}")

    if not ports:
        print("\n   No serial ports detected. Check USB cable and CH340/CP2102 drivers.")
        print("\n=== Done ===")
        return 0

    print(f"\n2. Testing detected port(s) at {baud} baud...")
    for port in ports:
        try:
            with serial.Serial(port.device, baud, timeout=timeout):
                print(f"   OK: {port.device} - Opened successfully")
        except serial.SerialException as exc:
            print(f"   SKIP: {port.device} - {exc}")

    print("\n3. Enter the verified port name in the NexCore Ground Station GUI.")
    print("\n=== Done ===")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Scan and test available serial ports.")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--timeout", type=float, default=1.0, help="Open timeout in seconds (default: 1.0)")
    args = parser.parse_args(argv)
    return scan_ports(baud=args.baud, timeout=args.timeout)


if __name__ == "__main__":
    raise SystemExit(main())
