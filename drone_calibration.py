#!/usr/bin/env python3
"""NexCore Ground Station launcher.

ESP8266 Flight Controller GUI with MAVLink telemetry and sensor calibration.

Usage:
    python drone_calibration.py
    python -m nexcore_ground_station
    ground-station  (after pip install)
"""

from pathlib import Path
import sys

_SRC_DIR = str(Path(__file__).resolve().parent / "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from nexcore_ground_station import main  # noqa: E402

if __name__ == "__main__":
    main()
