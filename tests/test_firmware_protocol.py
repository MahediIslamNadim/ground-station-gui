"""Headless unit tests for ESP8266 binary blackbox parser and serial command builder."""

from __future__ import annotations

import importlib.util
import math
import sys
import unittest
from pathlib import Path

_PKG_DIR = Path(__file__).resolve().parents[1] / "src" / "nexcore_ground_station"


def _load_protocol():
    module_path = _PKG_DIR / "firmware_protocol.py"
    spec = importlib.util.spec_from_file_location("firmware_protocol", module_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules["firmware_protocol"] = module
    spec.loader.exec_module(module)
    return module


_fp = _load_protocol()


class TestBinaryLogParser(unittest.TestCase):
    def test_roundtrip_and_noise_resynchronization(self) -> None:
        rec1 = _fp.BinaryLogRecord(
            timestamp_ms=12345,
            accel_g=(0.012, -0.034, 1.002),
            gyro_rad_s=(0.1, -0.2, 0.05),
            mag=(0.0, 0.0, 1.0),
            attitude_rad=(0.05, -0.03, 1.25),
            rc_channels=(1500, 1500, 1250, 1500, 1000, 1500, 1500, 1500),
            motors=(1200, 1220, 1240, 1260),
            battery_voltage=4.12,
            battery_current=1.35,
        )
        rec2 = _fp.BinaryLogRecord(
            timestamp_ms=12365,
            accel_g=(0.0, 0.0, 1.0),
            gyro_rad_s=(0.0, 0.0, 0.0),
            mag=(0.0, 0.0, 1.0),
            attitude_rad=(0.0, 0.0, 0.0),
            rc_channels=(1500, 1500, 1000, 1500, 1000, 1500, 1500, 1500),
            motors=(1000, 1000, 1000, 1000),
            battery_voltage=4.11,
            battery_current=0.20,
        )

        f1 = _fp.encode_binary_log_frame(rec1)
        f2 = _fp.encode_binary_log_frame(rec2)
        self.assertEqual(len(f1), _fp.BINARY_LOG_FRAME_SIZE)

        # Corrupt a frame's checksum and surround valid frames with random noise
        bad_frame = bytearray(f1)
        bad_frame[-1] ^= 0xFF
        stream = b"\x00\xff\x12" + f1 + bytes(bad_frame) + b"NOISE" + f2 + b"\xa3\x95"

        decoded, skipped = _fp.parse_binary_log_stream(stream)
        self.assertEqual(len(decoded), 2)
        self.assertGreater(skipped, 0)
        self.assertEqual(decoded[0].timestamp_ms, 12345)
        self.assertAlmostEqual(decoded[0].battery_voltage, 4.12, places=2)
        self.assertEqual(decoded[0].motors, (1200, 1220, 1240, 1260))
        self.assertEqual(decoded[1].timestamp_ms, 12365)

    def test_rejects_nan_attitude_frame(self) -> None:
        nan_rec = _fp.BinaryLogRecord(
            timestamp_ms=999,
            accel_g=(0.0, 0.0, 1.0),
            gyro_rad_s=(0.0, 0.0, 0.0),
            mag=(0.0, 0.0, 1.0),
            attitude_rad=(math.nan, 0.0, 0.0),
            rc_channels=(1500,) * 8,
            motors=(1000, 1000, 1000, 1000),
            battery_voltage=3.9,
            battery_current=0.5,
        )
        raw = _fp.encode_binary_log_frame(nan_rec)
        decoded, skipped = _fp.parse_binary_log_stream(raw)
        self.assertEqual(decoded, [])
        self.assertEqual(skipped, len(raw))


class TestSafeSerialCommands(unittest.TestCase):
    def test_set_pid_validation(self) -> None:
        cmd = _fp.build_set_pid_command("rate_roll", 1.25, 0.05, 0.015)
        self.assertEqual(cmd, "SET_PID rate_roll 1.2500 0.0500 0.0150")
        with self.assertRaises(ValueError):
            _fp.build_set_pid_command("invalid_axis", 1.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            _fp.build_set_pid_command("rate_roll", -0.1, 0.0, 0.0)
        with self.assertRaises(ValueError):
            _fp.build_set_pid_command("rate_roll", math.inf, 0.0, 0.0)

    def test_motor_beta_and_mode_validation(self) -> None:
        self.assertEqual(_fp.build_motor_test_command([1000, 1150, 1200, 1100]), "MOTOR 1000 1150 1200 1100")
        with self.assertRaises(ValueError):
            _fp.build_motor_test_command([1000, 2500, 1000, 1000])
        with self.assertRaises(ValueError):
            _fp.build_motor_test_command([1000, 1000])

        self.assertEqual(_fp.build_beta_command(0.1), "BETA 0.1000")
        with self.assertRaises(ValueError):
            _fp.build_beta_command(0.0)

        self.assertEqual(_fp.build_mode_command(0), "MODE 0")
        with self.assertRaises(ValueError):
            _fp.build_mode_command(9)

    def test_mavlink_payload_length_checks(self) -> None:
        self.assertFalse(_fp.check_mavlink_payload_length(36, 16))
        self.assertTrue(_fp.check_mavlink_payload_length(36, 17))
        self.assertFalse(_fp.check_mavlink_payload_length(1, 18))
        self.assertTrue(_fp.check_mavlink_payload_length(1, 19))


if __name__ == "__main__":
    unittest.main()
