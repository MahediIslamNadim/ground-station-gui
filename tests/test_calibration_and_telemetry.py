"""Unit tests for headless sensor calibration and telemetry blackbox analysis."""

from __future__ import annotations

import importlib.util
import math
import sys
import tempfile
import unittest
from pathlib import Path

_PKG_DIR = Path(__file__).resolve().parents[1] / "src" / "nexcore_ground_station"


def _load_submodule(name: str):
    """Load a headless submodule directly so tests run even without tkinter."""
    module_path = _PKG_DIR / f"{name}.py"
    spec = importlib.util.spec_from_file_location(name, module_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


_cal = _load_submodule("calibration")
_tlog = _load_submodule("telemetry_log")

CalibrationProfile = _cal.CalibrationProfile
calibrate_accel_6pos = _cal.calibrate_accel_6pos
calibrate_gyro_bias = _cal.calibrate_gyro_bias
calibrate_mag_minmax = _cal.calibrate_mag_minmax

TelemetrySample = _tlog.TelemetrySample
analyze_flight_log = _tlog.analyze_flight_log
read_telemetry_csv = _tlog.read_telemetry_csv
write_telemetry_csv = _tlog.write_telemetry_csv


class TestSensorCalibration(unittest.TestCase):
    def test_accel_6pos_recovers_exact_offset_and_scale(self) -> None:
        true_offset = (0.04, -0.06, 0.08)
        true_scale = (1.05, 0.96, 1.02)

        def raw(gx: float, gy: float, gz: float) -> tuple[float, float, float]:
            return (
                gx / true_scale[0] + true_offset[0],
                gy / true_scale[1] + true_offset[1],
                gz / true_scale[2] + true_offset[2],
            )

        res = calibrate_accel_6pos(
            pos_x=raw(1.0, 0.0, 0.0),
            neg_x=raw(-1.0, 0.0, 0.0),
            pos_y=raw(0.0, 1.0, 0.0),
            neg_y=raw(0.0, -1.0, 0.0),
            pos_z=raw(0.0, 0.0, 1.0),
            neg_z=raw(0.0, 0.0, -1.0),
        )
        self.assertTrue(res.passed)
        self.assertLess(res.rms_residual_g, 1e-6)
        for i in range(3):
            self.assertAlmostEqual(res.offset[i], true_offset[i], places=5)
            self.assertAlmostEqual(res.scale[i], true_scale[i], places=5)

    def test_accel_6pos_rejects_inverted_axis(self) -> None:
        with self.assertRaises(ValueError):
            calibrate_accel_6pos(
                pos_x=(-1.0, 0.0, 0.0),
                neg_x=(1.0, 0.0, 0.0),
                pos_y=(0.0, 1.0, 0.0),
                neg_y=(0.0, -1.0, 0.0),
                pos_z=(0.0, 0.0, 1.0),
                neg_z=(0.0, 0.0, -1.0),
            )

    def test_gyro_bias_passes_when_stationary_and_fails_on_motion(self) -> None:
        stationary = [(1.5 + (i % 2) * 0.02, -0.8, 0.3) for i in range(30)]
        res = calibrate_gyro_bias(stationary, max_stddev=0.5)
        self.assertTrue(res.passed)
        self.assertAlmostEqual(res.bias[0], 1.51, places=2)
        self.assertAlmostEqual(res.bias[1], -0.8, places=4)

        noisy = [(0.0 if i % 2 == 0 else 15.0, 0.0, 0.0) for i in range(30)]
        noisy_res = calibrate_gyro_bias(noisy, max_stddev=1.0)
        self.assertFalse(noisy_res.passed)

    def test_mag_minmax_recovers_hard_and_soft_iron_and_profile_roundtrip(self) -> None:
        samples = []
        for i in range(36):
            theta = (2.0 * math.pi * i) / 36.0
            samples.append(
                (
                    12.0 + 40.0 * math.cos(theta),
                    -8.0 + 20.0 * math.sin(theta),
                    5.0 + 30.0 * math.sin(2.0 * theta),
                )
            )
        res = calibrate_mag_minmax(samples)
        self.assertAlmostEqual(res.offset[0], 12.0, places=2)
        self.assertAlmostEqual(res.offset[1], -8.0, places=2)
        self.assertAlmostEqual(res.offset[2], 5.0, places=2)
        self.assertAlmostEqual(res.scale[1] / res.scale[0], 2.0, places=2)

        profile = CalibrationProfile(mag_offset=res.offset, mag_scale=res.scale)
        restored = CalibrationProfile.from_dict(profile.to_dict())
        self.assertEqual(restored, profile)


class TestTelemetryLog(unittest.TestCase):
    def test_csv_roundtrip_and_safety_diagnostics(self) -> None:
        samples = [
            TelemetrySample(1000, 2.0, -1.5, 90.0, 1.02, 4.10, armed=True, failsafe=False),
            TelemetrySample(1100, -18.5, 12.0, 95.0, 1.35, 3.85, armed=True, failsafe=False),
            TelemetrySample(1900, 4.0, 3.0, 100.0, 4.40, 3.22, armed=True, failsafe=True),
            TelemetrySample(2000, 1.0, 0.5, 100.0, 1.00, 3.25, armed=False, failsafe=True),
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = Path(tmpdir) / "flight_01.csv"
            written = write_telemetry_csv(csv_path, samples)
            self.assertEqual(written, 4)

            loaded = read_telemetry_csv(csv_path)
            self.assertEqual(len(loaded), 4)

        summary = analyze_flight_log(loaded)
        self.assertAlmostEqual(summary.duration_s, 1.0, places=3)
        self.assertAlmostEqual(summary.min_battery_v, 3.22, places=3)
        self.assertAlmostEqual(summary.max_roll_deg, 18.5, places=3)
        self.assertAlmostEqual(summary.peak_accel_g, 4.40, places=3)
        self.assertEqual(summary.failsafe_events, 1)
        self.assertEqual(summary.packet_gaps, 1)
        self.assertTrue(summary.low_battery_warning)
        self.assertTrue(summary.crash_detected)

    def test_malformed_csv_raises_value_error(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            bad_csv = Path(tmpdir) / "bad.csv"
            bad_csv.write_text("col_a,col_b\n1,2\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                read_telemetry_csv(bad_csv)


if __name__ == "__main__":
    unittest.main()
