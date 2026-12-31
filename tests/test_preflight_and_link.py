"""Headless unit tests for pre-arm safety validation and MAVLink link monitoring."""

from __future__ import annotations

import importlib.util
import math
import sys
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


_pf = _load_submodule("preflight")
_lm = _load_submodule("link_monitor")


class TestPreFlightValidator(unittest.TestCase):
    def test_nominal_snapshot_is_ready_to_arm(self) -> None:
        snap = _pf.PreFlightSnapshot(
            battery_voltage_v=4.05,
            battery_cells=1,
            roll_deg=1.5,
            pitch_deg=-2.0,
            accel_g=(0.02, -0.01, 0.99),
            gyro_dps=(0.3, -0.2, 0.1),
            rc_valid=True,
            rc_age_ms=40,
            throttle_us=1000,
            failsafe_active=False,
            flight_mode=_pf.MODE_STABILIZE,
            imu_calibrated=True,
        )
        report = _pf.run_preflight_checks(snap)
        self.assertTrue(report.ready_to_arm)
        self.assertEqual(report.blocking_failures, ())
        self.assertEqual(report.warnings, ())
        self.assertIn("READY", report.summary())

    def test_low_battery_warning_allows_arm_but_critical_blocks(self) -> None:
        warn_snap = _pf.PreFlightSnapshot(battery_voltage_v=3.40, battery_cells=1)
        warn_report = _pf.run_preflight_checks(warn_snap)
        self.assertTrue(warn_report.ready_to_arm)
        self.assertEqual(len(warn_report.warnings), 1)
        self.assertEqual(warn_report.warnings[0].name, "battery_voltage")

        crit_snap = _pf.PreFlightSnapshot(battery_voltage_v=9.40, battery_cells=3)
        crit_report = _pf.run_preflight_checks(crit_snap)
        self.assertFalse(crit_report.ready_to_arm)
        self.assertIn("battery_voltage", [c.name for c in crit_report.blocking_failures])

    def test_multiple_blocking_faults_are_reported(self) -> None:
        bad_snap = _pf.PreFlightSnapshot(
            battery_voltage_v=4.0,
            roll_deg=25.0,
            pitch_deg=0.0,
            accel_g=(0.0, 0.0, 1.5),
            gyro_dps=(0.0, 12.5, 0.0),
            rc_valid=True,
            rc_age_ms=750,
            throttle_us=1450,
            failsafe_active=True,
            flight_mode=_pf.MODE_RTL,
            gps_fix=2,
            gps_satellites=4,
            imu_calibrated=False,
        )
        report = _pf.run_preflight_checks(bad_snap)
        self.assertFalse(report.ready_to_arm)
        failed_names = {c.name for c in report.blocking_failures}
        self.assertEqual(
            failed_names,
            {
                "failsafe_clear",
                "rc_link",
                "throttle_low",
                "attitude_level",
                "imu_calibrated",
                "accel_gravity",
                "gyro_stationary",
                "gps_lock",
            },
        )
        self.assertIn("BLOCKED", report.summary())

    def test_rtl_passes_with_3d_gps_lock(self) -> None:
        snap = _pf.PreFlightSnapshot(
            battery_voltage_v=11.8,
            battery_cells=3,
            flight_mode=_pf.MODE_RTL,
            gps_fix=3,
            gps_satellites=9,
        )
        report = _pf.run_preflight_checks(snap)
        self.assertTrue(report.ready_to_arm)

    def test_validate_parameters_bounds_and_invariants(self) -> None:
        valid = {
            "RATE_ROLL_P": 1.2,
            "RC1_MIN": 1000,
            "RC1_MAX": 2000,
            "BATT_WARN_VOLT": 10.8,
            "BATT_CRIT_VOLT": 9.9,
            "MADGWICK_BETA": 0.05,
        }
        self.assertEqual(_pf.validate_parameters(valid, reject_unknown=True), [])

        invalid = {
            "RATE_ROLL_P": 9.0,          # out of [0, 5]
            "TELEM_RATE": 50.5,          # must be int
            "MADGWICK_BETA": math.nan,   # non-finite
            "BATT_WARN_VOLT": 10.0,
            "BATT_CRIT_VOLT": 10.5,      # crit >= warn
            "RC2_MIN": 1200,
            "RC2_MAX": 1800,
            "UNKNOWN_KEY": 1,
        }
        errs = _pf.validate_parameters(invalid, reject_unknown=True)
        self.assertEqual(len(errs), 5)


class TestLinkQualityMonitor(unittest.TestCase):
    def test_initial_state_is_disconnected(self) -> None:
        mon = _lm.LinkQualityMonitor()
        st = mon.stats(now_s=0.0)
        self.assertEqual(st.state, _lm.LinkState.DISCONNECTED)
        self.assertEqual(st.health_score, 0)
        self.assertIsNone(st.heartbeat_age_s)

    def test_healthy_stream_with_uint8_wraparound(self) -> None:
        mon = _lm.LinkQualityMonitor(warn_timeout_s=1.5, loss_timeout_s=3.0, rate_window_s=2.0)
        # Send 10 sequential packets across 253 -> 255 -> 0 -> 6 wraparound
        for idx in range(10):
            seq = (253 + idx) & 0xFF
            msgid = 0 if idx in (0, 5, 9) else 30
            mon.record_frame(msgid=msgid, seq=seq, timestamp_s=10.0 + idx * 0.1, rssi=190)

        st = mon.stats(now_s=11.0)
        self.assertEqual(st.state, _lm.LinkState.HEALTHY)
        self.assertEqual(st.packets_received, 10)
        self.assertEqual(st.packets_lost, 0)
        self.assertEqual(st.packet_loss_pct, 0.0)
        self.assertAlmostEqual(st.packet_rate_hz, 5.0, places=2)
        self.assertAlmostEqual(st.heartbeat_age_s, 0.1, places=3)
        self.assertEqual(st.rssi, 190)
        self.assertGreaterEqual(st.health_score, 95)
        self.assertEqual(mon.message_counts(), {0: 3, 30: 7})

    def test_packet_loss_degrades_link_and_timeout_marks_lost(self) -> None:
        mon = _lm.LinkQualityMonitor(warn_timeout_s=1.5, loss_timeout_s=3.0, degraded_loss_pct=10.0)
        mon.record_frame(msgid=0, seq=10, timestamp_s=1.0)
        # Jump from seq 10 to seq 15 -> 4 lost packets (4 / 6 = 66.7% loss)
        mon.record_frame(msgid=30, seq=15, timestamp_s=1.2)

        st_degraded = mon.stats(now_s=1.5)
        self.assertEqual(st_degraded.packets_lost, 4)
        self.assertEqual(st_degraded.state, _lm.LinkState.DEGRADED)
        self.assertGreater(st_degraded.packet_loss_pct, 50.0)

        # Advance past loss_timeout_s without a heartbeat
        st_lost = mon.stats(now_s=4.2)
        self.assertEqual(st_lost.state, _lm.LinkState.LOST)
        self.assertEqual(st_lost.health_score, 0)

        mon.reset()
        self.assertEqual(mon.stats(now_s=5.0).state, _lm.LinkState.DISCONNECTED)

    def test_invalid_inputs_raise_value_error(self) -> None:
        mon = _lm.LinkQualityMonitor()
        with self.assertRaises(ValueError):
            mon.record_frame(msgid=0, seq=256, timestamp_s=1.0)
        with self.assertRaises(ValueError):
            mon.record_frame(msgid=0, seq=0, timestamp_s=-0.5)
        with self.assertRaises(ValueError):
            mon.record_frame(msgid=0, seq=0, timestamp_s=1.0, rssi=300)


if __name__ == "__main__":
    unittest.main()
