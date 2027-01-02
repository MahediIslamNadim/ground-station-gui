"""Unit tests for nexcore_ground_station.battery_monitor."""

from __future__ import annotations

import unittest

from nexcore_ground_station.battery_monitor import (
    BatteryFlightMonitor,
    BatteryTelemetrySample,
    detect_lipo_cell_count,
    interpolate_cell_soc,
)


class TestBatteryFlightMonitor(unittest.TestCase):
    def test_detect_lipo_cell_count(self) -> None:
        self.assertEqual(detect_lipo_cell_count(4.15), 1)
        self.assertEqual(detect_lipo_cell_count(11.8), 3)
        self.assertEqual(detect_lipo_cell_count(16.4), 4)
        self.assertEqual(detect_lipo_cell_count(24.8), 6)
        with self.assertRaises(ValueError):
            detect_lipo_cell_count(0.0)

    def test_interpolate_cell_soc(self) -> None:
        self.assertEqual(interpolate_cell_soc(4.25), 100.0)
        self.assertEqual(interpolate_cell_soc(3.10), 0.0)
        self.assertEqual(interpolate_cell_soc(3.80), 50.0)
        self.assertTrue(20.0 < interpolate_cell_soc(3.71) < 30.0)

    def test_coulomb_integration_and_flight_time(self) -> None:
        mon = BatteryFlightMonitor(capacity_mah=2000.0, cell_count=3, reserve_pct=20.0)
        samples = [
            BatteryTelemetrySample(timestamp_sec=0.0, pack_voltage_v=12.45, current_a=10.0),
            BatteryTelemetrySample(timestamp_sec=180.0, pack_voltage_v=11.73, current_a=10.0),  # 500 mAh used
        ]
        snap = mon.replay(samples)
        assert snap is not None
        self.assertEqual(snap.cell_count, 3)
        self.assertAlmostEqual(snap.consumed_mah, 500.0, delta=1.0)
        self.assertEqual(snap.alert_level, "ok")
        self.assertGreater(snap.remaining_flight_sec, 300.0)

    def test_rth_and_critical_alerts(self) -> None:
        mon = BatteryFlightMonitor(capacity_mah=1500.0, cell_count=3, reserve_pct=20.0, rth_speed_mps=5.0, rth_margin_sec=20.0)
        # 3.71V/cell (~25% SoC) -> only 5% usable = 75mAh; at 15A that's 18s remaining, while 200m home needs 60s
        rth_snap = mon.update(BatteryTelemetrySample(timestamp_sec=10.0, pack_voltage_v=11.13, current_a=15.0, distance_to_home_m=200.0))
        self.assertEqual(rth_snap.alert_level, "rth_now")

        # 3.45V/cell -> critical land
        crit_snap = mon.update(BatteryTelemetrySample(timestamp_sec=20.0, pack_voltage_v=10.35, current_a=12.0, distance_to_home_m=50.0))
        self.assertEqual(crit_snap.alert_level, "critical_land")


if __name__ == "__main__":
    unittest.main()
