"""Unit tests for headless mission waypoint planning, geofence checks, and WPL 110 codec."""

from __future__ import annotations

import importlib.util
import math
from pathlib import Path
import sys
import unittest

_MOD_PATH = (
    Path(__file__).resolve().parents[1]
    / "src"
    / "nexcore_ground_station"
    / "mission_geofence.py"
)
_SPEC = importlib.util.spec_from_file_location("mission_geofence", _MOD_PATH)
assert _SPEC is not None and _SPEC.loader is not None
_MOD = importlib.util.module_from_spec(_SPEC)
sys.modules["mission_geofence"] = _MOD
_SPEC.loader.exec_module(_MOD)

CylinderGeofence = _MOD.CylinderGeofence
MAV_CMD_NAV_RETURN_TO_LAUNCH = _MOD.MAV_CMD_NAV_RETURN_TO_LAUNCH
MAV_CMD_NAV_TAKEOFF = _MOD.MAV_CMD_NAV_TAKEOFF
MAV_CMD_NAV_WAYPOINT = _MOD.MAV_CMD_NAV_WAYPOINT
Waypoint = _MOD.Waypoint
export_wpl110 = _MOD.export_wpl110
haversine_distance_m = _MOD.haversine_distance_m
initial_bearing_deg = _MOD.initial_bearing_deg
parse_wpl110 = _MOD.parse_wpl110
validate_mission_plan = _MOD.validate_mission_plan


class TestMissionGeofence(unittest.TestCase):
    def setUp(self) -> None:
        self.home = (24.4320000, 91.1020000)
        self.fence = CylinderGeofence(
            home_lat=self.home[0],
            home_lon=self.home[1],
            max_radius_m=300.0,
            min_alt_m=3.0,
            max_alt_m=100.0,
            max_leg_m=250.0,
            max_total_distance_m=1000.0,
            cruise_speed_mps=5.0,
            max_flight_time_s=300.0,
            rtl_reserve_ratio=0.20,
        )

    def test_haversine_and_bearing_accuracy(self) -> None:
        # 0.001 deg north is ~111.19 m at bearing ~0 deg
        dist = haversine_distance_m(24.0, 91.0, 24.001, 91.0)
        self.assertAlmostEqual(dist, 111.19, delta=0.5)
        bearing = initial_bearing_deg(24.0, 91.0, 24.001, 91.0)
        self.assertAlmostEqual(bearing, 0.0, delta=0.1)

        with self.assertRaises(ValueError):
            haversine_distance_m(95.0, 91.0, 24.0, 91.0)
        with self.assertRaises(ValueError):
            haversine_distance_m(math.nan, 91.0, 24.0, 91.0)

    def test_safe_mission_passes_geofence_and_energy_budget(self) -> None:
        waypoints = [
            Waypoint(seq=0, lat=self.home[0], lon=self.home[1], alt_m=15.0, command=MAV_CMD_NAV_TAKEOFF, current=1),
            Waypoint(seq=1, lat=self.home[0] + 0.0008, lon=self.home[1], alt_m=25.0, command=MAV_CMD_NAV_WAYPOINT),
            Waypoint(seq=2, lat=self.home[0] + 0.0008, lon=self.home[1] + 0.0008, alt_m=25.0, command=MAV_CMD_NAV_WAYPOINT),
            Waypoint(seq=3, lat=0.0, lon=0.0, alt_m=0.0, command=MAV_CMD_NAV_RETURN_TO_LAUNCH),
        ]
        report = validate_mission_plan(waypoints, self.fence)
        self.assertTrue(report.is_safe)
        self.assertEqual(report.waypoint_count, 4)
        self.assertEqual(report.violations, [])
        self.assertGreater(report.total_distance_m, 250.0)
        self.assertLess(report.max_distance_from_home_m, 300.0)

    def test_geofence_radius_altitude_and_leg_violations_detected(self) -> None:
        waypoints = [
            Waypoint(seq=0, lat=self.home[0] + 0.005, lon=self.home[1], alt_m=150.0),  # ~556m away & >100m alt
            Waypoint(seq=1, lat=self.home[0], lon=self.home[1], alt_m=1.0),  # below min_alt_m & long leg
        ]
        report = validate_mission_plan(waypoints, self.fence)
        self.assertFalse(report.is_safe)
        self.assertGreaterEqual(len(report.violations), 4)

    def test_rtl_reserve_warning_triggered(self) -> None:
        tight_fence = CylinderGeofence(
            home_lat=self.home[0],
            home_lon=self.home[1],
            max_radius_m=500.0,
            max_leg_m=500.0,
            max_total_distance_m=1000.0,
            cruise_speed_mps=5.0,
            max_flight_time_s=60.0,  # usable = 48s -> 240m
            rtl_reserve_ratio=0.20,
        )
        # ~278m total -> 55.6s (safe < 60s, but inside RTL reserve > 48s)
        waypoints = [
            Waypoint(seq=0, lat=self.home[0] + 0.0025, lon=self.home[1], alt_m=20.0),
        ]
        report = validate_mission_plan(waypoints, tight_fence)
        self.assertTrue(report.is_safe)
        self.assertEqual(len(report.warnings), 1)
        self.assertIn("RTL reserve", report.warnings[0])

    def test_wpl110_roundtrip_and_invalid_input_rejection(self) -> None:
        waypoints = [
            Waypoint(seq=0, lat=24.4320000, lon=91.1020000, alt_m=15.0, command=MAV_CMD_NAV_TAKEOFF, current=1),
            Waypoint(seq=1, lat=24.4328000, lon=91.1025000, alt_m=25.5, command=MAV_CMD_NAV_WAYPOINT, param1=3.0),
        ]
        encoded = export_wpl110(waypoints)
        self.assertTrue(encoded.startswith("QGC WPL 110\n"))

        decoded = parse_wpl110(encoded)
        self.assertEqual(len(decoded), 2)
        self.assertEqual(decoded[0].command, MAV_CMD_NAV_TAKEOFF)
        self.assertAlmostEqual(decoded[1].lat, 24.4328000, places=6)
        self.assertAlmostEqual(decoded[1].alt_m, 25.5, places=3)
        self.assertAlmostEqual(decoded[1].param1, 3.0, places=3)

        with self.assertRaises(ValueError):
            parse_wpl110("BAD HEADER\n0\t1\t3\t16\t0\t0\t0\t0\t24.0\t91.0\t10\t1\n")
        with self.assertRaises(ValueError):
            parse_wpl110("QGC WPL 110\n0\t1\t3\t16\t0\t0\n")


if __name__ == "__main__":
    unittest.main()
