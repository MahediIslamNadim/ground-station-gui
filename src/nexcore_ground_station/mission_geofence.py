"""Headless mission waypoint planner, geofence validator, and MAVLink WPL 110 codec.

Designed for NexCore Ground Station so flight plans can be validated and
serialized/parsed without requiring GUI dependencies.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Iterable, List, Optional, Sequence, Tuple

EARTH_RADIUS_M = 6_371_000.0
WPL_HEADER = "QGC WPL 110"

# Standard MAVLink mission command IDs
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22

# Standard MAVLink coordinate frames
MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3


def _is_finite_number(value: float) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def validate_coordinates(lat: float, lon: float) -> None:
    """Validate WGS-84 latitude/longitude bounds and finiteness."""
    if not (_is_finite_number(lat) and _is_finite_number(lon)):
        raise ValueError("Latitude and longitude must be finite numbers.")
    if not (-90.0 <= lat <= 90.0):
        raise ValueError(f"Latitude out of range [-90, 90]: {lat}")
    if not (-180.0 <= lon <= 180.0):
        raise ValueError(f"Longitude out of range [-180, 180]: {lon}")


def haversine_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle horizontal distance in meters between two WGS-84 points."""
    validate_coordinates(lat1, lon1)
    validate_coordinates(lat2, lon2)

    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    a = min(1.0, max(0.0, a))
    return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def initial_bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Initial compass bearing in degrees [0, 360) from point 1 to point 2."""
    validate_coordinates(lat1, lon1)
    validate_coordinates(lat2, lon2)

    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dlambda = math.radians(lon2 - lon1)

    x = math.sin(dlambda) * math.cos(phi2)
    y = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
    return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0


@dataclass(frozen=True)
class Waypoint:
    """Single MAVLink mission item."""

    seq: int
    lat: float
    lon: float
    alt_m: float
    command: int = MAV_CMD_NAV_WAYPOINT
    frame: int = MAV_FRAME_GLOBAL_RELATIVE_ALT
    current: int = 0
    autocontinue: int = 1
    param1: float = 0.0
    param2: float = 2.0
    param3: float = 0.0
    param4: float = 0.0


@dataclass(frozen=True)
class CylinderGeofence:
    """Home-centered cylindrical geofence and mission energy limits."""

    home_lat: float
    home_lon: float
    max_radius_m: float = 250.0
    min_alt_m: float = 2.0
    max_alt_m: float = 120.0
    max_leg_m: float = 200.0
    max_total_distance_m: float = 1500.0
    cruise_speed_mps: float = 5.0
    max_flight_time_s: float = 480.0
    rtl_reserve_ratio: float = 0.20


@dataclass
class MissionValidationReport:
    """Result of validating a mission plan against geofence and energy budgets."""

    is_safe: bool
    waypoint_count: int
    total_distance_m: float
    max_distance_from_home_m: float
    estimated_flight_time_s: float
    violations: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)


def validate_mission_plan(
    waypoints: Sequence[Waypoint],
    geofence: CylinderGeofence,
) -> MissionValidationReport:
    """Validate waypoints against cylindrical geofence, leg limits, and RTL reserve."""
    validate_coordinates(geofence.home_lat, geofence.home_lon)
    if geofence.max_radius_m <= 0 or geofence.cruise_speed_mps <= 0 or geofence.max_flight_time_s <= 0:
        raise ValueError("Geofence radius, cruise speed, and max flight time must be positive.")

    violations: List[str] = []
    warnings: List[str] = []

    if not waypoints:
        violations.append("Mission contains no waypoints.")
        return MissionValidationReport(
            is_safe=False,
            waypoint_count=0,
            total_distance_m=0.0,
            max_distance_from_home_m=0.0,
            estimated_flight_time_s=0.0,
            violations=violations,
            warnings=warnings,
        )

    total_distance_m = 0.0
    max_from_home_m = 0.0
    prev_coords: Optional[Tuple[float, float]] = (geofence.home_lat, geofence.home_lon)
    last_nav_coords: Tuple[float, float] = (geofence.home_lat, geofence.home_lon)

    for idx, wp in enumerate(waypoints):
        if wp.seq != idx:
            warnings.append(f"Waypoint index {idx} has non-sequential seq={wp.seq}.")

        if wp.command == MAV_CMD_NAV_RETURN_TO_LAUNCH:
            rtl_leg = haversine_distance_m(
                last_nav_coords[0], last_nav_coords[1], geofence.home_lat, geofence.home_lon
            )
            total_distance_m += rtl_leg
            prev_coords = (geofence.home_lat, geofence.home_lon)
            last_nav_coords = prev_coords
            continue

        try:
            validate_coordinates(wp.lat, wp.lon)
        except ValueError as exc:
            violations.append(f"WP#{idx}: {exc}")
            continue

        if not _is_finite_number(wp.alt_m):
            violations.append(f"WP#{idx}: Altitude must be finite.")
        else:
            if wp.command != MAV_CMD_NAV_LAND and wp.alt_m < geofence.min_alt_m:
                violations.append(
                    f"WP#{idx}: Altitude {wp.alt_m:.1f}m is below min_alt_m ({geofence.min_alt_m:.1f}m)."
                )
            if wp.alt_m > geofence.max_alt_m:
                violations.append(
                    f"WP#{idx}: Altitude {wp.alt_m:.1f}m exceeds max_alt_m ({geofence.max_alt_m:.1f}m)."
                )

        dist_home = haversine_distance_m(geofence.home_lat, geofence.home_lon, wp.lat, wp.lon)
        if dist_home > max_from_home_m:
            max_from_home_m = dist_home
        if dist_home > geofence.max_radius_m:
            violations.append(
                f"WP#{idx}: Distance from home {dist_home:.1f}m exceeds geofence radius {geofence.max_radius_m:.1f}m."
            )

        if prev_coords is not None:
            leg_m = haversine_distance_m(prev_coords[0], prev_coords[1], wp.lat, wp.lon)
            total_distance_m += leg_m
            if leg_m > geofence.max_leg_m:
                violations.append(
                    f"WP#{idx}: Leg length {leg_m:.1f}m exceeds max_leg_m ({geofence.max_leg_m:.1f}m)."
                )

        prev_coords = (wp.lat, wp.lon)
        last_nav_coords = prev_coords

    if total_distance_m > geofence.max_total_distance_m:
        violations.append(
            f"Total distance {total_distance_m:.1f}m exceeds max_total_distance_m ({geofence.max_total_distance_m:.1f}m)."
        )

    estimated_time_s = total_distance_m / geofence.cruise_speed_mps
    usable_time_s = geofence.max_flight_time_s * (1.0 - geofence.rtl_reserve_ratio)
    if estimated_time_s > geofence.max_flight_time_s:
        violations.append(
            f"Estimated flight time {estimated_time_s:.1f}s exceeds max_flight_time_s ({geofence.max_flight_time_s:.1f}s)."
        )
    elif estimated_time_s > usable_time_s:
        warnings.append(
            f"Estimated flight time {estimated_time_s:.1f}s intrudes into RTL reserve window ({usable_time_s:.1f}s)."
        )

    return MissionValidationReport(
        is_safe=len(violations) == 0,
        waypoint_count=len(waypoints),
        total_distance_m=round(total_distance_m, 2),
        max_distance_from_home_m=round(max_from_home_m, 2),
        estimated_flight_time_s=round(estimated_time_s, 2),
        violations=violations,
        warnings=warnings,
    )


def export_wpl110(waypoints: Iterable[Waypoint]) -> str:
    """Serialize waypoints to standard QGroundControl MAVLink WPL 110 text format."""
    lines = [WPL_HEADER]
    for idx, wp in enumerate(waypoints):
        validate_coordinates(wp.lat, wp.lon)
        if not _is_finite_number(wp.alt_m):
            raise ValueError(f"WP#{idx}: Altitude must be finite.")
        fields = [
            str(wp.seq),
            str(1 if wp.current else 0),
            str(wp.frame),
            str(wp.command),
            f"{wp.param1:.6f}",
            f"{wp.param2:.6f}",
            f"{wp.param3:.6f}",
            f"{wp.param4:.6f}",
            f"{wp.lat:.7f}",
            f"{wp.lon:.7f}",
            f"{wp.alt_m:.3f}",
            str(1 if wp.autocontinue else 0),
        ]
        lines.append("\t".join(fields))
    return "\n".join(lines) + "\n"


def parse_wpl110(text: str) -> List[Waypoint]:
    """Parse a QGC WPL 110 mission string into validated Waypoint objects."""
    raw_lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not raw_lines or raw_lines[0] != WPL_HEADER:
        raise ValueError(f"Invalid WPL header; expected '{WPL_HEADER}'.")

    waypoints: List[Waypoint] = []
    for line_no, line in enumerate(raw_lines[1:], start=2):
        parts = line.split()
        if len(parts) != 12:
            raise ValueError(f"Line {line_no}: expected 12 columns, got {len(parts)}.")
        try:
            seq = int(parts[0])
            current = int(parts[1])
            frame = int(parts[2])
            command = int(parts[3])
            p1, p2, p3, p4 = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            lat, lon, alt_m = float(parts[8]), float(parts[9]), float(parts[10])
            autocontinue = int(parts[11])
        except ValueError as exc:
            raise ValueError(f"Line {line_no}: malformed numeric field.") from exc

        validate_coordinates(lat, lon)
        if not all(_is_finite_number(v) for v in (p1, p2, p3, p4, alt_m)):
            raise ValueError(f"Line {line_no}: non-finite float value.")

        waypoints.append(
            Waypoint(
                seq=seq,
                lat=lat,
                lon=lon,
                alt_m=alt_m,
                command=command,
                frame=frame,
                current=current,
                autocontinue=autocontinue,
                param1=p1,
                param2=p2,
                param3=p3,
                param4=p4,
            )
        )
    return waypoints
