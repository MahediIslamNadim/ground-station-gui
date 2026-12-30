"""Headless flight telemetry CSV blackbox recorder and post-flight safety analyzer.

Safety thresholds align with ``esp8266_mpu6050.ino`` defaults:
- ``DEFAULT_LOW_BATTERY_V = 3.3`` (per-cell minimum voltage)
- ``DEFAULT_CRASH_ACCEL_G = 4.0`` (high-G impact threshold)
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

DEFAULT_LOW_BATTERY_V = 3.3
DEFAULT_CRASH_ACCEL_G = 4.0
DEFAULT_MAX_GAP_MS = 500.0

CSV_COLUMNS: tuple[str, ...] = (
    "timestamp_ms",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "accel_g",
    "battery_v",
    "armed",
    "failsafe",
)


@dataclass(frozen=True)
class TelemetrySample:
    """Single flight telemetry record for CSV logging and post-flight analysis."""

    timestamp_ms: int
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    accel_g: float
    battery_v: float
    armed: bool = False
    failsafe: bool = False


@dataclass(frozen=True)
class FlightLogSummary:
    """Post-flight summary and safety diagnostics computed from telemetry samples."""

    sample_count: int
    duration_s: float
    min_battery_v: float
    max_battery_v: float
    avg_battery_v: float
    max_roll_deg: float
    max_pitch_deg: float
    peak_accel_g: float
    failsafe_events: int
    packet_gaps: int
    low_battery_warning: bool
    crash_detected: bool


def write_telemetry_csv(path: str | Path, samples: Iterable[TelemetrySample]) -> int:
    """Write telemetry samples to a UTF-8 CSV file. Returns number of rows written."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with target.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        for sample in samples:
            writer.writerow(
                {
                    "timestamp_ms": int(sample.timestamp_ms),
                    "roll_deg": f"{sample.roll_deg:.3f}",
                    "pitch_deg": f"{sample.pitch_deg:.3f}",
                    "yaw_deg": f"{sample.yaw_deg:.3f}",
                    "accel_g": f"{sample.accel_g:.3f}",
                    "battery_v": f"{sample.battery_v:.3f}",
                    "armed": int(bool(sample.armed)),
                    "failsafe": int(bool(sample.failsafe)),
                }
            )
            count += 1
    return count


def read_telemetry_csv(path: str | Path) -> list[TelemetrySample]:
    """Read and validate telemetry samples from a CSV blackbox file."""
    source = Path(path)
    samples: list[TelemetrySample] = []
    with source.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames is None or not set(CSV_COLUMNS).issubset(set(reader.fieldnames)):
            raise ValueError(f"CSV file {source} is missing required columns: {CSV_COLUMNS}")
        for row_num, row in enumerate(reader, start=2):
            try:
                ts = int(row["timestamp_ms"])
                roll = float(row["roll_deg"])
                pitch = float(row["pitch_deg"])
                yaw = float(row["yaw_deg"])
                accel = float(row["accel_g"])
                batt = float(row["battery_v"])
                armed = bool(int(row["armed"]))
                failsafe = bool(int(row["failsafe"]))
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"Malformed telemetry row {row_num} in {source}: {exc}") from exc

            if not all(math.isfinite(v) for v in (roll, pitch, yaw, accel, batt)):
                raise ValueError(f"Non-finite telemetry value on row {row_num} in {source}")

            samples.append(
                TelemetrySample(
                    timestamp_ms=ts,
                    roll_deg=roll,
                    pitch_deg=pitch,
                    yaw_deg=yaw,
                    accel_g=accel,
                    battery_v=batt,
                    armed=armed,
                    failsafe=failsafe,
                )
            )
    return samples


def analyze_flight_log(
    samples: Sequence[TelemetrySample],
    *,
    low_battery_v: float = DEFAULT_LOW_BATTERY_V,
    crash_accel_g: float = DEFAULT_CRASH_ACCEL_G,
    max_gap_ms: float = DEFAULT_MAX_GAP_MS,
) -> FlightLogSummary:
    """Compute post-flight safety, battery, attitude, and packet-gap metrics."""
    if not samples:
        raise ValueError("Cannot analyze an empty telemetry sample sequence")

    ordered = sorted(samples, key=lambda s: s.timestamp_ms)
    duration_s = max(0.0, (ordered[-1].timestamp_ms - ordered[0].timestamp_ms) / 1000.0)

    batteries = [s.battery_v for s in ordered]
    min_batt = min(batteries)
    max_batt = max(batteries)
    avg_batt = sum(batteries) / len(batteries)

    max_roll = max(abs(s.roll_deg) for s in ordered)
    max_pitch = max(abs(s.pitch_deg) for s in ordered)
    peak_accel = max(s.accel_g for s in ordered)

    failsafe_events = 0
    in_failsafe = False
    packet_gaps = 0
    prev_ts: int | None = None

    for sample in ordered:
        if sample.failsafe and not in_failsafe:
            failsafe_events += 1
        in_failsafe = sample.failsafe

        if prev_ts is not None and (sample.timestamp_ms - prev_ts) > max_gap_ms:
            packet_gaps += 1
        prev_ts = sample.timestamp_ms

    return FlightLogSummary(
        sample_count=len(ordered),
        duration_s=duration_s,
        min_battery_v=min_batt,
        max_battery_v=max_batt,
        avg_battery_v=avg_batt,
        max_roll_deg=max_roll,
        max_pitch_deg=max_pitch,
        peak_accel_g=peak_accel,
        failsafe_events=failsafe_events,
        packet_gaps=packet_gaps,
        low_battery_warning=min_batt < low_battery_v,
        crash_detected=peak_accel >= crash_accel_g,
    )
