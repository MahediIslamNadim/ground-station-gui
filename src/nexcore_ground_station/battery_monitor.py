"""Headless LiPo Battery Health, SoC & Remaining Flight-Time Predictor.

Designed for NexCore Ground Station (zero GUI or external dependencies) to track
pack voltage, per-cell SoC via a piecewise LiPo discharge curve, cumulative mAh
consumption, EMA-smoothed current draw, remaining flight time, and RTH margin.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

# Realistic LiPo resting/light-load discharge curve: (cell_voltage, soc_percent)
LIPO_CELL_SOC_TABLE: Tuple[Tuple[float, float], ...] = (
    (3.27, 0.0),
    (3.50, 5.0),
    (3.61, 10.0),
    (3.69, 20.0),
    (3.73, 30.0),
    (3.77, 40.0),
    (3.80, 50.0),
    (3.84, 60.0),
    (3.91, 70.0),
    (3.98, 80.0),
    (4.08, 90.0),
    (4.15, 95.0),
    (4.20, 100.0),
)


def detect_lipo_cell_count(pack_voltage: float) -> int:
    """Estimate LiPo series cell count (1S..6S) from pack voltage."""
    if not math.isfinite(pack_voltage) or pack_voltage <= 0.0:
        raise ValueError("Pack voltage must be a positive finite number.")
    # Divide by 4.35V max per cell (LiHV margin) and ceil, clamped to [1, 6]
    cells = int(math.ceil(pack_voltage / 4.35))
    return max(1, min(6, cells))


def interpolate_cell_soc(cell_voltage: float) -> float:
    """Map single-cell LiPo voltage to State of Charge percentage [0.0, 100.0]."""
    if not math.isfinite(cell_voltage):
        return 0.0
    if cell_voltage <= LIPO_CELL_SOC_TABLE[0][0]:
        return 0.0
    if cell_voltage >= LIPO_CELL_SOC_TABLE[-1][0]:
        return 100.0

    for idx in range(len(LIPO_CELL_SOC_TABLE) - 1):
        v0, p0 = LIPO_CELL_SOC_TABLE[idx]
        v1, p1 = LIPO_CELL_SOC_TABLE[idx + 1]
        if v0 <= cell_voltage <= v1:
            frac = (cell_voltage - v0) / (v1 - v0)
            return round(p0 + frac * (p1 - p0), 1)
    return 0.0


@dataclass(frozen=True)
class BatteryTelemetrySample:
    timestamp_sec: float
    pack_voltage_v: float
    current_a: float
    distance_to_home_m: float = 0.0


@dataclass(frozen=True)
class BatteryStatusSnapshot:
    cell_count: int
    pack_voltage_v: float
    cell_voltage_v: float
    soc_percent: float
    consumed_mah: float
    remaining_usable_mah: float
    ema_current_a: float
    remaining_flight_sec: float
    rth_time_needed_sec: float
    alert_level: str  # "ok", "low_battery", "rth_now", "critical_land"
    advisory: str


class BatteryFlightMonitor:
    """Tracks live LiPo telemetry and predicts remaining safe flight time."""

    def __init__(
        self,
        capacity_mah: float,
        cell_count: Optional[int] = None,
        reserve_pct: float = 20.0,
        rth_speed_mps: float = 5.0,
        rth_margin_sec: float = 20.0,
        ema_alpha: float = 0.25,
    ) -> None:
        if capacity_mah <= 0:
            raise ValueError("capacity_mah must be positive")
        if not (0.0 <= reserve_pct < 90.0):
            raise ValueError("reserve_pct must be in [0, 90)")
        self.capacity_mah = float(capacity_mah)
        self.cell_count = int(cell_count) if cell_count is not None else None
        self.reserve_pct = float(reserve_pct)
        self.rth_speed_mps = max(0.5, float(rth_speed_mps))
        self.rth_margin_sec = max(0.0, float(rth_margin_sec))
        self.ema_alpha = max(0.05, min(1.0, float(ema_alpha)))

        self._consumed_mah = 0.0
        self._ema_current_a: Optional[float] = None
        self._last_ts: Optional[float] = None
        self._last_current_a: float = 0.0

    def update(self, sample: BatteryTelemetrySample) -> BatteryStatusSnapshot:
        """Ingest one telemetry sample and compute updated flight-time status."""
        if not (
            math.isfinite(sample.timestamp_sec)
            and math.isfinite(sample.pack_voltage_v)
            and math.isfinite(sample.current_a)
        ):
            raise ValueError("Telemetry sample must contain finite values.")

        voltage = max(0.0, float(sample.pack_voltage_v))
        current = max(0.0, float(sample.current_a))
        dist_m = max(0.0, float(sample.distance_to_home_m)) if math.isfinite(sample.distance_to_home_m) else 0.0

        if self.cell_count is None and voltage > 0.0:
            self.cell_count = detect_lipo_cell_count(voltage)
        cells = self.cell_count or 1

        if self._last_ts is not None and sample.timestamp_sec > self._last_ts:
            dt_hours = (sample.timestamp_sec - self._last_ts) / 3600.0
            avg_i = 0.5 * (self._last_current_a + current)
            self._consumed_mah += avg_i * 1000.0 * dt_hours

        self._last_ts = sample.timestamp_sec
        self._last_current_a = current

        if self._ema_current_a is None:
            self._ema_current_a = current
        else:
            self._ema_current_a = self.ema_alpha * current + (1.0 - self.ema_alpha) * self._ema_current_a

        cell_v = voltage / cells
        volt_soc = interpolate_cell_soc(cell_v)
        coulomb_soc = max(0.0, 100.0 * (1.0 - self._consumed_mah / self.capacity_mah))
        # Conservative blended SoC: take the lower of voltage curve and coulomb counter
        effective_soc = round(min(volt_soc, coulomb_soc), 1)

        usable_pct = max(0.0, effective_soc - self.reserve_pct)
        remaining_usable_mah = round(self.capacity_mah * (usable_pct / 100.0), 1)

        if self._ema_current_a > 0.05:
            remaining_sec = round((remaining_usable_mah / (self._ema_current_a * 1000.0)) * 3600.0, 1)
        else:
            remaining_sec = 0.0 if remaining_usable_mah <= 0.0 else 3600.0

        rth_needed_sec = round((dist_m / self.rth_speed_mps) + self.rth_margin_sec, 1) if dist_m > 0.0 else 0.0

        if cell_v <= 3.50 or effective_soc <= 10.0:
            alert = "critical_land"
            advisory = "CRITICAL: Land immediately to prevent LiPo damage or brownout."
        elif rth_needed_sec > 0.0 and remaining_sec <= rth_needed_sec:
            alert = "rth_now"
            advisory = f"RTH NOW: Remaining safe flight ({remaining_sec:.0f}s) <= RTH requirement ({rth_needed_sec:.0f}s)."
        elif cell_v <= 3.65 or effective_soc <= self.reserve_pct:
            alert = "low_battery"
            advisory = "LOW BATTERY: Reserve threshold reached; prepare to return and land."
        else:
            alert = "ok"
            advisory = "Battery healthy."

        return BatteryStatusSnapshot(
            cell_count=cells,
            pack_voltage_v=round(voltage, 2),
            cell_voltage_v=round(cell_v, 3),
            soc_percent=effective_soc,
            consumed_mah=round(self._consumed_mah, 1),
            remaining_usable_mah=remaining_usable_mah,
            ema_current_a=round(self._ema_current_a, 2),
            remaining_flight_sec=remaining_sec,
            rth_time_needed_sec=rth_needed_sec,
            alert_level=alert,
            advisory=advisory,
        )

    def replay(self, samples: Sequence[BatteryTelemetrySample]) -> Optional[BatteryStatusSnapshot]:
        """Process a sequence of telemetry samples and return the final snapshot."""
        last: Optional[BatteryStatusSnapshot] = None
        for s in samples:
            last = self.update(s)
        return last
