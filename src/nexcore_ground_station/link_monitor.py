"""Headless MAVLink heartbeat watchdog and telemetry link-quality monitor.

Tracks MAVLink v1 sequence continuity (with uint8 wraparound), heartbeat
freshness, packet drop rate, and sliding-window packet throughput without
requiring Tkinter or wall-clock sleeps.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Optional

HEARTBEAT_MSG_ID = 0


class LinkState(str, Enum):
    """Telemetry link health state derived from heartbeat freshness and loss."""

    DISCONNECTED = "DISCONNECTED"
    HEALTHY = "HEALTHY"
    DEGRADED = "DEGRADED"
    LOST = "LOST"


@dataclass(frozen=True)
class LinkStats:
    """Snapshot of telemetry link health and packet statistics."""

    state: LinkState
    packets_received: int
    packets_lost: int
    packet_loss_pct: float
    packet_rate_hz: float
    heartbeat_age_s: Optional[float]
    rssi: Optional[int]
    health_score: int


class LinkQualityMonitor:
    """Deterministic MAVLink v1 link-quality and heartbeat watchdog."""

    def __init__(
        self,
        *,
        warn_timeout_s: float = 1.5,
        loss_timeout_s: float = 3.0,
        rate_window_s: float = 2.0,
        degraded_loss_pct: float = 10.0,
    ) -> None:
        if warn_timeout_s <= 0 or loss_timeout_s <= warn_timeout_s:
            raise ValueError("Require 0 < warn_timeout_s < loss_timeout_s")
        if rate_window_s <= 0:
            raise ValueError("rate_window_s must be positive")
        if not (0.0 < degraded_loss_pct <= 100.0):
            raise ValueError("degraded_loss_pct must be in (0, 100]")

        self.warn_timeout_s = warn_timeout_s
        self.loss_timeout_s = loss_timeout_s
        self.rate_window_s = rate_window_s
        self.degraded_loss_pct = degraded_loss_pct

        self._packets_received: int = 0
        self._packets_lost: int = 0
        self._last_seq: Optional[int] = None
        self._last_heartbeat_ts: Optional[float] = None
        self._last_rssi: Optional[int] = None
        self._msg_counts: dict[int, int] = {}
        self._timestamps: deque[float] = deque()

    def reset(self) -> None:
        """Clear all tracked link counters and timestamps."""
        self._packets_received = 0
        self._packets_lost = 0
        self._last_seq = None
        self._last_heartbeat_ts = None
        self._last_rssi = None
        self._msg_counts.clear()
        self._timestamps.clear()

    def record_frame(
        self,
        *,
        msgid: int,
        seq: int,
        timestamp_s: float,
        rssi: Optional[int] = None,
    ) -> None:
        """Record an incoming MAVLink v1 frame.

        Args:
            msgid: MAVLink message ID (0 for HEARTBEAT).
            seq: MAVLink uint8 sequence number (0..255).
            timestamp_s: Monotonic timestamp in seconds.
            rssi: Optional radio RSSI value (0..255).
        """
        if not (0 <= seq <= 255):
            raise ValueError(f"MAVLink sequence number must be in [0, 255], got {seq}")
        if timestamp_s < 0:
            raise ValueError("timestamp_s must be non-negative")
        if rssi is not None and not (0 <= rssi <= 255):
            raise ValueError(f"RSSI must be in [0, 255], got {rssi}")

        if self._last_seq is not None:
            delta = (seq - self._last_seq) & 0xFF
            # delta == 1 is normal sequential arrival; delta == 0 is duplicate;
            # delta in [2, 127] indicates forward packet loss; >= 128 is stale/reordered.
            if 2 <= delta <= 127:
                self._packets_lost += delta - 1
            if delta < 128:
                self._last_seq = seq
        else:
            self._last_seq = seq

        self._packets_received += 1
        self._msg_counts[msgid] = self._msg_counts.get(msgid, 0) + 1
        self._timestamps.append(timestamp_s)
        self._prune_window(timestamp_s)

        if msgid == HEARTBEAT_MSG_ID:
            self._last_heartbeat_ts = timestamp_s
        if rssi is not None:
            self._last_rssi = rssi

    def message_counts(self) -> dict[int, int]:
        """Return a copy of received frame counts keyed by MAVLink message ID."""
        return dict(self._msg_counts)

    def _prune_window(self, now_s: float) -> None:
        cutoff = now_s - self.rate_window_s
        while self._timestamps and self._timestamps[0] < cutoff:
            self._timestamps.popleft()

    def stats(self, now_s: float) -> LinkStats:
        """Compute current link health, packet loss %, throughput, and health score."""
        if now_s < 0:
            raise ValueError("now_s must be non-negative")

        self._prune_window(now_s)
        total = self._packets_received + self._packets_lost
        loss_pct = (self._packets_lost / total * 100.0) if total > 0 else 0.0
        rate_hz = len(self._timestamps) / self.rate_window_s

        hb_age: Optional[float] = (
            max(0.0, now_s - self._last_heartbeat_ts)
            if self._last_heartbeat_ts is not None
            else None
        )

        if self._packets_received == 0 and hb_age is None:
            state = LinkState.DISCONNECTED
        elif hb_age is None or hb_age >= self.loss_timeout_s:
            state = LinkState.LOST
        elif hb_age >= self.warn_timeout_s or loss_pct >= self.degraded_loss_pct:
            state = LinkState.DEGRADED
        else:
            state = LinkState.HEALTHY

        if state in (LinkState.DISCONNECTED, LinkState.LOST):
            score = 0
        else:
            loss_penalty = min(60.0, loss_pct * 2.0)
            age_penalty = min(40.0, (hb_age / self.loss_timeout_s) * 40.0) if hb_age is not None else 40.0
            score = max(0, min(100, int(round(100.0 - loss_penalty - age_penalty))))

        return LinkStats(
            state=state,
            packets_received=self._packets_received,
            packets_lost=self._packets_lost,
            packet_loss_pct=round(loss_pct, 2),
            packet_rate_hz=round(rate_hz, 2),
            heartbeat_age_s=round(hb_age, 3) if hb_age is not None else None,
            rssi=self._last_rssi,
            health_score=score,
        )
