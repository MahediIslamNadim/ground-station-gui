"""Headless IMU & Magnetometer calibration algorithms for NexCore Ground Station.

Aligned with the EEPROM calibration fields in ``esp8266_mpu6050.ino``
(``accel_offset``, ``accel_scale``, ``gyro_offset``, ``mag_offset``, ``mag_scale``).
Designed to run without any GUI/Tkinter dependencies for unit testing and CLI use.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence, Tuple

Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class CalibrationProfile:
    """Complete IMU + magnetometer calibration parameters."""

    accel_offset: Vec3 = (0.0, 0.0, 0.0)
    accel_scale: Vec3 = (1.0, 1.0, 1.0)
    gyro_offset: Vec3 = (0.0, 0.0, 0.0)
    mag_offset: Vec3 = (0.0, 0.0, 0.0)
    mag_scale: Vec3 = (1.0, 1.0, 1.0)

    def apply_accel(self, raw: Vec3) -> Vec3:
        """Apply offset removal and per-axis scaling to raw accelerometer data (g)."""
        return (
            (raw[0] - self.accel_offset[0]) * self.accel_scale[0],
            (raw[1] - self.accel_offset[1]) * self.accel_scale[1],
            (raw[2] - self.accel_offset[2]) * self.accel_scale[2],
        )

    def apply_gyro(self, raw: Vec3) -> Vec3:
        """Remove stationary bias from raw gyroscope angular rate (deg/s or rad/s)."""
        return (
            raw[0] - self.gyro_offset[0],
            raw[1] - self.gyro_offset[1],
            raw[2] - self.gyro_offset[2],
        )

    def apply_mag(self, raw: Vec3) -> Vec3:
        """Apply hard-iron offset and diagonal soft-iron scale to raw magnetometer data."""
        return (
            (raw[0] - self.mag_offset[0]) * self.mag_scale[0],
            (raw[1] - self.mag_offset[1]) * self.mag_scale[1],
            (raw[2] - self.mag_offset[2]) * self.mag_scale[2],
        )

    def to_dict(self) -> dict[str, list[float]]:
        """Serialize profile to a JSON-compatible dictionary."""
        return {
            "accel_offset": list(self.accel_offset),
            "accel_scale": list(self.accel_scale),
            "gyro_offset": list(self.gyro_offset),
            "mag_offset": list(self.mag_offset),
            "mag_scale": list(self.mag_scale),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "CalibrationProfile":
        """Deserialize profile from a dictionary, validating 3-element finite vectors."""

        def _vec(key: str, default: Vec3) -> Vec3:
            raw = data.get(key, default)
            if not isinstance(raw, (list, tuple)) or len(raw) != 3:
                raise ValueError(f"{key} must be a 3-element sequence")
            vals = tuple(float(v) for v in raw)
            if not all(math.isfinite(v) for v in vals):
                raise ValueError(f"{key} must contain finite numbers")
            return vals  # type: ignore[return-value]

        return cls(
            accel_offset=_vec("accel_offset", (0.0, 0.0, 0.0)),
            accel_scale=_vec("accel_scale", (1.0, 1.0, 1.0)),
            gyro_offset=_vec("gyro_offset", (0.0, 0.0, 0.0)),
            mag_offset=_vec("mag_offset", (0.0, 0.0, 0.0)),
            mag_scale=_vec("mag_scale", (1.0, 1.0, 1.0)),
        )


@dataclass(frozen=True)
class AccelCalibrationResult:
    """Output of 6-position accelerometer calibration with quality metrics."""

    offset: Vec3
    scale: Vec3
    rms_residual_g: float
    passed: bool


@dataclass(frozen=True)
class GyroCalibrationResult:
    """Output of stationary gyroscope bias calibration with motion detection."""

    bias: Vec3
    stddev: Vec3
    sample_count: int
    passed: bool


@dataclass(frozen=True)
class MagCalibrationResult:
    """Output of hard-iron / diagonal soft-iron magnetometer calibration."""

    offset: Vec3
    scale: Vec3
    sample_count: int


def _validate_vec3_samples(samples: Sequence[Vec3], *, min_samples: int, label: str) -> None:
    if len(samples) < min_samples:
        raise ValueError(f"{label} requires at least {min_samples} samples (got {len(samples)})")
    for idx, sample in enumerate(samples):
        if len(sample) != 3 or not all(math.isfinite(float(v)) for v in sample):
            raise ValueError(f"{label} sample[{idx}] must be 3 finite floats")


def calibrate_accel_6pos(
    pos_x: Vec3,
    neg_x: Vec3,
    pos_y: Vec3,
    neg_y: Vec3,
    pos_z: Vec3,
    neg_z: Vec3,
    *,
    reference_g: float = 1.0,
    max_rms_error_g: float = 0.05,
) -> AccelCalibrationResult:
    """Compute per-axis accelerometer offset and scale from 6 stationary orientations.

    Each argument is the averaged ``(ax, ay, az)`` vector when that axis points
    directly along ``+g`` or ``-g``.
    """
    faces = (pos_x, neg_x, pos_y, neg_y, pos_z, neg_z)
    _validate_vec3_samples(faces, min_samples=6, label="accel_6pos")
    if reference_g <= 0.0 or not math.isfinite(reference_g):
        raise ValueError("reference_g must be a positive finite float")

    pairs = ((pos_x[0], neg_x[0]), (pos_y[1], neg_y[1]), (pos_z[2], neg_z[2]))
    offsets: list[float] = []
    scales: list[float] = []

    for axis_idx, (pos_val, neg_val) in enumerate(pairs):
        span = pos_val - neg_val
        if span <= 0.5 * reference_g:
            raise ValueError(
                f"Degenerate or inverted accelerometer span on axis {axis_idx}: "
                f"+face={pos_val:.4f}, -face={neg_val:.4f}"
            )
        offsets.append(0.5 * (pos_val + neg_val))
        scales.append((2.0 * reference_g) / span)

    offset_vec: Vec3 = (offsets[0], offsets[1], offsets[2])
    scale_vec: Vec3 = (scales[0], scales[1], scales[2])
    profile = CalibrationProfile(accel_offset=offset_vec, accel_scale=scale_vec)

    sq_errors: list[float] = []
    for face in faces:
        cal = profile.apply_accel(face)
        mag = math.sqrt(cal[0] ** 2 + cal[1] ** 2 + cal[2] ** 2)
        sq_errors.append((mag - reference_g) ** 2)

    rms = math.sqrt(sum(sq_errors) / len(sq_errors))
    return AccelCalibrationResult(
        offset=offset_vec,
        scale=scale_vec,
        rms_residual_g=rms,
        passed=rms <= max_rms_error_g,
    )


def calibrate_gyro_bias(
    samples: Sequence[Vec3],
    *,
    min_samples: int = 20,
    max_stddev: float = 2.0,
) -> GyroCalibrationResult:
    """Compute stationary gyroscope bias and reject captures with excessive motion/vibration."""
    _validate_vec3_samples(samples, min_samples=min_samples, label="gyro_bias")

    n = len(samples)
    means = tuple(sum(s[i] for s in samples) / n for i in range(3))
    stddevs = tuple(
        math.sqrt(sum((s[i] - means[i]) ** 2 for s in samples) / n) for i in range(3)
    )
    passed = all(sd <= max_stddev for sd in stddevs)
    return GyroCalibrationResult(
        bias=(means[0], means[1], means[2]),
        stddev=(stddevs[0], stddevs[1], stddevs[2]),
        sample_count=n,
        passed=passed,
    )


def calibrate_mag_minmax(
    samples: Sequence[Vec3],
    *,
    min_samples: int = 30,
    min_axis_span: float = 1e-3,
) -> MagCalibrationResult:
    """Compute hard-iron offsets and diagonal soft-iron scales from a 3D magnetometer sweep."""
    _validate_vec3_samples(samples, min_samples=min_samples, label="mag_minmax")

    mins = [min(s[i] for s in samples) for i in range(3)]
    maxs = [max(s[i] for s in samples) for i in range(3)]
    spans = [maxs[i] - mins[i] for i in range(3)]

    for axis_idx, span in enumerate(spans):
        if span < min_axis_span:
            raise ValueError(f"Insufficient magnetometer rotation on axis {axis_idx} (span={span:.6f})")

    offsets: Vec3 = (
        0.5 * (maxs[0] + mins[0]),
        0.5 * (maxs[1] + mins[1]),
        0.5 * (maxs[2] + mins[2]),
    )
    half_ranges = [0.5 * s for s in spans]
    avg_radius = sum(half_ranges) / 3.0
    scales: Vec3 = (
        avg_radius / half_ranges[0],
        avg_radius / half_ranges[1],
        avg_radius / half_ranges[2],
    )
    return MagCalibrationResult(offset=offsets, scale=scales, sample_count=len(samples))
