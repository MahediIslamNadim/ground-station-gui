"""Headless pre-arm flight safety validator and parameter bounds verifier.

Safety limits align with ``esp8266_mpu6050.ino`` and ``PARAM_DEFS`` in
``nexcore_ground_station.app`` without requiring Tkinter/GUI dependencies.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence

# Firmware-aligned constants (esp8266_mpu6050.ino)
CELL_MIN_SAFE_V = 3.50       # Conservative pre-arm floor per LiPo cell (cutoff is 3.30V)
CELL_CRIT_V = 3.30
CELL_MAX_V = 4.25            # Allow slight ADC tolerance over 4.20V full charge
RC_TIMEOUT_MS = 500
ARM_THROTTLE_MAX_US = 1200
MOTOR_MIN_PWM = 1000
MOTOR_MAX_PWM = 2000

MODE_STABILIZE = 0
MODE_ACRO = 1
MODE_ALTHOLD = 2
MODE_RTL = 3
MODE_LAND = 4

GPS_REQUIRED_MODES = frozenset({MODE_RTL})

# Mirror of PARAM_DEFS bounds from app.py: name -> (kind, min_val, max_val)
PARAM_BOUNDS: dict[str, tuple[str, float, float]] = {
    "RATE_ROLL_P": ("float", 0.0, 5.0),
    "RATE_ROLL_I": ("float", 0.0, 2.0),
    "RATE_ROLL_D": ("float", 0.0, 1.0),
    "RATE_PITCH_P": ("float", 0.0, 5.0),
    "RATE_PITCH_I": ("float", 0.0, 2.0),
    "RATE_PITCH_D": ("float", 0.0, 1.0),
    "RATE_YAW_P": ("float", 0.0, 5.0),
    "RATE_YAW_I": ("float", 0.0, 2.0),
    "RATE_YAW_D": ("float", 0.0, 1.0),
    "ANGLE_ROLL_P": ("float", 0.0, 20.0),
    "ANGLE_PITCH_P": ("float", 0.0, 20.0),
    "RC1_MIN": ("int", 800, 1200),
    "RC1_MAX": ("int", 1800, 2200),
    "RC1_EXPO": ("float", 0.0, 1.0),
    "RC1_DEADBAND": ("int", 0, 100),
    "RC2_MIN": ("int", 800, 1200),
    "RC2_MAX": ("int", 1800, 2200),
    "RC2_EXPO": ("float", 0.0, 1.0),
    "RC2_DEADBAND": ("int", 0, 100),
    "RC3_MIN": ("int", 800, 1200),
    "RC3_MAX": ("int", 1800, 2200),
    "RC3_EXPO": ("float", 0.0, 1.0),
    "RC3_DEADBAND": ("int", 0, 100),
    "RC4_MIN": ("int", 800, 1200),
    "RC4_MAX": ("int", 1800, 2200),
    "RC4_EXPO": ("float", 0.0, 1.0),
    "RC4_DEADBAND": ("int", 0, 100),
    "MIX_THR_CURVE": ("float", 0.0, 2.0),
    "MIX_YAW_SCALE": ("float", 0.0, 2.0),
    "FAILSAFE_TIMEOUT": ("float", 0.5, 10.0),
    "BATT_WARN_VOLT": ("float", 8.0, 14.0),
    "BATT_CRIT_VOLT": ("float", 7.0, 12.0),
    "LOG_ENABLE": ("int", 0, 1),
    "TELEM_RATE": ("int", 10, 200),
    "MADGWICK_BETA": ("float", 0.001, 1.0),
    "BATTERY_CAPACITY": ("int", 500, 10000),
    "FAILSAFE_ACTION": ("int", 0, 3),
    "GEOFENCE_RADIUS": ("float", 0.0, 1000.0),
}


@dataclass(frozen=True)
class PreFlightSnapshot:
    """Point-in-time vehicle telemetry used for pre-arm safety validation."""

    battery_voltage_v: float
    battery_cells: int = 1
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    accel_g: tuple[float, float, float] = (0.0, 0.0, 1.0)
    gyro_dps: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rc_valid: bool = True
    rc_age_ms: int = 0
    throttle_us: int = MOTOR_MIN_PWM
    failsafe_active: bool = False
    flight_mode: int = MODE_STABILIZE
    gps_fix: int = 0
    gps_satellites: int = 0
    imu_calibrated: bool = True


@dataclass(frozen=True)
class PreFlightCheck:
    """Outcome of a single pre-arm safety check."""

    name: str
    passed: bool
    severity: str  # "BLOCKING" or "WARNING"
    detail: str


@dataclass(frozen=True)
class PreFlightReport:
    """Aggregated pre-arm safety evaluation."""

    ready_to_arm: bool
    checks: tuple[PreFlightCheck, ...]

    @property
    def blocking_failures(self) -> tuple[PreFlightCheck, ...]:
        return tuple(c for c in self.checks if not c.passed and c.severity == "BLOCKING")

    @property
    def warnings(self) -> tuple[PreFlightCheck, ...]:
        return tuple(c for c in self.checks if not c.passed and c.severity == "WARNING")

    def summary(self) -> str:
        status = "READY" if self.ready_to_arm else "BLOCKED"
        return (
            f"Pre-arm {status}: "
            f"{len(self.blocking_failures)} blocking failure(s), "
            f"{len(self.warnings)} warning(s)"
        )


def _all_finite(values: Sequence[float]) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v)) for v in values)


def run_preflight_checks(
    snapshot: PreFlightSnapshot,
    *,
    max_tilt_deg: float = 10.0,
    max_accel_dev_g: float = 0.15,
    max_gyro_dps: float = 5.0,
    min_gps_sats: int = 6,
) -> PreFlightReport:
    """Evaluate all pre-arm flight safety checks for a vehicle telemetry snapshot."""
    if snapshot.battery_cells < 1 or snapshot.battery_cells > 6:
        raise ValueError("battery_cells must be an integer between 1 and 6")

    checks: list[PreFlightCheck] = []

    # 1. Battery voltage envelope
    min_v = CELL_MIN_SAFE_V * snapshot.battery_cells
    crit_v = CELL_CRIT_V * snapshot.battery_cells
    max_v = CELL_MAX_V * snapshot.battery_cells
    v = snapshot.battery_voltage_v
    if not _all_finite((v,)) or v < crit_v or v > max_v:
        checks.append(
            PreFlightCheck(
                name="battery_voltage",
                passed=False,
                severity="BLOCKING",
                detail=f"Battery {v:.2f}V outside safe {snapshot.battery_cells}S range [{crit_v:.2f}V, {max_v:.2f}V]",
            )
        )
    elif v < min_v:
        checks.append(
            PreFlightCheck(
                name="battery_voltage",
                passed=False,
                severity="WARNING",
                detail=f"Battery {v:.2f}V is low for takeoff (recommended >= {min_v:.2f}V)",
            )
        )
    else:
        checks.append(
            PreFlightCheck(
                name="battery_voltage",
                passed=True,
                severity="BLOCKING",
                detail=f"Battery {v:.2f}V nominal for {snapshot.battery_cells}S pack",
            )
        )

    # 2. Failsafe state
    checks.append(
        PreFlightCheck(
            name="failsafe_clear",
            passed=not snapshot.failsafe_active,
            severity="BLOCKING",
            detail="Failsafe clear" if not snapshot.failsafe_active else "Active failsafe flag set",
        )
    )

    # 3. RC link freshness and validity
    rc_ok = snapshot.rc_valid and 0 <= snapshot.rc_age_ms <= RC_TIMEOUT_MS
    checks.append(
        PreFlightCheck(
            name="rc_link",
            passed=rc_ok,
            severity="BLOCKING",
            detail=(
                f"RC link active (age {snapshot.rc_age_ms}ms)"
                if rc_ok
                else f"RC link invalid or stale (valid={snapshot.rc_valid}, age={snapshot.rc_age_ms}ms)"
            ),
        )
    )

    # 4. Throttle at minimum / idle-safe before arming
    thr_ok = MOTOR_MIN_PWM <= snapshot.throttle_us <= ARM_THROTTLE_MAX_US
    checks.append(
        PreFlightCheck(
            name="throttle_low",
            passed=thr_ok,
            severity="BLOCKING",
            detail=(
                f"Throttle {snapshot.throttle_us}us within arming window"
                if thr_ok
                else f"Throttle {snapshot.throttle_us}us must be in [{MOTOR_MIN_PWM}, {ARM_THROTTLE_MAX_US}]us"
            ),
        )
    )

    # 5. Attitude levelness
    att_finite = _all_finite((snapshot.roll_deg, snapshot.pitch_deg))
    att_ok = (
        att_finite
        and abs(snapshot.roll_deg) <= max_tilt_deg
        and abs(snapshot.pitch_deg) <= max_tilt_deg
    )
    checks.append(
        PreFlightCheck(
            name="attitude_level",
            passed=att_ok,
            severity="BLOCKING",
            detail=(
                f"Attitude level (roll={snapshot.roll_deg:.1f} deg, pitch={snapshot.pitch_deg:.1f} deg)"
                if att_ok
                else f"Vehicle tilted or non-finite (roll={snapshot.roll_deg}, pitch={snapshot.pitch_deg}, max={max_tilt_deg} deg)"
            ),
        )
    )

    # 6. IMU calibration flag
    checks.append(
        PreFlightCheck(
            name="imu_calibrated",
            passed=snapshot.imu_calibrated,
            severity="BLOCKING",
            detail="IMU calibration loaded" if snapshot.imu_calibrated else "IMU calibration required before arming",
        )
    )

    # 7. Accelerometer gravity magnitude (~1g)
    if _all_finite(snapshot.accel_g) and len(snapshot.accel_g) == 3:
        accel_mag = math.sqrt(sum(c * c for c in snapshot.accel_g))
        accel_ok = abs(accel_mag - 1.0) <= max_accel_dev_g
        accel_detail = (
            f"Accel norm {accel_mag:.3f}g within 1.0 +/- {max_accel_dev_g:.2f}g"
            if accel_ok
            else f"Accel norm {accel_mag:.3f}g deviates from 1.0g"
        )
    else:
        accel_ok = False
        accel_detail = "Accelerometer vector contains non-finite values"
    checks.append(
        PreFlightCheck(
            name="accel_gravity",
            passed=accel_ok,
            severity="BLOCKING",
            detail=accel_detail,
        )
    )

    # 8. Gyroscope stillness
    if _all_finite(snapshot.gyro_dps) and len(snapshot.gyro_dps) == 3:
        peak_gyro = max(abs(c) for c in snapshot.gyro_dps)
        gyro_ok = peak_gyro <= max_gyro_dps
        gyro_detail = (
            f"Gyro stationary (peak {peak_gyro:.2f} deg/s)"
            if gyro_ok
            else f"Excessive gyro motion ({peak_gyro:.2f} > {max_gyro_dps:.2f} deg/s)"
        )
    else:
        gyro_ok = False
        gyro_detail = "Gyroscope vector contains non-finite values"
    checks.append(
        PreFlightCheck(
            name="gyro_stationary",
            passed=gyro_ok,
            severity="BLOCKING",
            detail=gyro_detail,
        )
    )

    # 9. GPS requirement for GPS-dependent modes (e.g. RTL)
    if snapshot.flight_mode in GPS_REQUIRED_MODES:
        gps_ok = snapshot.gps_fix >= 3 and snapshot.gps_satellites >= min_gps_sats
        checks.append(
            PreFlightCheck(
                name="gps_lock",
                passed=gps_ok,
                severity="BLOCKING",
                detail=(
                    f"3D GPS lock ({snapshot.gps_satellites} sats)"
                    if gps_ok
                    else f"Flight mode {snapshot.flight_mode} requires 3D GPS fix >= {min_gps_sats} sats "
                    f"(got fix={snapshot.gps_fix}, sats={snapshot.gps_satellites})"
                ),
            )
        )

    ready = all(c.passed for c in checks if c.severity == "BLOCKING")
    return PreFlightReport(ready_to_arm=ready, checks=tuple(checks))


def validate_parameters(
    params: Mapping[str, Any],
    *,
    reject_unknown: bool = False,
) -> list[str]:
    """Validate Ground Station / flight controller parameter values and invariants.

    Returns a list of human-readable error strings (empty list means all valid).
    """
    errors: list[str] = []

    for name, value in params.items():
        if name not in PARAM_BOUNDS:
            if reject_unknown:
                errors.append(f"Unknown parameter: {name}")
            continue

        kind, lo, hi = PARAM_BOUNDS[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            errors.append(f"{name}: expected {kind}, got {type(value).__name__}")
            continue
        if kind == "int" and not isinstance(value, int):
            errors.append(f"{name}: expected integer, got {value!r}")
            continue
        fval = float(value)
        if not math.isfinite(fval):
            errors.append(f"{name}: value must be finite")
            continue
        if fval < lo or fval > hi:
            errors.append(f"{name}: {value} outside allowed range [{lo}, {hi}]")

    # Cross-parameter safety invariants
    if "BATT_CRIT_VOLT" in params and "BATT_WARN_VOLT" in params:
        crit = params["BATT_CRIT_VOLT"]
        warn = params["BATT_WARN_VOLT"]
        if (
            not isinstance(crit, bool)
            and not isinstance(warn, bool)
            and isinstance(crit, (int, float))
            and isinstance(warn, (int, float))
            and math.isfinite(crit)
            and math.isfinite(warn)
            and crit >= warn
        ):
            errors.append(
                f"BATT_CRIT_VOLT ({crit}) must be strictly less than BATT_WARN_VOLT ({warn})"
            )

    for ch in (1, 2, 3, 4):
        k_min, k_max = f"RC{ch}_MIN", f"RC{ch}_MAX"
        if k_min in params and k_max in params:
            vmin, vmax = params[k_min], params[k_max]
            if (
                not isinstance(vmin, bool)
                and not isinstance(vmax, bool)
                and isinstance(vmin, (int, float))
                and isinstance(vmax, (int, float))
                and vmin >= vmax
            ):
                errors.append(f"{k_min} ({vmin}) must be strictly less than {k_max} ({vmax})")

    return errors
