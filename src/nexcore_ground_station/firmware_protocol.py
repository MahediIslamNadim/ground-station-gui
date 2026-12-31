"""Headless ESP8266 firmware binary blackbox decoder and safe serial command builder.

Matches the serial command grammar and ``0xA3 0x95`` binary log frame format
emitted by ``esp8266_mpu6050.ino`` without requiring Tkinter/GUI dependencies.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Sequence

BINARY_LOG_HEADER = b"\xa3\x95"
# 2B header + 4B ts + 18B IMU (9x int16) + 12B attitude (3x float)
# + 16B RC (8x uint16) + 8B motors (4x uint16) + 4B battery (2x int16) + 1B checksum
BINARY_LOG_FRAME_SIZE = 65
_BODY_STRUCT = struct.Struct("<I9h3f8H4H2h")
assert _BODY_STRUCT.size == 62

MAX_SERIAL_CMD_LEN = 127
MOTOR_MIN_PWM = 1000
MOTOR_MAX_PWM = 2000

VALID_PID_TARGETS = frozenset(
    {"rate_roll", "rate_pitch", "rate_yaw", "angle_roll", "angle_pitch"}
)
VALID_FLIGHT_MODES = frozenset({0, 1, 2, 3, 4})

# Minimum MAVLink v1 payload lengths required by the Ground Station decoders
EXPECTED_MAVLINK_PAYLOAD_LEN: dict[int, int] = {
    0: 9,    # HEARTBEAT
    1: 19,   # SYS_STATUS
    24: 20,  # GPS_RAW_INT
    27: 26,  # RAW_IMU
    30: 28,  # ATTITUDE
    36: 17,  # SERVO_OUTPUT_RAW
    65: 21,  # RC_CHANNELS
}


@dataclass(frozen=True)
class BinaryLogRecord:
    """Single decoded record from the ESP8266 ``0xA3 0x95`` binary telemetry log."""

    timestamp_ms: int
    accel_g: tuple[float, float, float]
    gyro_rad_s: tuple[float, float, float]
    mag: tuple[float, float, float]
    attitude_rad: tuple[float, float, float]
    rc_channels: tuple[int, ...]
    motors: tuple[int, int, int, int]
    battery_voltage: float
    battery_current: float


def compute_binary_log_checksum(timestamp_ms: int) -> int:
    """Compute the firmware XOR checksum over the 2-byte header and 4-byte timestamp."""
    cs = 0xA3 ^ 0x95
    for b in struct.pack("<I", timestamp_ms & 0xFFFFFFFF):
        cs ^= b
    return cs


def encode_binary_log_frame(record: BinaryLogRecord) -> bytes:
    """Encode a ``BinaryLogRecord`` into a 65-byte firmware-compatible frame."""
    ts = int(record.timestamp_ms) & 0xFFFFFFFF
    body = _BODY_STRUCT.pack(
        ts,
        int(round(record.accel_g[0] * 1000.0)),
        int(round(record.accel_g[1] * 1000.0)),
        int(round(record.accel_g[2] * 1000.0)),
        int(round(record.gyro_rad_s[0] * 1000.0)),
        int(round(record.gyro_rad_s[1] * 1000.0)),
        int(round(record.gyro_rad_s[2] * 1000.0)),
        int(round(record.mag[0] * 1000.0)),
        int(round(record.mag[1] * 1000.0)),
        int(round(record.mag[2] * 1000.0)),
        float(record.attitude_rad[0]),
        float(record.attitude_rad[1]),
        float(record.attitude_rad[2]),
        *(int(c) for c in record.rc_channels[:8]),
        *(int(m) for m in record.motors[:4]),
        int(round(record.battery_voltage * 100.0)),
        int(round(record.battery_current * 100.0)),
    )
    return BINARY_LOG_HEADER + body + bytes([compute_binary_log_checksum(ts)])


def parse_binary_log_stream(data: bytes) -> tuple[list[BinaryLogRecord], int]:
    """Decode all valid ``0xA3 0x95`` binary log frames from a raw byte stream.

    Resynchronizes automatically across noise or corrupted bytes.

    Returns:
        ``(records, skipped_bytes)`` where ``skipped_bytes`` counts noise or
        checksum-failed bytes bypassed during resynchronization.
    """
    records: list[BinaryLogRecord] = []
    skipped = 0
    idx = 0
    total = len(data)

    while idx + BINARY_LOG_FRAME_SIZE <= total:
        if data[idx : idx + 2] != BINARY_LOG_HEADER:
            idx += 1
            skipped += 1
            continue

        frame = data[idx : idx + BINARY_LOG_FRAME_SIZE]
        fields = _BODY_STRUCT.unpack_from(frame, 2)
        ts = fields[0]
        expected_cs = compute_binary_log_checksum(ts)
        if frame[64] != expected_cs:
            idx += 1
            skipped += 1
            continue

        att = (fields[10], fields[11], fields[12])
        if not all(math.isfinite(v) for v in att):
            idx += 1
            skipped += 1
            continue

        records.append(
            BinaryLogRecord(
                timestamp_ms=ts,
                accel_g=(fields[1] / 1000.0, fields[2] / 1000.0, fields[3] / 1000.0),
                gyro_rad_s=(fields[4] / 1000.0, fields[5] / 1000.0, fields[6] / 1000.0),
                mag=(fields[7] / 1000.0, fields[8] / 1000.0, fields[9] / 1000.0),
                attitude_rad=att,
                rc_channels=tuple(fields[13:21]),
                motors=(fields[21], fields[22], fields[23], fields[24]),
                battery_voltage=fields[25] / 100.0,
                battery_current=fields[26] / 100.0,
            )
        )
        idx += BINARY_LOG_FRAME_SIZE

    if idx < total:
        skipped += total - idx

    return records, skipped


def _finalize_serial_command(cmd: str) -> str:
    if "\n" in cmd or "\r" in cmd or "\x00" in cmd:
        raise ValueError("Serial command must not contain control or newline characters")
    if len(cmd.encode("ascii")) > MAX_SERIAL_CMD_LEN:
        raise ValueError(f"Serial command exceeds {MAX_SERIAL_CMD_LEN}-byte firmware buffer")
    return cmd


def build_set_pid_command(target: str, kp: float, ki: float, kd: float) -> str:
    """Build a validated ``SET_PID`` serial command for the ESP8266 flight controller."""
    if target not in VALID_PID_TARGETS:
        raise ValueError(f"Unknown PID target {target!r}; expected one of {sorted(VALID_PID_TARGETS)}")
    for name, val in (("kp", kp), ("ki", ki), ("kd", kd)):
        if not math.isfinite(val) or val < 0.0 or val > 100.0:
            raise ValueError(f"PID gain {name} must be finite and within [0.0, 100.0]")
    return _finalize_serial_command(f"SET_PID {target} {kp:.4f} {ki:.4f} {kd:.4f}")


def build_motor_test_command(pwms: Sequence[int]) -> str:
    """Build a validated 4-motor ``MOTOR`` test command constrained to [1000, 2000] us."""
    if len(pwms) != 4:
        raise ValueError("MOTOR command requires exactly 4 motor PWM values")
    validated: list[int] = []
    for idx, val in enumerate(pwms, start=1):
        if isinstance(val, bool) or not isinstance(val, int):
            raise ValueError(f"Motor {idx} PWM must be an integer")
        if val < MOTOR_MIN_PWM or val > MOTOR_MAX_PWM:
            raise ValueError(f"Motor {idx} PWM {val} out of safe range [{MOTOR_MIN_PWM}, {MOTOR_MAX_PWM}]")
        validated.append(val)
    return _finalize_serial_command(
        f"MOTOR {validated[0]} {validated[1]} {validated[2]} {validated[3]}"
    )


def build_beta_command(beta: float) -> str:
    """Build a validated Madgwick ``BETA`` tuning command."""
    if not math.isfinite(beta) or beta < 0.001 or beta > 5.0:
        raise ValueError("Madgwick beta must be finite and within [0.001, 5.0]")
    return _finalize_serial_command(f"BETA {beta:.4f}")


def build_mode_command(mode: int) -> str:
    """Build a validated ``MODE`` flight-mode command."""
    if isinstance(mode, bool) or mode not in VALID_FLIGHT_MODES:
        raise ValueError(f"Invalid flight mode {mode!r}; expected one of {sorted(VALID_FLIGHT_MODES)}")
    return _finalize_serial_command(f"MODE {mode}")


def check_mavlink_payload_length(msgid: int, payload_len: int) -> bool:
    """Return True if a MAVLink message payload meets the GUI decoder minimum length."""
    required = EXPECTED_MAVLINK_PAYLOAD_LEN.get(msgid)
    if required is None:
        return payload_len >= 0
    return payload_len >= required
