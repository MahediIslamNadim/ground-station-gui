"""Headless MAVLink v1 frame parser, builder, and telemetry decoders."""

import math
import struct
from typing import Any, Optional


class MAVLink:
    """MAVLink v1 protocol parser and decoder (no GUI dependencies).

    Provides class methods for parsing MAVLink frames and decoding
    common message types (heartbeat, sys_status, GPS, IMU, attitude,
    servo output, RC channels, parameters, and command ACKs).
    """

    HEADER: int = 0xFE
    KNOWN_MSGS: dict[int, str] = {
        0: "HEARTBEAT",
        1: "SYS_STATUS",
        14: "BATTERY_STATUS",
        24: "GPS_RAW_INT",
        27: "RAW_IMU",
        30: "ATTITUDE",
        36: "SERVO_OUTPUT_RAW",
        65: "RC_CHANNELS",
    }

    @classmethod
    def build_frame(
        cls,
        msgid: int,
        payload: bytes,
        sysid: int = 1,
        compid: int = 1,
        seq: int = 0,
    ) -> bytes:
        """Build a MAVLink frame compatible with parse_frame()."""
        if len(payload) > 255:
            raise ValueError("MAVLink v1 payload cannot exceed 255 bytes")
        calc = 0
        for b in payload:
            calc ^= b
        header = bytes(
            [
                cls.HEADER,
                len(payload),
                seq & 0xFF,
                sysid & 0xFF,
                compid & 0xFF,
                msgid & 0xFF,
            ]
        )
        return header + payload + bytes([calc])

    @classmethod
    def parse_frame(cls, data: bytes) -> Optional[dict[str, Any]]:
        """Parse a raw MAVLink v1 frame from bytes.

        Validates the header, extracts the payload, and verifies the XOR checksum.
        """
        if len(data) < 6:
            return None
        if data[0] != cls.HEADER:
            return None
        length: int = data[1]
        seq: int = data[2]
        sysid: int = data[3]
        compid: int = data[4]
        msgid: int = data[5]
        if len(data) < 6 + length + 1:
            return None
        payload: bytes = data[6 : 6 + length]
        checksum: int = data[6 + length]
        calc: int = 0
        for b in payload:
            calc ^= b
        if calc != checksum:
            return None
        return {
            "msgid": msgid,
            "sysid": sysid,
            "compid": compid,
            "payload": payload,
            "length": length,
            "seq": seq,
        }

    @classmethod
    def decode_heartbeat(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 9:
            return {}
        type_, autopilot, base_mode = struct.unpack("<BBB", p[:3])
        custom_mode = struct.unpack("<I", p[3:7])[0]
        system_status = p[7]
        mavlink_version = p[8]
        return {
            "type": type_,
            "autopilot": autopilot,
            "base_mode": base_mode,
            "custom_mode": custom_mode,
            "system_status": system_status,
            "mavlink_version": mavlink_version,
        }

    @classmethod
    def decode_sys_status(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 19:
            return {}
        vol: float = struct.unpack("<h", p[0:2])[0] / 1000.0
        cur: float = struct.unpack("<h", p[2:4])[0] / 100.0
        rem: int = p[4]
        armed: int = p[5]
        load: int = struct.unpack("<H", p[16:18])[0]
        failsafe: int = p[18]
        return {
            "voltage": vol,
            "current": cur,
            "remaining": rem,
            "armed": armed,
            "load": load,
            "failsafe": failsafe,
        }

    @classmethod
    def decode_gps_raw_int(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 20:
            return {}
        lat: float = struct.unpack("<i", p[8:12])[0] / 1e7
        lon: float = struct.unpack("<i", p[12:16])[0] / 1e7
        alt: float = struct.unpack("<i", p[16:20])[0] / 1000.0
        fix: int = p[20] if len(p) > 20 else 0
        sats: int = p[21] if len(p) > 21 else 0
        return {"fix": fix, "sats": sats, "lat": lat, "lon": lon, "alt": alt}

    @classmethod
    def decode_raw_imu(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 26:
            return {}
        ax, ay, az = struct.unpack("<hhh", p[8:14])
        gx, gy, gz = struct.unpack("<hhh", p[14:20])
        mx, my, mz = struct.unpack("<hhh", p[20:26])
        return {
            "ax": ax / 1000.0,
            "ay": ay / 1000.0,
            "az": az / 1000.0,
            "gx": gx / 1000.0,
            "gy": gy / 1000.0,
            "gz": gz / 1000.0,
            "mx": mx / 1000.0,
            "my": my / 1000.0,
            "mz": mz / 1000.0,
        }

    @classmethod
    def decode_attitude(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 28:
            return {}
        tms: int = struct.unpack("<I", p[0:4])[0]
        roll, pitch, yaw = struct.unpack("<fff", p[4:16])
        rollspeed, pitchspeed, yawspeed = struct.unpack("<fff", p[16:28])
        return {
            "time_boot_ms": tms,
            "roll": math.degrees(roll),
            "pitch": math.degrees(pitch),
            "yaw": math.degrees(yaw),
            "rollspeed": math.degrees(rollspeed),
            "pitchspeed": math.degrees(pitchspeed),
            "yawspeed": math.degrees(yawspeed),
        }

    @classmethod
    def decode_servo_output(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 17:
            return {}
        servos = struct.unpack("<8H", p[1:17])
        return {"servos": list(servos)}

    @classmethod
    def decode_rc_channels(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 21:
            return {}
        chs = struct.unpack("<8H", p[4:20])
        rssi = p[20]
        return {"channels": list(chs), "rssi": rssi}

    @classmethod
    def decode_param_value(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 24:
            return {}
        pid = p[0:16].split(b"\x00")[0].decode("ascii", errors="ignore")
        val = struct.unpack("<f", p[16:20])[0]
        ptype = p[20]
        return {"param_id": pid, "param_value": val, "param_type": ptype}

    @classmethod
    def decode_command_ack(cls, p: bytes) -> dict[str, Any]:
        if len(p) < 4:
            return {}
        cmd, result = struct.unpack("<HH", p[:4])
        return {"command": cmd, "result": result}
