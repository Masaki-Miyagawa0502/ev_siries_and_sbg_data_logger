"""Pure stream parsers for EV series and SBG eCom serial data."""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class ParsedFrame:
    kind: str
    values: dict[str, Any]
    rx_stamp_ns: int


def ev_series_crc(data: bytes | bytearray | memoryview) -> int:
    """CRC-16/CCITT-FALSE used over HC_0 through payload end."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class EvStreamParser:
    EXPECTED_LEN = {0x10: 19, 0x11: 23, 0x12: 33, 0x13: 73, 0x14: 29}

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.length_errors = 0
        self.unknown_commands = 0
        self.discarded_bytes = 0

    def feed(self, data: bytes, rx_stamp_ns: int) -> list[ParsedFrame]:
        self.buffer.extend(data)
        output: list[ParsedFrame] = []
        while True:
            header = self.buffer.find(b"\xAA\x55")
            if header < 0:
                keep = 1 if self.buffer.endswith(b"\xAA") else 0
                self.discarded_bytes += len(self.buffer) - keep
                if keep:
                    self.buffer[:] = self.buffer[-1:]
                else:
                    self.buffer.clear()
                break
            if header:
                self.discarded_bytes += header
                del self.buffer[:header]
            if len(self.buffer) < 4:
                break
            length = self.buffer[2]
            if length < 3:
                self.length_errors += 1
                del self.buffer[0]
                continue
            frame_size = 3 + length
            if len(self.buffer) < frame_size:
                break
            frame = bytes(self.buffer[:frame_size])
            received_crc = struct.unpack_from("<H", frame, frame_size - 2)[0]
            if ev_series_crc(frame[:-2]) != received_crc:
                self.crc_errors += 1
                del self.buffer[0]
                continue
            del self.buffer[:frame_size]
            command = frame[3]
            expected = self.EXPECTED_LEN.get(command)
            if expected is None:
                self.unknown_commands += 1
                continue
            if length != expected:
                self.length_errors += 1
                continue
            output.append(ParsedFrame(self._kind(command), self._decode(command, frame), rx_stamp_ns))
        return output

    @staticmethod
    def _kind(command: int) -> str:
        return {0x10: "euler", 0x11: "quaternion", 0x12: "imu", 0x13: "gnss", 0x14: "fusion"}[command]

    @staticmethod
    def _decode(command: int, frame: bytes) -> dict[str, Any]:
        if command == 0x10:
            timestamp, yaw, pitch, roll = struct.unpack_from("<Ifff", frame, 4)
            return dict(device_timestamp_ms=timestamp, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll)
        if command == 0x11:
            timestamp, w, x, y, z = struct.unpack_from("<Iffff", frame, 4)
            return dict(device_timestamp_ms=timestamp, w=w, x=x, y=y, z=z)
        if command == 0x12:
            values = struct.unpack_from("<Iffffffh", frame, 4)
            return dict(zip(("device_timestamp_ms", "gx", "gy", "gz", "ax", "ay", "az", "temperature_raw"), values))
        if command == 0x13:
            values: dict[str, Any] = {}
            values.update(zip(("velocity", "up_velocity", "latitude_raw", "longitude_raw", "altitude", "course"), struct.unpack_from("<ffiiff", frame, 4)))
            values.update(zip(("data_exist", "fix_mode", "sv_type"), struct.unpack_from("<BBH", frame, 28)))
            values.update(zip(("hvar", "vvar", "hvar_speed", "vver_speed"), struct.unpack_from("<ffff", frame, 32)))
            values.update(zip(("pdop_raw", "hdop_raw", "vdop_raw", "svnum"), struct.unpack_from("<BBBB", frame, 48)))
            values.update(zip(("major_axis", "minor_axis", "orient_raw"), struct.unpack_from("<ffh", frame, 52)))
            values.update(zip(("year", "month", "day", "hour", "minute", "second", "subsec_raw", "device_timestamp_ms"), struct.unpack_from("<HBBBBBBI", frame, 62)))
            return values
        values = struct.unpack_from("<IiifffBB", frame, 4)
        return dict(zip(("device_timestamp_ms", "latitude_raw", "longitude_raw", "altitude", "course", "velocity", "confidence_raw", "reliability_raw"), values))


def sbg_crc(data: bytes | bytearray | memoryview) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF


class SbgStreamParser:
    """Parser for the eCom logs needed by comparison topics."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.length_errors = 0
        self.discarded_bytes = 0

    def feed(self, data: bytes, rx_stamp_ns: int) -> list[ParsedFrame]:
        self.buffer.extend(data)
        output: list[ParsedFrame] = []
        while True:
            header = self.buffer.find(b"\xFF\x5A")
            if header < 0:
                keep = 1 if self.buffer.endswith(b"\xFF") else 0
                self.discarded_bytes += len(self.buffer) - keep
                self.buffer[:] = self.buffer[-1:] if keep else b""
                break
            if header:
                self.discarded_bytes += header
                del self.buffer[:header]
            if len(self.buffer) < 6:
                break
            payload_len = struct.unpack_from("<H", self.buffer, 4)[0]
            if payload_len > 4096:
                self.length_errors += 1
                del self.buffer[0]
                continue
            frame_size = payload_len + 9
            if len(self.buffer) < frame_size:
                break
            frame = bytes(self.buffer[:frame_size])
            if frame[-1] != 0x33 or sbg_crc(frame[2:6 + payload_len]) != struct.unpack_from("<H", frame, 6 + payload_len)[0]:
                self.crc_errors += 1
                del self.buffer[0]
                continue
            del self.buffer[:frame_size]
            parsed = self._decode(frame[2], frame[3], frame[6:6 + payload_len])
            if parsed:
                output.append(ParsedFrame(parsed[0], parsed[1], rx_stamp_ns))
        return output

    @staticmethod
    def _decode(message_id: int, message_class: int, payload: bytes):
        if message_class != 0:
            return None
        if message_id == 3 and len(payload) >= 58:
            timestamp, status = struct.unpack_from("<IH", payload)
            ax, ay, az, gx, gy, gz, temperature = struct.unpack_from("<fffffff", payload, 6)
            return "imu", dict(device_timestamp_us=timestamp, status=status, ax=ax, ay=ay, az=az, gx=gx, gy=gy, gz=gz, temperature=temperature)
        if message_id == 6 and len(payload) >= 32:
            timestamp, roll, pitch, yaw = struct.unpack_from("<Ifff", payload)
            status = struct.unpack_from("<I", payload, 28)[0]
            return "euler", dict(device_timestamp_us=timestamp, roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw, status=status)
        if message_id == 7 and len(payload) >= 36:
            timestamp, w, x, y, z = struct.unpack_from("<Iffff", payload)
            status = struct.unpack_from("<I", payload, 32)[0]
            return "quaternion", dict(device_timestamp_us=timestamp, w=w, x=x, y=y, z=z, status=status)
        if message_id == 8 and len(payload) >= 72:
            timestamp = struct.unpack_from("<I", payload)[0]
            vn, ve, vd = struct.unpack_from("<fff", payload, 4)
            lat, lon, alt = struct.unpack_from("<ddd", payload, 28)
            status = struct.unpack_from("<I", payload, 68)[0]
            return "fusion", dict(device_timestamp_us=timestamp, vn=vn, ve=ve, vd=vd, latitude=lat, longitude=lon, altitude=alt, status=status)
        if message_id == 13 and len(payload) >= 44:
            timestamp, status, tow = struct.unpack_from("<III", payload)
            vn, ve, vd = struct.unpack_from("<fff", payload, 12)
            course = struct.unpack_from("<f", payload, 36)[0]
            return "gps_velocity", dict(device_timestamp_us=timestamp, status=status, time_of_week=tow, vn=vn, ve=ve, vd=vd, course=course)
        if message_id == 14 and len(payload) >= 52:
            timestamp, status, tow = struct.unpack_from("<III", payload)
            lat, lon, alt = struct.unpack_from("<ddd", payload, 12)
            return "gps_position", dict(device_timestamp_us=timestamp, status=status, time_of_week=tow, latitude=lat, longitude=lon, altitude=alt)
        return None


def quaternion_to_zyx(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    roll = math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w*y - z*x))))
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return yaw, pitch, roll
