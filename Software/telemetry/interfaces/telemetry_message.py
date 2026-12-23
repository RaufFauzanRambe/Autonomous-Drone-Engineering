"""Telemetry message construction, framing and CRC (protocol v1)."""

from __future__ import annotations

import json
import struct
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

START = b"\xa5\x5a"
END = b"\x0d\x0a"
MAX_PAYLOAD = 1024


class MessageType(Enum):
    STATUS = "STATUS"
    ATTITUDE = "ATTITUDE"
    POSITION = "POSITION"
    BATTERY = "BATTERY"
    MOTORS = "MOTORS"
    IMU = "IMU"


class TelemetryError(ValueError):
    """Raised on malformed frames or CRC mismatches."""


@dataclass
class TelemetryMessage:
    """One downlink message: envelope fields plus one payload section."""

    type: MessageType
    timestamp_ms: int = 0
    seq: int = 0
    message_id: int = 0
    payload: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        body = {
            "message_id": self.message_id,
            "seq": self.seq,
            "timestamp_ms": self.timestamp_ms,
            "type": self.type.value,
        }
        body.update(self.payload)
        return body

    # -- framing ----------------------------------------------------------

    def encode(self) -> bytes:
        """Serialise to a full binary frame with CRC16-CCITT."""
        payload = json.dumps(self.to_dict(), separators=(",", ":")).encode("utf-8")
        if len(payload) > MAX_PAYLOAD:
            raise TelemetryError("payload exceeds 1024 bytes")
        crc = crc16_ccitt(payload)
        return START + struct.pack("<H", len(payload)) + payload + \
            struct.pack(">H", crc) + END

    @classmethod
    def decode(cls, frame: bytes) -> TelemetryMessage:
        """Parse one binary frame; raises TelemetryError on any fault."""
        if len(frame) < len(START) + 2 + 4 + len(END):
            raise TelemetryError("frame too short")
        if frame[:2] != START or frame[-2:] != END:
            raise TelemetryError("bad start/end sequence")
        length = struct.unpack("<H", frame[2:4])[0]
        payload = frame[4:4 + length]
        if len(payload) != length:
            raise TelemetryError("truncated payload")
        crc = struct.unpack(">H", frame[4 + length:6 + length])[0]
        if crc != crc16_ccitt(payload):
            raise TelemetryError("CRC mismatch")
        body = json.loads(payload.decode("utf-8"))
        msg_type = body.get("type")
        if msg_type not in {t.value for t in MessageType}:
            raise TelemetryError(f"unknown message type: {msg_type}")
        payload_section = {
            key: value for key, value in body.items()
            if key not in ("message_id", "seq", "timestamp_ms", "type")
        }
        return cls(
            type=MessageType(body["type"]),
            timestamp_ms=body.get("timestamp_ms", 0),
            seq=body.get("seq", 0),
            message_id=body.get("message_id", 0),
            payload=payload_section,
        )

    # -- factories ---------------------------------------------------------

    @classmethod
    def attitude(cls, roll: float, pitch: float, yaw: float, timestamp_ms: int = 0,
                 seq: int = 0, message_id: int = 0) -> TelemetryMessage:
        return cls(MessageType.ATTITUDE, timestamp_ms, seq, message_id,
                   {"attitude": {"roll_rad": roll, "pitch_rad": pitch, "yaw_rad": yaw}})

    @classmethod
    def battery(cls, voltage_v: float, current_a: float, remaining_pct: float = 100.0,
                timestamp_ms: int = 0, seq: int = 0, message_id: int = 0) -> TelemetryMessage:
        return cls(MessageType.BATTERY, timestamp_ms, seq, message_id, {
            "battery": {
                "voltage_v": voltage_v, "current_a": current_a,
                "remaining_pct": remaining_pct, "cell_count": 4,
            }
        })

    @classmethod
    def status(cls, state: str, mode: str, uptime_ms: int = 0,
               health_flags: int = 0, timestamp_ms: int = 0, seq: int = 0,
               message_id: int = 0) -> TelemetryMessage:
        return cls(MessageType.STATUS, timestamp_ms, seq, message_id, {
            "status": {"state": state, "mode": mode,
                       "uptime_ms": uptime_ms, "health_flags": health_flags}
        })


def crc16_ccitt(data: bytes, initial: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect, no xorout."""
    crc = initial & 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc
