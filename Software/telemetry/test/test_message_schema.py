"""Tests for the telemetry message framing (schema-driven)."""

import json
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "interfaces"))

from telemetry_message import MessageType, TelemetryError, TelemetryMessage, crc16_ccitt

SCHEMA = json.loads((BASE / "protocols" / "message_schema.json").read_text())


def test_crc16_known_vector():
    # CRC-16/CCITT-FALSE("123456789") = 0x29B1
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_round_trip_attitude():
    msg = TelemetryMessage.attitude(0.1, -0.2, 3.0, timestamp_ms=1000, seq=3,
                                    message_id=7)
    frame = msg.encode()
    assert frame[:2] == b"\xa5\x5a"
    assert frame[-2:] == b"\x0d\x0a"
    decoded = TelemetryMessage.decode(frame)
    assert decoded.type == MessageType.ATTITUDE
    assert decoded.timestamp_ms == 1000
    assert decoded.seq == 3
    assert decoded.message_id == 7
    assert decoded.payload["attitude"]["roll_rad"] == 0.1


def test_round_trip_battery_and_status():
    for msg in (
        TelemetryMessage.battery(15.9, 28.4, 76.5, timestamp_ms=1200),
        TelemetryMessage.status("Flight", "PositionHold", uptime_ms=98765,
                                health_flags=0b11111, timestamp_ms=1201),
    ):
        decoded = TelemetryMessage.decode(msg.encode())
        assert decoded.type == msg.type
        assert decoded.payload == msg.payload


def test_corrupt_crc_raises():
    msg = TelemetryMessage.attitude(0.0, 0.0, 0.0)
    frame = bytearray(msg.encode())
    frame[10] ^= 0xFF   # flip one payload bit
    try:
        TelemetryMessage.decode(bytes(frame))
        raised = False
    except TelemetryError:
        raised = True
    assert raised


def test_truncated_frame_raises():
    msg = TelemetryMessage.attitude(0.0, 0.0, 0.0)
    try:
        TelemetryMessage.decode(msg.encode()[:-3])
        raised = False
    except TelemetryError:
        raised = True
    assert raised


def test_unknown_type_raises():
    msg = TelemetryMessage.attitude(0.0, 0.0, 0.0)
    frame = msg.encode()
    payload = json.loads(frame[4:-4].decode())
    payload["type"] = "NOT_A_TYPE"
    import json as _json
    body = _json.dumps(payload).encode()
    frame = b"\xa5\x5a" + len(body).to_bytes(2, "little") + body + \
        crc16_ccitt(body).to_bytes(2, "big") + b"\x0d\x0a"
    try:
        TelemetryMessage.decode(frame)
        raised = False
    except TelemetryError:
        raised = True
    assert raised


def test_payloads_match_schema_requirements():
    """Factory payloads carry the fields required by message_schema.json."""
    required = {
        "ATTITUDE": ("attitude", ["roll_rad", "pitch_rad", "yaw_rad"]),
        "BATTERY": ("battery", ["voltage_v", "current_a"]),
        "STATUS": ("status", ["state", "mode"]),
    }
    samples = [
        TelemetryMessage.attitude(0.1, 0.2, 0.3),
        TelemetryMessage.battery(16.0, 10.0),
        TelemetryMessage.status("Standby", "Manual"),
    ]
    for msg in samples:
        section, fields = required[msg.type.value]
        for field in fields:
            assert field in msg.payload[section], f"{msg.type.value}.{field}"
