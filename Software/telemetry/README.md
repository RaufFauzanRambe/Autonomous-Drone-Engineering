# Telemetry

Downlink pipeline: message construction, framing protocol, logging,
export and system monitoring.

## Layout

| Path | Contents |
| --- | --- |
| `protocols/` | Message schema (JSON), protocol specification, data dictionary (CSV) |
| `interfaces/` | `TelemetryMessage` (Python) and link contract (C++) |
| `data-management/` | Logger, exporter, telemetry configuration |
| `monitoring/` | System monitor and status report rendering |
| `tests/` | Unit tests for the message schema and logger |

## Protocol summary

Frames are ``0xA5 0x5A | length (u16 LE) | payload (JSON) | CRC16-CCITT | 0x0D 0x0A``.
See `protocols/telemetry_protocol.md` for the full specification and
`protocols/message_schema.json` for the payload schema. The ground station
adapter forwards frames to UDP :14550 (MAVLink-compatible endpoint).

## Quick start

```bash
pytest tests/
```
