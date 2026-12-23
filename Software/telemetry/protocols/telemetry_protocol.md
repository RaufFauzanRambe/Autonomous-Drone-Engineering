# ADE Telemetry Protocol v1

Downlink protocol between the flight controller and the ground station.

## 1. Transport

* UART 57600 baud, 8N1 (radio module transparent pipe), 10 Hz aggregate.
* Every payload is JSON (UTF-8) wrapped in a binary frame with CRC.

## 2. Frame layout (little-endian)

```
+--------+--------+-------------------+-----------+---------+
| 0xA5   | 0x5A   | length (u16)      | payload   | crc16    | 0x0D 0x0A |
+--------+--------+-------------------+-----------+---------+
  start           2 bytes              N bytes     2 bytes    end
```

* `length`: byte length of the payload (0..1024).
* `crc16`: CRC-16/CCITT-FALSE of the payload: polynomial 0x1021,
  initial value 0xFFFF, no reflection, no final XOR.
* Receiver resynchronises by scanning for the start sequence and end
  bytes; a frame is only accepted when the CRC matches.

## 3. Message types and rates

| Type | Rate | Content |
| --- | --- | --- |
| STATUS | 2 Hz | state, mode, uptime, health flags |
| ATTITUDE | 10 Hz | Euler angles + body rates |
| POSITION | 5 Hz | NED position + velocity + GPS fix state |
| BATTERY | 1 Hz | voltage, current, state of charge |
| MOTORS | 5 Hz | thrust %, 4x RPM |
| IMU | 10 Hz | accelerometer + gyroscope |

## 4. Payload

Payload is a JSON object validated against `message_schema.json`:

```json
{
  "message_id": 1234,
  "seq": 567,
  "timestamp_ms": 145890,
  "type": "ATTITUDE",
  "attitude": {"roll_rad": 0.01, "pitch_rad": -0.02, "yaw_rad": 1.2}
}
```

* `message_id`: monotonic per session; wraps at 2^32.
* `seq`: per-type sequence counter for drop detection.
* `timestamp_ms`: milliseconds since boot.

## 5. Error handling

* Frames with wrong CRC are dropped and counted (`rx_crc_errors`).
* Unknown `type` values are dropped but logged once.
* If the link buffer overflows, POSITION and MOTORS are shed first
  (STATUS and BATTERY are retained - safety-relevant).

## 6. Versioning

The protocol major version is embedded in the frame header byte 1
(`0x5A` -> v1). A breaking change increments this constant; receivers
must reject unknown versions.
